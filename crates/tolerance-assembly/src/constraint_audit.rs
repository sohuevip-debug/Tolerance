//! Audit confirmed ideal-mate equations using the existing mobility Jacobian.
//! Null modes are infinitesimal motions, not finite displacements. Left-null
//! equations describe coupled RHS compatibility, not inferred process errors.
use crate::{contact::TrimInput,fit::CylinderTrimInput,mobility::{self,MobilityScenario}};
use serde_json::{json,Value};
use tolerance_drafton_bridge::exchange::ValidatedScene;

const EPS:f64=1e-9;
fn inner(a:&[f64],b:&[f64])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn length(a:&[f64])->f64{inner(a,a).sqrt()}
fn subtract(a:&mut [f64],b:&[f64],factor:f64){for (x,y) in a.iter_mut().zip(b){*x-=factor*y}}
struct Basis{v:Vec<f64>,coefficients:Vec<f64>}

/// Each row is unit-normalized before orthogonalization. Coefficients are
/// carried through the same operations, then mapped to the original
/// dimensionless equations A q = b (q=[t/L,rotation], b=[mm/L,rad]).
pub fn evaluate(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&MobilityScenario)->Result<Value,String>{
    let system=mobility::system(scene,planes,cylinders,s)?;
    let a=&system.normalized_jacobian;let d=system.free_occurrences.len()*6;let m=a.len();
    if d>192||m>256{return Err("constraint audit budget exceeded (192 columns, 256 rows)".into())}
    if a.iter().any(|r|r.len()!=d||r.iter().any(|v|!v.is_finite())){return Err("invalid constraint matrix".into())}
    let scales:Vec<f64>=a.iter().map(|r|r.iter().map(|x|x.abs()).fold(0.0_f64,f64::max)).collect();
    let mut basis=Vec::<Basis>::new();let mut independent=Vec::new();let mut closures=Vec::new();
    let mut contribution=vec![0usize;s.mates.len()];let mut counts=vec![0usize;s.mates.len()];
    for (i,row) in a.iter().enumerate(){
        let mate=system.rows[i].mate_index;counts[mate]+=1;
        let mut v=if scales[i]>0.{row.iter().map(|x|x/scales[i]).collect::<Vec<_>>()}else{vec![0.;d]};
        let mut c=vec![0.;m];c[i]=1.;
        let l=length(&v);if l>0.{for x in &mut v{*x/=l}c[i]/=l;}
        for _ in 0..2{for b in &basis{
            let p=inner(&v,&b.v);subtract(&mut v,&b.v,p);subtract(&mut c,&b.coefficients,p);
        }}
        let l=length(&v);
        if !l.is_finite()||c.iter().any(|x|!x.is_finite()){return Err("constraint factorization overflow".into())}
        if l>EPS{
            for x in &mut v{*x/=l}for x in &mut c{*x/=l}
            basis.push(Basis{v,coefficients:c});independent.push(system.rows[i].id.clone());contribution[mate]+=1;
        }else{
            // Map to the original dimensionless Jacobian, normalize largest
            // coefficient to one. A zero row itself imposes b_i=0.
            for (x,scale) in c.iter_mut().zip(&scales){if *scale>0.{*x/=scale}}
            let scale=c.iter().map(|x|x.abs()).fold(0.0_f64,f64::max);
            if !scale.is_finite()||scale==0.{return Err("invalid closure coefficient scaling".into())}
            for x in &mut c{*x/=scale}
            let mut max_relative_residual=0.0_f64;
            for j in 0..d{
                let predicted:f64=c.iter().zip(a).map(|(x,r)|x*r[j]).sum();
                let magnitude:f64=c.iter().zip(a).map(|(x,r)|(x*r[j]).abs()).sum();
                if !predicted.is_finite()||!magnitude.is_finite(){return Err("closure residual overflow".into())}
                // Use a global row coefficient scale as the absolute floor so
                // nominally zero coordinates do not dominate the diagnostic.
                let global:f64=c.iter().zip(&scales).map(|(x,s)|x.abs()*s).sum();
                if !global.is_finite(){return Err("closure scale overflow".into())}
                max_relative_residual=max_relative_residual.max(predicted.abs()/magnitude.max(global).max(f64::MIN_POSITIVE));
            }
            if max_relative_residual>1e-8{return Err("closure reconstruction residual exceeds numerical policy".into())}
            let terms:Vec<_>=c.iter().enumerate().filter(|(_,x)|**x!=0.).map(|(j,x)|json!({
                "row_id":system.rows[j].id,"coefficient":x,"rhs_unit":system.rows[j].rhs_unit,
                "physical_rhs_multiplier":if system.rows[j].rhs_unit=="mm"{*x/system.reference_length_mm}else{*x}
            })).collect();
            if terms.iter().any(|t|t["physical_rhs_multiplier"].is_null()){return Err("closure physical multiplier overflow".into())}
            closures.push(json!({"dependent_row_id":system.rows[i].id,"terms":terms,"max_relative_residual":max_relative_residual,
                "equation":"sum(coefficient * normalized_rhs) = 0"}));
        }
    }
    if basis.len()!=system.mobility.independent_constraint_rank{return Err("audit and mobility rank disagree".into())}
    // Orthogonal projection into nullspace, with reorthogonalization against
    // both the row space and previously accepted modes.
    let mut modes=Vec::<Vec<f64>>::new();
    for j in 0..d{
        let mut v=vec![0.;d];v[j]=1.;
        for _ in 0..2{
            for b in &basis{let p=inner(&v,&b.v);subtract(&mut v,&b.v,p)}
            for b in &modes{let p=inner(&v,b);subtract(&mut v,b,p)}
        }
        let l=length(&v);if !l.is_finite(){return Err("nullspace norm overflow".into())}
        if l>EPS{for x in &mut v{*x/=l}modes.push(v)}
    }
    if modes.len()!=system.mobility.remaining_infinitesimal_dof{return Err("nullspace dimension disagreement".into())}
    let mut motion=Vec::new();
    for (i,v) in modes.iter().enumerate(){
        let mut residual=0.0_f64;
        for (r,scale) in a.iter().zip(&scales){
            if *scale>0.{let u:Vec<_>=r.iter().map(|x|x/scale).collect();residual=residual.max(inner(&u,v).abs()/length(&u))}
        }
        if !residual.is_finite()||residual>1e-8{return Err("nullspace residual exceeds numerical policy".into())}
        let mut bodies=Vec::new();
        for (j,key) in system.free_occurrences.iter().enumerate(){
            let p=&v[6*j..6*j+6];
            let t=[p[0],p[1],p[2]].map(|x|x*system.reference_length_mm);
            if t.iter().any(|x|!x.is_finite()){return Err("mode translation overflow".into())}
            bodies.push(json!({"occurrence_key":key,"translation_at_reference_mm_per_amplitude":t,
                "rotation_vector_rad_per_amplitude":[p[3],p[4],p[5]],"normalized_twist":p}));
        }
        motion.push(json!({"mode_id":i,"bodies":bodies,"max_normalized_equation_residual":residual}));
    }
    let mates:Vec<_>=s.mates.iter().enumerate().map(|(i,m)|json!({"mate_index":i,"a":m.a,"b":m.b,"kind":m.kind,
        "rows":counts[i],"incremental_independent_rows":contribution[i],"incremental_dependent_rows":counts[i]-contribution[i]})).collect();
    let body_bounds:Vec<_>=system.free_occurrences.iter().map(|key|json!({"occurrence_key":key,"source":"","translation_at_reference_mm":[[null,null],[null,null],[null,null]],"rotation_rad":[[null,null],[null,null],[null,null]]})).collect();
    let bands:Vec<_>=system.rows.iter().map(|r|json!({"row_id":r.id,"rhs_unit":r.rhs_unit,"source":"","residual_interval":[null,null],"couplings":[]})).collect();
    let mut axis_candidates=Vec::new();let mut axis_material_candidates=Vec::new();let mut axis_gauge_candidates=Vec::new();
    for (i,m) in s.mates.iter().enumerate(){
        if m.kind!=mobility::MateKind::IdealCylindrical{continue}
        // Both assignments are candidates only; B-Rep does not determine
        // which occurrence is the engineering datum.
        for (side,target,reference) in [("a",&m.a,&m.b),("b",&m.b,&m.a)]{
            let draft=json!({"id":format!("mate-{i}-axis-{side}"),"target":target,"reference":reference,
                "source":"","confirmed":false,"reference_axis_extension_confirmed":false,"diameter_limit_mm":null,
                "direct_effects_mm_per_unit":[[[],[]],[[],[]]],"material":null,"virtual_gauge":null});
            if let Some(patch)=cylinders.cylinders.iter().find(|p|&p.face==target&&p.exact_full_band){
                let feature=match patch.material_side{
                    crate::fit::MaterialSide::OutsideRadius=>"internal",crate::fit::MaterialSide::InsideRadius=>"external",
                };
                for condition in ["maximum","minimum"]{
                    let mut candidate=draft.clone();candidate["id"]=json!(format!("mate-{i}-axis-{side}-{condition}"));
                    candidate["material"]=json!({"feature_type":feature,"condition":condition,"size_limits_mm":[null,null],
                        "source":"","confirmed":false,"fixed_nominal_size_confirmed":false,"size_effects_mm_per_unit":[]});
                    if condition=="maximum"{
                        let mut gauge=candidate.clone();gauge["id"]=json!(format!("mate-{i}-axis-{side}-vc-gauge"));
                        gauge["virtual_gauge"]=json!({"source":"","confirmed":false,"confirmed_radial_full_segment_model":false,"gauge_diameter_mm":null});
                        axis_gauge_candidates.push(gauge);
                    }
                    axis_material_candidates.push(candidate);
                }
            }
            axis_candidates.push(draft);
        }
    }
    let mut planar_candidates=Vec::new();let mut form_faces=std::collections::BTreeSet::new();
    for (i,m) in s.mates.iter().enumerate(){
        if m.kind!=mobility::MateKind::IdealPlanar{continue}
        for (side,target,reference) in [("a",&m.a,&m.b),("b",&m.b,&m.a)]{
            planar_candidates.push(json!({"id":format!("mate-{i}-parallel-{side}"),"target":target,"reference":reference,
                "source":"","confirmed":false,"width_limit_mm":null,"zone":{"kind":"parallelism"},
                "vertex_effects_mm_per_unit":[],"affine_height_field_confirmed":false}));
            if form_faces.insert(target.clone()){
                if let Some(patch)=planes.planar_patches.iter().find(|p|&p.face==target&&p.exact_single_convex_loop){
                    let effects:Vec<Vec<Value>>=vec![vec![];patch.vertices_mm.len()];
                    planar_candidates.push(json!({"id":format!("mate-{i}-form-{side}"),"target":target,"reference":target,
                        "source":"","confirmed":false,"width_limit_mm":null,"zone":{"kind":"fixed_normal_form"},
                        "vertex_effects_mm_per_unit":effects,"affine_height_field_confirmed":false}));
                }
            }
        }
    }
    let mut by_occurrence=std::collections::BTreeMap::<(String,String),Vec<Value>>::new();
    for candidate in &axis_candidates{
        let Ok(target)=serde_json::from_value::<tolerance_drafton_bridge::exchange::FaceKey>(candidate["target"].clone())else{continue};
        let Ok(reference)=serde_json::from_value::<tolerance_drafton_bridge::exchange::FaceKey>(candidate["reference"].clone())else{continue};
        if cylinders.cylinders.iter().any(|p|p.face==target&&p.exact_full_band&&p.material_side==crate::fit::MaterialSide::OutsideRadius){
            by_occurrence.entry((target.occurrence_key,reference.occurrence_key)).or_default().push(candidate.clone());
        }
    }
    let mut composite_candidates=Vec::new();
    for ((target,reference),axes) in by_occurrence{
        if !(2..=8).contains(&axes.len()){continue}
        let members:Vec<_>=axes.iter().map(|a|json!({"axis_position_id":a["id"],"lower_diameter_limit_mm":null,"apply_material_to_lower":false})).collect();
        let id=format!("pattern-{}",composite_candidates.len());
        composite_candidates.push(json!({"id":id,"target_occurrence":target,"reference_occurrence":reference,"axis_positions":axes,
            "composite_patterns":[{"id":id,"source":"","confirmed":false,"members":members,"pivot_world_mm":[null,null,null],
                "shared_translation_uv_mm":[[null,null],[null,null]],"shared_rotation_rad":[null,null]}]}));
    }
    let mut pin_groups=std::collections::BTreeMap::<(String,String),Vec<Value>>::new();
    for candidate in &axis_gauge_candidates{
        if candidate["material"]["feature_type"].as_str()!=Some("internal"){continue}
        let (Some(t),Some(r))=(candidate["target"]["occurrence_key"].as_str(),candidate["reference"]["occurrence_key"].as_str())else{continue};
        pin_groups.entry((t.to_owned(),r.to_owned())).or_default().push(candidate.clone());
    }
    let mut multi_pin_candidates=Vec::new();
    for ((t,r),axes) in pin_groups{
        if !(2..=8).contains(&axes.len()){continue}
        let ids:Vec<_>=axes.iter().map(|a|a["id"].clone()).collect();let id=format!("multi-pin-{}",multi_pin_candidates.len());
        multi_pin_candidates.push(json!({"id":id,"target_occurrence":t,"reference_occurrence":r,"axis_positions":axes,
            "multi_pin_gauges":[{"id":id,"source":"","confirmed":false,"axis_position_ids":ids,"pivot_world_mm":[null,null,null],
                "shared_translation_uv_mm":[[null,null],[null,null]],"shared_rotation_rad":[null,null]}]}));
    }
    let mut cylinder_field_candidates=Vec::new();let mut seen_fields=std::collections::BTreeSet::new();
    for m in &s.mates{
        if m.kind!=mobility::MateKind::IdealCylindrical{continue}
        for face in [&m.a,&m.b]{
            if !seen_fields.insert(face)||!cylinders.cylinders.iter().any(|c|&c.face==face&&c.exact_full_band){continue}
            let angles:Vec<_>=(0..8).map(|i|std::f64::consts::TAU*(i as f64)/8.).collect();
            let sections:Vec<_>=[0.,1.].into_iter().map(|fraction|json!({"fraction":fraction,
                "radial_offsets":vec![json!({"nominal_mm":null,"effects_mm_per_unit":[]});8],"centerline_uv_mm":null})).collect();
            cylinder_field_candidates.push(json!({"id":format!("cylinder-field-{}",cylinder_field_candidates.len()),"face":face,
                "source":"","confirmed":false,"confirmed_periodic_piecewise_bilinear_field":false,"angles_rad":angles,"sections":sections,
                "roundness_limit_mm":null,"cylindricity_limit_mm":null,"straightness_diameter_limit_mm":null,"confirmed_derived_axis_field":false}));
        }
    }
    let mut profile_candidates=Vec::new();let mut seen_profiles=std::collections::BTreeSet::new();
    for m in &s.mates{for face in [&m.a,&m.b]{
        if !seen_profiles.insert(face){continue}
        let (geometry,count)=if let Some(p)=planes.planar_patches.iter().find(|p|&p.face==face&&p.exact_single_convex_loop){
            (json!({"kind":"planar_surface"}),p.vertices_mm.len())
        }else if cylinders.cylinders.iter().any(|c|&c.face==face&&c.exact_full_band){
            let angles:Vec<_>=(0..8).map(|i|std::f64::consts::TAU*(i as f64)/8.).collect();
            (json!({"kind":"cylindrical_surface","angles_rad":angles,"axial_fractions":[0.,1.]}),16)
        }else{continue};
        profile_candidates.push(json!({"id":format!("profile-{}",profile_candidates.len()),"face":face,"source":"","confirmed":false,
            "confirmed_corresponding_normal_field":false,"reference":{"kind":"world_fixed"},"geometry":geometry,"limits_mm":[null,null],
            "offsets":vec![json!({"nominal_mm":null,"effects_mm_per_unit":[]});count]}));
    }}
    let floating_template=json!({"mobility":s,"reviewer":"","source":"","confirmed_linear_model":false,"body_bounds":body_bounds,"bands":bands,"variables":[],"measurements":[],"axis_positions":[],"planar_slabs":[],"composite_patterns":[],"datum_frames":[],"multi_pin_gauges":[],"cylindrical_fields":[],"profile_fields":[],"max_linear_rotation_rad":null,"policy":{"max_nodes":512,"max_depth":24,"contraction_passes":2,"relative_box_width":0.01}});
    Ok(json!({"document_key":scene.document_key,"constraints":system,"floating_envelope_template":floating_template,"axis_position_candidates":axis_candidates,"axis_material_candidates":axis_material_candidates,"axis_gauge_candidates":axis_gauge_candidates,"planar_slab_candidates":planar_candidates,"composite_pattern_candidates":composite_candidates,"multi_pin_candidates":multi_pin_candidates,"cylindrical_field_candidates":cylinder_field_candidates,"profile_field_candidates":profile_candidates,"independent_rows":independent,
        "mates":mates,"closure_equations":closures,"free_motion_modes":motion,
        "status":"confirmed_ideal_mate_linear_constraint_audit",
        "limitations":"Sequential rank contributions depend on mate order. Redundancy alone does not prove conflict. Closure equations constrain normalized RHS; modes are arbitrary basis vectors, not displacement or clearance predictions."}))
}
