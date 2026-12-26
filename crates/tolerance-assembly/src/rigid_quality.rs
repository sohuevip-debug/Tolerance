//! Joint manufacturing scenarios over one reviewed, prepared nonlinear
//! assembly model. Local face offsets/radii are analytic perturbations, not
//! regenerated watertight B-Rep. Solver failure is unknown, not scrap.
use crate::{contact::{self,TrimInput},fit::CylinderTrimInput,finite_position,rigid_contact::{self,Prepared,SampleSolve,Variations},relations::{dot,norm,sub}};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::{mixed::Process,process_records::{self,Moments,Association},sdt::Variable};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Effect{
    PlaneNormalOffset{mm_per_unit:f64},
    CylinderRadius{mm_per_unit:f64},
    CylinderAxisShift{direction_world:V,mm_per_unit:f64},
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Binding{pub variable_id:String,pub face:FaceKey,pub source:String,pub effect:Effect}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub a:FaceKey,pub b:FaceKey,pub point_a_mm:V,pub point_b_mm:V,
    pub direction_world:V,pub direction_follows_a:bool,pub limits_mm:[f64;2],pub source:String,pub confirmed:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub assembly:rigid_contact::Scenario,pub variables:Vec<Variable>,pub bindings:Vec<Binding>,
    pub measurements:Vec<Measurement>,pub process:Process,
    /// Optional central differences at zero nominal errors, in variable order.
    #[serde(default)]pub sensitivity_steps:Option<Vec<f64>>,
}
struct Resolved{index:usize,face:FaceKey,offset:V,radius:f64}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
fn unit(v:V)->bool{finite(v)&&(norm(v)-1.).abs()<=1e-10}
fn add(a:V,b:V)->V{std::array::from_fn(|i|a[i]+b[i])}
fn variations(bindings:&[Resolved],x:&[f64])->Result<Variations,String>{
    let mut out=Variations::new();
    for b in bindings{
        let v=out.entry(b.face.clone()).or_default();let a=x[b.index];
        for i in 0..3{v.offset_mm[i]+=b.offset[i]*a;}v.radius_delta_mm+=b.radius*a;
        if !finite(v.offset_mm)||!v.radius_delta_mm.is_finite()||v.radius_delta_mm.abs()>1e12{return Err("manufacturing perturbation overflow".into())}
    }
    Ok(out)
}
pub(crate) struct Model<'a>{prepared:Prepared<'a>,bindings:Vec<Resolved>,measurements:&'a [Measurement]}
pub(crate) enum Outcome{Verified{report:rigid_contact::Report,values:Vec<f64>},Impossible(Vec<usize>),NonPhysical(Vec<usize>),Unverified(rigid_contact::Report)}
impl Model<'_>{
    pub(crate) fn estimated_work(&self,scenario:&Scenario,evaluations:usize)->usize{
        evaluations.saturating_mul(scenario.assembly.max_iterations).saturating_mul(2*self.prepared.active_dof()+13).saturating_mul(scenario.assembly.mates.len())
    }
    pub(crate) fn sample(&self,x:&[f64])->Result<Outcome,String>{
        let var=variations(&self.bindings,x)?;
        match self.prepared.solve(&var)?{
            SampleSolve::ImpossibleSize(i)=>Ok(Outcome::Impossible(i)),
            SampleSolve::NonPhysicalSize(i)=>Ok(Outcome::NonPhysical(i)),
            SampleSolve::Solved(report)=>{
                if !report.verified_nominal_feasible{return Ok(Outcome::Unverified(report))}
                let poses:BTreeMap<_,_>=report.parts.iter().map(|p|(p.occurrence_key.as_str(),&p.pose)).collect();
                let mut values=Vec::new();
                for q in self.measurements{
                    let a=poses.get(q.a.occurrence_key.as_str()).ok_or("missing measurement pose")?;
                    let b=poses.get(q.b.occurrence_key.as_str()).ok_or("missing measurement pose")?;
                    let pa=finite_position::transform(add(q.point_a_mm,var.get(&q.a).map_or([0.;3],|v|v.offset_mm)),a);
                    let pb=finite_position::transform(add(q.point_b_mm,var.get(&q.b).map_or([0.;3],|v|v.offset_mm)),b);
                    let n=if q.direction_follows_a{finite_position::rotate(q.direction_world,a.rotation_vector_rad)}else{q.direction_world};
                    let value=dot(sub(pb,pa),n);
                    if !value.is_finite(){return Err("nonlinear functional measurement overflow".into())}
                    values.push(value);
                }
                Ok(Outcome::Verified{report,values})
            }
        }
    }
}
pub(crate) fn validated<'a>(scene:&ValidatedScene,planes:&'a TrimInput,cylinders:&'a CylinderTrimInput,s:&'a Scenario)->Result<Model<'a>,String>{
    if s.variables.is_empty()||s.variables.len()>48||s.bindings.is_empty()||s.bindings.len()>512||s.measurements.is_empty()||s.measurements.len()>32{
        return Err("invalid nonlinear quality model dimensions".into())
    }
    let prepared=rigid_contact::prepare(scene,planes,cylinders,&s.assembly)?;
    let ids:BTreeMap<_,_>=s.variables.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    if ids.len()!=s.variables.len()||s.variables.iter().any(|v|v.id.trim().is_empty()||v.unit.trim().is_empty()||v.source.trim().is_empty()||
        !v.lower.is_finite()||!v.upper.is_finite()||v.lower>v.upper||v.lower.abs().max(v.upper.abs())>1e12){
        return Err("invalid or duplicate variable evidence".into())
    }
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let trims:BTreeMap<_,_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|(&p.face,p)).collect();
    let parts:BTreeSet<_>=s.assembly.parts.iter().map(|p|p.occurrence_key.as_str()).collect();
    let mut eligible=BTreeSet::<&FaceKey>::new();
    for m in &s.assembly.mates{match m{
        crate::translation_contact::Mate::Planar{a,b,..}=>{eligible.insert(a);eligible.insert(b);},
        crate::translation_contact::Mate::Cylinder{hole,shaft,..}=>{eligible.insert(hole);eligible.insert(shaft);}
    }}
    let mut measurement_ids=BTreeSet::new();
    for m in &s.measurements{
        if !m.confirmed||m.id.trim().is_empty()||!measurement_ids.insert(&m.id)||m.source.trim().is_empty()||
            m.a==m.b||!unit(m.direction_world)||m.limits_mm.iter().any(|x|!x.is_finite())||m.limits_mm[0]>=m.limits_mm[1]{
            return Err("invalid reviewed functional measurement".into())
        }
        for (k,p) in [(&m.a,m.point_a_mm),(&m.b,m.point_b_mm)]{
            if !parts.contains(k.occurrence_key.as_str())||!finite(p){return Err("measurement occurrence or point invalid".into())}
            let f=faces.get(k).ok_or("unknown measurement face")?;
            let AnalyticSurface::Plane(a)=&f.surface else{return Err("nonlinear functional witness requires plane".into())};
            let patch=trims.get(k).ok_or("missing finite planar measurement trim")?;
            let distance=dot(sub(p,a.point_mm),a.normal);
            if !distance.is_finite()||distance.abs()>f.geometric_error_mm.max(1e-9){return Err("functional witness off support".into())}
            let (u,v)=contact::basis(a.normal).ok_or("invalid measurement basis")?;
            let poly=contact::checked_polygon(contact::project(&patch.vertices_mm,patch.vertices_mm[0],u,v))?;
            let xy=contact::project(&[p],patch.vertices_mm[0],u,v)[0];
            for i in 0..poly.len(){let x=poly[i];let y=poly[(i+1)%poly.len()];
                let d=(y[0]-x[0])*(xy[1]-x[1])-(y[1]-x[1])*(xy[0]-x[0]);
                if !d.is_finite()||d<0.{return Err("functional witness outside finite trim".into())}
            }
            eligible.insert(k);
        }
    }
    let mut bindings=Vec::new();let mut used=BTreeSet::new();let mut seen=BTreeSet::new();
    for b in &s.bindings{
        let i=*ids.get(b.variable_id.as_str()).ok_or("unknown variable binding")?;
        if b.source.trim().is_empty()||!eligible.contains(&b.face){return Err("binding must reference a reviewed mate or functional witness".into())}
        let f=faces.get(&b.face).ok_or("unknown perturbed face")?;
        let (kind,offset,radius)=match (&b.effect,&f.surface){
            (Effect::PlaneNormalOffset{mm_per_unit},AnalyticSurface::Plane(_))=>{
                let n=trims.get(&b.face).ok_or("missing finite offset plane")?.outward_normal;
                if !unit(n){return Err("invalid outward plane normal".into())}
                (0,n.map(|x|x*mm_per_unit),0.)
            }
            (Effect::CylinderRadius{mm_per_unit},AnalyticSurface::Cylinder(_))=>(1,[0.;3],*mm_per_unit),
            (Effect::CylinderAxisShift{direction_world,mm_per_unit},AnalyticSurface::Cylinder(c))=>{
                if !unit(*direction_world)||dot(*direction_world,c.axis_direction).abs()>1e-10{return Err("axis shift must be unit transverse direction".into())}
                (2,direction_world.map(|x|x*mm_per_unit),0.)
            }
            _=>return Err("effect incompatible with exact feature type".into())
        };
        if !finite(offset)||!radius.is_finite()||radius.abs()>1e12||offset==[0.;3]&&radius==0.||
            !seen.insert((i,b.face.clone(),kind)){return Err("invalid or duplicate variable face effect".into())}
        let v=&s.variables[i];let width=v.lower.abs().max(v.upper.abs());
        if norm(offset)*width+radius.abs()*width>1e6{return Err("feature variation exceeds reviewed numeric domain".into())}
        bindings.push(Resolved{index:i,face:b.face.clone(),offset,radius});used.insert(i);
    }
    if used.len()!=s.variables.len(){return Err("unused process variable".into())}
    if let Some(steps)=&s.sensitivity_steps{
        if steps.len()!=s.variables.len()||steps.iter().zip(&s.variables).any(|(h,v)|!h.is_finite()||*h<=0.||-*h<v.lower||*h>v.upper){
            return Err("central differences require explicit +/- steps within every reviewed variable interval".into())
        }
    }
    Ok(Model{prepared,bindings,measurements:&s.measurements})
}
pub fn evaluate(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&Scenario)->Result<Value,String>{
    let model=validated(scene,planes,cylinders,s)?;
    let meta=process_records::metadata(&s.process)?;
    let n=s.variables.len();let m=s.measurements.len();
    let local=if s.sensitivity_steps.is_some(){2*n}else{0};
    let cost=model.estimated_work(s,meta.records.saturating_add(local));
    if meta.records>512||cost>30_000_000{return Err("nonlinear process budget exceeded (512 records / 30M estimated mate residual evaluations)".into())}
    let mut moments:Vec<_>=(0..m).map(|_|Moments::default()).collect();
    let mut input_cov=process_records::Covariance::new(n)?;
    let mut assoc:Vec<Vec<_>>=(0..m).map(|_|(0..n).map(|_|Association::default()).collect()).collect();
    let(mut pass,mut functional_reject,mut impossible,mut nonphysical,mut outside,mut unverified,mut errors)=(0usize,0usize,0usize,0usize,0usize,0usize,0usize);
    let mut marginal=vec![0usize;m];let mut size_fail=vec![0usize;s.assembly.mates.len()];
    let mut mate_unverified=vec![0usize;s.assembly.mates.len()];let mut traces=Vec::new();
    let(mut worst_margin,mut representative)=(f64::INFINITY,None);
    let returned=process_records::visit(&s.process,n,512,|x|{
        let index=traces.len();
        if x.iter().zip(&s.variables).any(|(x,v)|*x<v.lower||*x>v.upper){
            outside+=1;traces.push(json!({"record":index,"values":x,"status":"outside_reviewed_domain"}));return Ok(())
        }
        match model.sample(x){
            Ok(Outcome::Verified{report,values})=>{
                input_cov.add(x)?;
                let mut margin=f64::INFINITY;let mut ok=true;
                for (j,(q,v)) in s.measurements.iter().zip(&values).enumerate(){
                    moments[j].add(*v)?;
                    for i in 0..n{assoc[j][i].add(x[i],*v)?;}
                    let gap=(*v-q.limits_mm[0]).min(q.limits_mm[1]-*v);
                    if !gap.is_finite(){return Err("measurement margin overflow".into())}
                    margin=margin.min(gap);if gap<0.{marginal[j]+=1;ok=false;}
                }
                if ok{pass+=1}else{functional_reject+=1}
                if margin<worst_margin{worst_margin=margin;representative=Some(json!({"record":index,"values":x,"functional_values_mm":values,"rigid_report":report}));}
                traces.push(json!({"record":index,"values":x,"functional_values_mm":values,"minimum_functional_margin_mm":margin,
                    "status":if ok{"verified_pose_functional_pass"}else{"verified_pose_functional_reject"}}));
            }
            Ok(Outcome::Impossible(indices))=>{impossible+=1;for &i in &indices{size_fail[i]+=1}
                traces.push(json!({"record":index,"values":x,"status":"insufficient_radial_size_budget","mate_indices":indices}));}
            Ok(Outcome::NonPhysical(indices))=>{nonphysical+=1;traces.push(json!({"record":index,"values":x,"status":"nonphysical_size_unknown","mate_indices":indices}));}
            Ok(Outcome::Unverified(report))=>{unverified+=1;for (i,m) in report.mates.iter().enumerate(){if !m.verified{mate_unverified[i]+=1}}
                traces.push(json!({"record":index,"values":x,"status":"local_pose_unverified","solver_residual_mm":report.solver.max_abs_residual}));}
            Err(e)=>{errors+=1;traces.push(json!({"record":index,"values":x,"status":"evaluation_error_unknown","reason":e}));}
        }Ok(())
    })?;
    let count=returned.records;let unknown=outside+nonphysical+unverified+errors;let failed=impossible+functional_reject;
    if pass+failed+unknown!=count{return Err("joint process count mismatch".into())}
    let mut sensitivity=Vec::new();let mut derivatives=Vec::<Option<Vec<f64>>>::new();
    if let Some(steps)=&s.sensitivity_steps{for (i,h) in steps.iter().enumerate(){
        let mut plus=vec![0.;n];let mut minus=vec![0.;n];plus[i]=*h;minus[i]=-h;
        let p=model.sample(&plus);let q=model.sample(&minus);
        let d=match (p,q){
            (Ok(Outcome::Verified{values:p,..}),Ok(Outcome::Verified{values:q,..}))=>{
                let d:Vec<_>=p.iter().zip(q).map(|(a,b)|(a-b)/(2.*h)).collect();
                if d.iter().all(|x|x.is_finite()){Some(d)}else{None}
            }
            _=>None,
        };
        derivatives.push(d.clone());
        sensitivity.push(json!({"variable_id":s.variables[i].id,"unit":s.variables[i].unit,"step":h,
            "measurement_ids":s.measurements.iter().map(|m|&m.id).collect::<Vec<_>>(),"central_difference_mm_per_unit":d,
            "status":if d.is_some(){"local_pose_workflow_difference_not_global_sensitivity"}else{"unavailable_unverified_perturbed_pose"}}));
    }}
    let attribution_cov=if input_cov.count()==count&&derivatives.len()==n&&derivatives.iter().all(Option::is_some){input_cov.sample_matrix()}else{None};
    let results:Vec<_>=s.measurements.iter().enumerate().map(|(j,q)|{
        let a=&moments[j];let mean=a.mean();let sd=a.sigma();
        // Never compute process capability on the subset selected by local
        // assembly success. All process records must have a measurement.
        // These are descriptive sample indices, not a normality assertion.
        let capability=if a.count()==count&&count>=3{
            mean.zip(sd).and_then(|(mean,sigma)|if sigma>0.{
                let cp=(q.limits_mm[1]-q.limits_mm[0])/(6.*sigma);
                let cpk=((q.limits_mm[1]-mean).min(mean-q.limits_mm[0]))/(3.*sigma);
                (cp.is_finite()&&cpk.is_finite()).then(||json!({"cp":cp,"cpk":cpk,"status":"descriptive_sample_indices_not_validated_process_capability"}))
            }else{None})
        }else{None};
        let associations:Vec<_>=s.variables.iter().enumerate().map(|(i,v)|json!({"variable_id":v.id,"pearson_on_measured_subset":assoc[j][i].pearson()})).collect();
        let attribution=attribution_cov.as_ref().and_then(|cov|{
            let beta:Vec<_>=derivatives.iter().filter_map(|d|d.as_ref().and_then(|v|v.get(j)).copied()).collect();
            process_records::signed_attribution(&beta,cov).ok().map(|a|json!({"variable_ids":s.variables.iter().map(|v|&v.id).collect::<Vec<_>>(),"linearized":a,"observed_sample_variance_mm2":sd.map(|s|s*s).filter(|x|x.is_finite()),"status":"local_linear_signed_covariance_attribution_not_exact_nonlinear_or_causal_share"}))
        });
        json!({"id":q.id,"a":q.a,"b":q.b,"source":q.source,"limits_mm":q.limits_mm,"nominal_cad_mm":dot(sub(q.point_b_mm,q.point_a_mm),q.direction_world),
            "measured_records":a.count(),"mean_mm":mean,"sample_sigma_mm":sd,"observed_range_mm":a.range(),"rejections_on_measured_subset":marginal[j],
            "capability":capability,"associations":associations,"covariance_attribution":attribution,"association_status":"correlation_not_causal_sensitivity_or_variance_share"})
    }).collect();
    let denom=count as f64;
    Ok(json!({"document_key":scene.document_key,"reviewer":s.assembly.reviewer,"source":s.assembly.source,"process":returned,
        "variables":s.variables.iter().map(|v|json!({"id":v.id,"unit":v.unit,"source":v.source,"bounds":[v.lower,v.upper]})).collect::<Vec<_>>(),
        "bindings":s.bindings,"measurements":results,
        "quality":{"records":count,"verified_pass":pass,"verified_functional_reject":functional_reject,"radial_size_reject":impossible,
            "unknown":unknown,"out_of_domain":outside,"nonphysical_size_unknown":nonphysical,"local_pose_unverified":unverified,"evaluation_error":errors,
            "joint_pass_fraction_bounds":[pass as f64/denom,(pass+unknown) as f64/denom],
            "workflow_rejection_ppm_bounds":[1e6*failed as f64/denom,1e6*(failed+unknown) as f64/denom],
            "gaussian_wilson_95":if meta.seed.is_some()&&unknown==0{process_records::wilson_95(pass,count)}else{None}},
        "per_mate_radial_size_rejects":size_fail,"per_mate_local_unverified":mate_unverified,"record_trace":traces,
        "worst_measured_margin_pose":representative,"local_sensitivity":sensitivity,
        "status":"reviewed_nonlinear_assembly_workflow_process_scenario",
        "limitations":"Finite planar normal offsets, cylindrical transverse shifts and radius errors only. Shared variables preserve correlations, not complete deformed B-Rep. Functional failure is at the returned verified local pose, not proof no alternative assembly pose exists. Unknowns are not rejected. Sample capability and PPM are workflow scenario statistics, not validated production rates. No full collision or force equilibrium."}))
}
