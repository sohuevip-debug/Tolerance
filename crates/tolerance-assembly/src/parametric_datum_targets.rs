//! Nominal 3-2-1 point-normal datum-target hypotheses from functional contact
//! evidence. This is not a standard datum simulator or actual datum reference
//! frame; contact design intent, precedence and feature-control requirements
//! remain explicit engineering decisions.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,Surface}};
use crate::{parametric_model_draft as draft,parametric_semantic::{self as ai,Role},
    mobility::{rank,cross},parametric_contact::{dot,norm,sub}};
type V=[f64;3];
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:draft::Request,
    pub max_targets_per_body:usize,pub max_hypotheses:usize,pub max_geometry_checks:usize,
    pub parallel_angle_rad:f64,pub orthogonal_error_rad:f64,pub minimum_point_spacing_mm:f64,
}
#[derive(Clone,Debug,Serialize)]
pub struct TargetPoint{
    pub face:FaceKey,pub occt_tshape_id:u64,pub uv:[f64;2],pub point_mm:V,pub material_side_normal:V,
    pub contact_id:String,pub semantic_role:Role,pub score_margin:f64,pub evidence:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct DatumTargetHypothesis{
    pub id:String,pub occurrence_key:String,pub primary_targets:[TargetPoint;3],
    pub secondary_targets:[TargetPoint;2],pub tertiary_target:TargetPoint,
    pub primary_normal:V,pub secondary_normal:V,pub tertiary_normal:V,
    pub primary_row_rank:usize,pub primary_secondary_row_rank:usize,pub total_row_rank:usize,
    pub reference_origin_mm:V,pub normal_row_reference_length_mm:f64,
    pub confirmed:bool,pub datum_reference_frame_id:Option<String>,pub engineering_evidence:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct FeatureHypothesis{
    pub face:FaceKey,pub occt_tshape_id:u64,pub candidate_contact_ids:Vec<String>,
    pub datum_target_hypothesis_ids:Vec<String>,pub categories:Vec<&'static str>,
    pub cone_section_v_hypotheses:Vec<f64>,
    pub profile_reference_size_mm:Option<f64>,pub tolerance_value:Option<f64>,
    pub datum_reference_frame_id:Option<String>,pub material_modifier:Option<String>,
    pub standard_clause:Option<String>,pub confirmed:bool,
}
#[derive(Debug,Serialize)]
pub struct BodyCoverage{
    pub occurrence_key:String,pub retained_targets:usize,pub omitted_targets:usize,
    pub generated_hypotheses:usize,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub model_id:String,pub training_data_id:String,
    pub draft_search_incomplete:bool,pub omitted_draft_contacts:usize,
    pub geometry_checks:usize,pub hypothesis_search_truncated:bool,
    pub bodies:Vec<BodyCoverage>,pub datum_target_hypotheses:Vec<DatumTargetHypothesis>,
    pub feature_hypotheses:Vec<FeatureHypothesis>,pub basis:&'static str,
}
fn target(c:&draft::ContactDraft,w:&draft::WitnessDraft)->TargetPoint{
    TargetPoint{face:w.face.clone(),occt_tshape_id:w.occt_tshape_id,uv:w.uv,point_mm:w.point_mm,
        material_side_normal:w.normal,contact_id:c.id.clone(),semantic_role:c.role,score_margin:c.score_margin,evidence:None}
}
fn row(t:&TargetPoint,o:V,scale:f64)->Vec<f64>{
    let n=t.material_side_normal;let r=cross(sub(t.point_mm,o),n);
    vec![n[0],n[1],n[2],r[0]/scale,r[1]/scale,r[2]/scale]
}
fn aligned(a:&TargetPoint,b:&TargetPoint,c:f64)->bool{dot(a.material_side_normal,b.material_side_normal)>=c}
fn orthogonal(a:&TargetPoint,b:&TargetPoint,s:f64)->bool{dot(a.material_side_normal,b.material_side_normal).abs()<=s}
fn spaced(a:&TargetPoint,b:&TargetPoint,min:f64)->bool{norm(sub(a.point_mm,b.point_mm))>=min}
fn distinct(candidate:&TargetPoint,other:&[&TargetPoint],min:f64)->bool{
    other.iter().all(|q|candidate.contact_id!=q.contact_id&&spaced(candidate,q,min))
}
fn checked(c:&mut usize,max:usize)->bool{
    if *c>=max{false}else{*c+=1;true}
}
pub fn build(exchange:&Exchange,r:&Request,m:&ai::Model)->Result<Report,String>{
    if !(6..=24).contains(&r.max_targets_per_body)||!(1..=256).contains(&r.max_hypotheses)||
        !(1..=100_000).contains(&r.max_geometry_checks)||!r.parallel_angle_rad.is_finite()||
        !(0.0..=0.25).contains(&r.parallel_angle_rad)||!r.orthogonal_error_rad.is_finite()||
        !(0.0..=0.25).contains(&r.orthogonal_error_rad)||!r.minimum_point_spacing_mm.is_finite()||r.minimum_point_spacing_mm<=0.0{
        return Err("invalid datum-target hypothesis search policy".into())
    }
    let d=draft::build(exchange,&r.model,m)?;
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let mut groups:BTreeMap<String,Vec<TargetPoint>>=d.bodies.iter().map(|b|(b.occurrence_key.clone(),Vec::new())).collect();
    // Preserve unilateral and bilateral role separately: these rows are just
    // nominal point-normal rank diagnostics, not a proof of fixture closure.
    for c in &d.proposed_contacts{
        if !matches!(c.role,Role::BilateralLocator|Role::UnilateralSupport){continue}
        for w in [&c.a,&c.b]{
            groups.get_mut(&w.face.occurrence_key).ok_or("unknown target body")?.push(target(c,w));
        }
    }
    let cosine=r.parallel_angle_rad.cos();let sine=r.orthogonal_error_rad.sin();
    let o=d.reference_origin_mm;let scale=d.reference_length_mm;
    let mut hypotheses=Vec::new();let mut bodies=Vec::new();let mut checks=0usize;let mut truncated=false;
    for (key,mut points) in groups{
        points.sort_by(|a,b|b.score_margin.total_cmp(&a.score_margin).then(a.face.cmp(&b.face)).then(a.contact_id.cmp(&b.contact_id)));
        let omitted=points.len().saturating_sub(r.max_targets_per_body);points.truncate(r.max_targets_per_body);
        if omitted>0{truncated=true}
        let before=hypotheses.len();let n=points.len();let mut local_budget=false;
        if hypotheses.len()>=r.max_hypotheses||checks>=r.max_geometry_checks{local_budget=true;}
        else if n>=6{
            'search:for i in 0..n{for j in i+1..n{for k in j+1..n{
                if !checked(&mut checks,r.max_geometry_checks){local_budget=true;break 'search}
                let a=&points[i];let b=&points[j];let c=&points[k];
                if !aligned(a,b,cosine)||!aligned(a,c,cosine)||!aligned(b,c,cosine)||
                    !distinct(b,&[a],r.minimum_point_spacing_mm)||!distinct(c,&[a,b],r.minimum_point_spacing_mm){continue}
                let primary=vec![row(a,o,scale),row(b,o,scale),row(c,o,scale)];
                if rank(&primary)?!=3{continue}
                for l in 0..n{for h in l+1..n{
                    if !checked(&mut checks,r.max_geometry_checks){local_budget=true;break 'search}
                    let y=&points[l];let z=&points[h];
                    if !distinct(y,&[a,b,c],r.minimum_point_spacing_mm)||!distinct(z,&[a,b,c,y],r.minimum_point_spacing_mm)||
                        !aligned(y,z,cosine)||![a,b,c].iter().all(|p|orthogonal(p,y,sine)&&orthogonal(p,z,sine)){continue}
                    let mut first_five=primary.clone();first_five.push(row(y,o,scale));first_five.push(row(z,o,scale));
                    if rank(&first_five)?!=5{continue}
                    for t in 0..n{
                        if !checked(&mut checks,r.max_geometry_checks){local_budget=true;break 'search}
                        let x=&points[t];
                        if !distinct(x,&[a,b,c,y,z],r.minimum_point_spacing_mm)||
                            ![a,b,c,y,z].iter().all(|p|orthogonal(p,x,sine)){continue}
                        let mut six=first_five.clone();six.push(row(x,o,scale));
                        if rank(&six)?!=6{continue}
                        hypotheses.push(DatumTargetHypothesis{id:format!("datum-target-{}",hypotheses.len()+1),occurrence_key:key.clone(),
                            primary_targets:[a.clone(),b.clone(),c.clone()],secondary_targets:[y.clone(),z.clone()],tertiary_target:x.clone(),
                            primary_normal:a.material_side_normal,secondary_normal:y.material_side_normal,tertiary_normal:x.material_side_normal,
                            primary_row_rank:3,primary_secondary_row_rank:5,total_row_rank:6,reference_origin_mm:o,
                            normal_row_reference_length_mm:scale,confirmed:false,datum_reference_frame_id:None,engineering_evidence:None});
                        if hypotheses.len()>=r.max_hypotheses{local_budget=true;break 'search}
                    }
                }}
            }}}
        }
        truncated|=local_budget;
        let count=hypotheses.len()-before;
        bodies.push(BodyCoverage{occurrence_key:key,retained_targets:n,omitted_targets:omitted,generated_hypotheses:count,
            status:if local_budget{"bounded_search_incomplete"}else if count>0{"unconfirmed_point_target_hypotheses"}
                else if n<6{"insufficient_retained_support_points"}else{"no_3_2_1_hypothesis_in_retained_points"}});
    }
    let mut face_data:BTreeMap<(FaceKey,u64),(BTreeSet<String>,Vec<f64>)>=BTreeMap::new();
    for c in &d.proposed_contacts{for t in [&c.a,&c.b]{
        let e=face_data.entry((t.face.clone(),t.occt_tshape_id)).or_default();e.0.insert(c.id.clone());e.1.push(t.uv[1]);
    }}
    let mut features=Vec::new();
    for ((face,id),(contacts,mut vs)) in face_data{
        let p=patches.iter().find(|p|p.key==face&&p.occt_tshape_id==id).ok_or("missing feature hypothesis native face")?;
        let mut categories=vec!["surface_profile_width"];
        match &p.patch.surface{
            Surface::Cone{..}=>categories.extend(["cone_section_diameter","cone_semi_angle","cone_axis_orientation_hypothesis"]),
            Surface::Sphere{..}=>{categories.push("sphere_diameter");vs.clear();}
            Surface::Torus{..}=>{categories.extend(["torus_major_diameter","torus_minor_diameter"]);vs.clear();}
            Surface::Nurbs{..}=>vs.clear(),
        }
        vs.sort_by(f64::total_cmp);vs.dedup_by(|a,b|*a==*b);
        let datum_ids=hypotheses.iter().filter(|h|h.occurrence_key==face.occurrence_key).map(|h|h.id.clone()).collect();
        features.push(FeatureHypothesis{face,occt_tshape_id:id,candidate_contact_ids:contacts.into_iter().collect(),
            datum_target_hypothesis_ids:datum_ids,categories,cone_section_v_hypotheses:vs,profile_reference_size_mm:None,
            tolerance_value:None,datum_reference_frame_id:None,material_modifier:None,standard_clause:None,confirmed:false});
    }
    Ok(Report{document_key:d.document_key,model_id:d.model_id,training_data_id:d.training_data_id,
        draft_search_incomplete:d.search_incomplete,omitted_draft_contacts:d.omitted_draft_contacts,geometry_checks:checks,
        hypothesis_search_truncated:truncated,bodies,datum_target_hypotheses:hypotheses,feature_hypotheses:features,
        basis:"Candidate 3-2-1 point-normal rows on reviewed parametric witnesses, with spacing, approximate within-group normal alignment, between-group orthogonality and rank 3/5/6. Does not establish actual datum target areas, simulator, unilateral force closure, datum frame, feature-control frame, GD&T tolerance or design intent."})
}
