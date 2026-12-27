//! Local finite SE(3) solution for reviewed parametric contact correspondences.
//! Reuses the existing rigid transform and bounded nonlinear least-squares
//! engine. No global feasibility, whole-solid separation or friction claim.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,Sample}};
use tolerance_core::bounded_lm;
use crate::{finite_position::{self as pose,Pose},parametric_constraints::{self,ContactKind,Witness},
    parametric_contact::{sub,add,norm,dot},rigid_contact::Part};
type V=[f64;3];
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mate{
    pub id:String,pub a:Witness,pub b:Witness,pub kind:ContactKind,
    pub engineering_evidence:String,
    pub max_tangential_mm:f64,pub max_opposition_rad:f64,
    /// Maximum distance for the reviewed local point correspondence.
    pub max_pair_distance_mm:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,
    pub parts:Vec<Part>,pub mates:Vec<Mate>,
    pub rotation_scale_mm:f64,pub residual_mm:f64,pub max_iterations:usize,
}
#[derive(Debug,Serialize)]
pub struct PartPose{pub occurrence_key:String,pub pose:Pose}
#[derive(Debug,Serialize)]
pub struct MateResult{
    pub id:String,pub a:FaceKey,pub b:FaceKey,
    pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub a_uv:[f64;2],pub b_uv:[f64;2],
    pub a_point_mm:V,pub b_point_mm:V,pub a_normal:V,pub b_normal:V,
    pub signed_gap_mm:f64,pub tangential_offset_mm:f64,pub opposition_error_rad:f64,pub pair_distance_mm:f64,
    pub geometry_error_sum_mm:f64,pub constraints_within_numeric_residual:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,
    pub parts:Vec<PartPose>,pub mates:Vec<MateResult>,pub solver:bounded_lm::Report,
    pub locally_satisfied:bool,pub status:&'static str,
}
struct PreparedMate<'a>{mate:&'a Mate,ia:usize,ib:usize,a:Sample,b:Sample,error:f64}
fn finite(v:f64)->bool{v.is_finite()&&v.abs()<=1e12}
fn valid_gap(kind:&ContactKind)->bool{
    match kind{
        ContactKind::Bilateral{allowed_gap_mm:r}=>r.iter().copied().all(finite)&&r[0]<=r[1],
        ContactKind::Unilateral{minimum_gap_mm:v}=>finite(*v),
    }
}
fn violation(kind:&ContactKind,gap:f64)->f64{
    match kind{
        ContactKind::Bilateral{allowed_gap_mm:r}=>(r[0]-gap).max(gap-r[1]).max(0.0),
        ContactKind::Unilateral{minimum_gap_mm:v}=>(v-gap).max(0.0),
    }
}
fn poses(s:&Scenario,x:&[f64])->Result<Vec<Pose>,String>{
    let p:Vec<_>=s.parts.iter().enumerate().map(|(i,p)|Pose{pivot_mm:p.pivot_mm,
        translation_mm:std::array::from_fn(|j|x[6*i+j]),rotation_vector_rad:std::array::from_fn(|j|x[6*i+3+j]/s.rotation_scale_mm)}).collect();
    for v in &p{pose::validate(v)?}
    Ok(p)
}
fn eval(c:&PreparedMate<'_>,p:&[Pose],s:&Scenario)->Result<(Vec<f64>,MateResult),String>{
    let a=pose::transform(c.a.point_mm,&p[c.ia]);let b=pose::transform(c.b.point_mm,&p[c.ib]);
    let na=pose::rotate(c.a.normal,p[c.ia].rotation_vector_rad);
    let nb=pose::rotate(c.b.normal,p[c.ib].rotation_vector_rad);
    let d=sub(b,a);let gap=dot(na,d);let tangent=norm(sub(d,na.map(|x|gap*x)));
    let chord=norm(add(na,nb));let angle=2.0*(chord*0.5).clamp(0.0,1.0).asin();
    let dist=norm(d);
    if ![gap,tangent,chord,angle,dist].iter().copied().all(finite){return Err("nonfinite parametric pose geometry".into())}
    let m=c.mate;
    let residuals=vec![violation(&m.kind,gap),(tangent-m.max_tangential_mm).max(0.0),
        (chord-2.0*(m.max_opposition_rad*0.5).sin()).max(0.0)*s.rotation_scale_mm,
        (dist-m.max_pair_distance_mm).max(0.0)];
    let ok=residuals.iter().all(|x|x.is_finite()&&*x<=s.residual_mm);
    Ok((residuals,MateResult{id:m.id.clone(),a:m.a.face.clone(),b:m.b.face.clone(),
        a_occt_tshape_id:m.a.occt_tshape_id,b_occt_tshape_id:m.b.occt_tshape_id,a_uv:m.a.uv,b_uv:m.b.uv,
        a_point_mm:a,b_point_mm:b,a_normal:na,b_normal:nb,signed_gap_mm:gap,tangential_offset_mm:tangent,opposition_error_rad:angle,
        pair_distance_mm:dist,geometry_error_sum_mm:c.error,constraints_within_numeric_residual:ok}))
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    if s.document_key!=exchange.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||
        !(2..=16).contains(&s.parts.len())||s.mates.is_empty()||s.mates.len()>128||
        !s.rotation_scale_mm.is_finite()||s.rotation_scale_mm<=0.0||s.rotation_scale_mm>1e6||
        !s.residual_mm.is_finite()||s.residual_mm<=0.0||s.residual_mm>0.01||!(1..=200).contains(&s.max_iterations){
        return Err("invalid parametric finite pose scenario".into())
    }
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let mut index=BTreeMap::new();let mut lower=Vec::new();let mut upper=Vec::new();let mut initial=Vec::new();
    let mut fixed=BTreeSet::new();
    for (i,p) in s.parts.iter().enumerate(){
        if index.insert(p.occurrence_key.as_str(),i).is_some()||!patches.iter().any(|f|f.key.occurrence_key==p.occurrence_key)||
            !p.pivot_mm.iter().copied().all(finite)||p.rotation_bounds_rad.iter().flatten().any(|v|!v.is_finite()||v.abs()>1.0) {
            return Err("invalid finite pose part or rotation chart".into())
        }
        initial.extend(p.initial_translation_mm);initial.extend(p.initial_rotation_rad.map(|v|v*s.rotation_scale_mm));
        lower.extend(p.translation_bounds_mm[0]);lower.extend(p.rotation_bounds_rad[0].map(|v|v*s.rotation_scale_mm));
        upper.extend(p.translation_bounds_mm[1]);upper.extend(p.rotation_bounds_rad[1].map(|v|v*s.rotation_scale_mm));
        if p.translation_bounds_mm[0]==p.translation_bounds_mm[1]&&p.rotation_bounds_rad[0]==p.rotation_bounds_rad[1]{fixed.insert(i);}
    }
    if fixed.is_empty()||initial.iter().chain(&lower).chain(&upper).any(|x|!finite(*x))||
        (0..initial.len()).any(|i|lower[i]>upper[i]||initial[i]<lower[i]||initial[i]>upper[i]){
        return Err("finite pose requires bounded initial state and fixed reference".into())
    }
    let mut ids=BTreeSet::new();let mut used=BTreeSet::new();let mut prepared=Vec::new();let mut graph=vec![Vec::new();s.parts.len()];
    for m in &s.mates{
        if m.id.trim().is_empty()||!ids.insert(m.id.as_str())||m.engineering_evidence.trim().is_empty()||
            !valid_gap(&m.kind)||!finite(m.max_tangential_mm)||m.max_tangential_mm<0.0||
            !finite(m.max_pair_distance_mm)||m.max_pair_distance_mm<=0.0||!m.max_opposition_rad.is_finite()||
            m.max_opposition_rad<0.0||m.max_opposition_rad>std::f64::consts::FRAC_PI_2{return Err("invalid finite contact policy".into())}
        let ia=*index.get(m.a.face.occurrence_key.as_str()).ok_or("missing contact body A")?;
        let ib=*index.get(m.b.face.occurrence_key.as_str()).ok_or("missing contact body B")?;
        if ia==ib{return Err("same-body contact".into())}
        let key=|w:&Witness|(w.face.clone(),w.uv.map(|v|if v==0.0{0}else{v.to_bits()}));
        let ka=key(&m.a);let kb=key(&m.b);
        if !used.insert(if ka<=kb{(ka,kb)}else{(kb,ka)}){return Err("duplicate finite correspondence".into())}
        let (pa,a)=parametric_constraints::sample(&patches,&m.a)?;
        let (pb,b)=parametric_constraints::sample(&patches,&m.b)?;
        graph[ia].push(ib);graph[ib].push(ia);
        prepared.push(PreparedMate{mate:m,ia,ib,a,b,error:pa.geometric_error_mm+pb.geometric_error_mm});
    }
    // Every modeled body component must have an explicit fixed reference.
    let mut reached=fixed.clone();let mut stack:Vec<_>=fixed.iter().copied().collect();
    while let Some(i)=stack.pop(){for &j in &graph[i]{if reached.insert(j){stack.push(j)}}}
    if reached.len()!=s.parts.len(){return Err("unanchored parametric contact component".into())}
    let sol=bounded_lm::solve(&initial,&lower,&upper,s.residual_mm,s.max_iterations,|x|{
        let p=poses(s,x)?;let mut r=Vec::new();
        for c in &prepared{r.extend(eval(c,&p,s)?.0)}
        Ok(r)
    })?;
    let p=poses(s,&sol.parameters)?;let mut mates=Vec::new();
    for c in &prepared{mates.push(eval(c,&p,s)?.1)}
    let locally_satisfied=sol.converged&&mates.iter().all(|m|m.constraints_within_numeric_residual);
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),source:s.source.clone(),
        parts:s.parts.iter().zip(p).map(|(v,pose)|PartPose{occurrence_key:v.occurrence_key.clone(),pose}).collect(),mates,solver:sol,
        locally_satisfied,status:if locally_satisfied{"local_finite_fixed_correspondences_satisfied_not_solid_contact"}else{"local_search_unverified_not_infeasibility_certificate"}})
}
