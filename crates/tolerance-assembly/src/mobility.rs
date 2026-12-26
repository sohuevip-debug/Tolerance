//! Linearized ideal-mate mobility analysis. Planar contact and cylindrical fit
//! candidates are never promoted by geometry alone. The caller explicitly
//! confirms bilateral ideal mates; unilateral contact, friction, clearance
//! motion, preload and nonlinear interference are outside this rank model.
use crate::{contact::{self,ContactPolicy,TrimInput},fit::{self,FitPolicy,CylinderTrimInput},relations::{sub,norm}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum MateKind{IdealPlanar,IdealCylindrical}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct ConfirmedMate{
    pub a:FaceKey,pub b:FaceKey,pub kind:MateKind,
    pub confirmed_ideal_bilateral:bool,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct MobilityScenario{
    pub document_key:String,
    pub fixed_occurrences:Vec<String>,
    pub reference_origin_mm:[f64;3],
    pub reference_length_mm:f64,
    pub mates:Vec<ConfirmedMate>,
}
#[derive(Debug,Serialize)]
pub struct MobilityReport{
    pub modeled_occurrences:usize,pub fixed_occurrences:usize,
    pub free_rigid_body_dof_before_mates:usize,
    pub constraint_rows:usize,pub independent_constraint_rank:usize,
    pub remaining_infinitesimal_dof:usize,pub redundant_constraint_rows:usize,
    pub model:&'static str,
}
pub(crate) fn cross(a:[f64;3],b:[f64;3])->[f64;3]{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn basis(n:[f64;3])->([f64;3],[f64;3]){
    let seed=if n[0].abs()<0.8{[1.,0.,0.]}else{[0.,1.,0.]};
    let c=cross(n,seed);let u=c.map(|x|x/norm(c));(u,cross(n,u))
}
fn pair(a:&FaceKey,b:&FaceKey)->(FaceKey,FaceKey){if a<b{(a.clone(),b.clone())}else{(b.clone(),a.clone())}}
/// Stable row normalization + reorthogonalized Gram-Schmidt. The threshold is
/// numerical rank policy, not a tolerance on engineering geometry.
pub(crate) fn rank(rows:&[Vec<f64>])->Result<usize,String>{
    let mut basis:Vec<Vec<f64>>=Vec::new();
    for r in rows{
        let max=r.iter().map(|x|x.abs()).fold(0.0_f64,f64::max);
        if !r.iter().all(|x|x.is_finite()){return Err("nonfinite Jacobian".into())}
        if max==0.{continue}
        let mut v:Vec<_>=r.iter().map(|x|x/max).collect();
        let len=v.iter().map(|x|x*x).sum::<f64>().sqrt();
        for x in &mut v{*x/=len}
        for _ in 0..2{for q in &basis{
            let d=v.iter().zip(q).map(|(a,b)|a*b).sum::<f64>();
            for(x,y)in v.iter_mut().zip(q){*x-=d*y;}
        }}
        let len=v.iter().map(|x|x*x).sum::<f64>().sqrt();
        if len>1e-9{for x in &mut v{*x/=len}basis.push(v)}
    }
    Ok(basis.len())
}
#[derive(Debug,Serialize)]
pub struct ConstraintRow{
    pub id:String,pub mate_index:usize,pub a:FaceKey,pub b:FaceKey,pub kind:MateKind,
    pub component:&'static str,pub rhs_unit:&'static str,pub direction:[f64;3],pub anchor_mm:[f64;3],
}
#[derive(Debug,Serialize)]
pub struct ConstraintSystem{
    pub free_occurrences:Vec<String>,pub reference_origin_mm:[f64;3],pub reference_length_mm:f64,
    pub rows:Vec<ConstraintRow>,pub normalized_jacobian:Vec<Vec<f64>>,pub mobility:MobilityReport,
}
pub fn system(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&MobilityScenario)->Result<ConstraintSystem,String>{
    if s.document_key!=scene.document_key||planes.document_key!=scene.document_key||cylinders.document_key!=scene.document_key{return Err("mobility document mismatch".into())}
    if !s.reference_origin_mm.iter().all(|x|x.is_finite())||!s.reference_length_mm.is_finite()||
        s.reference_length_mm<=0.||s.mates.len()>256{return Err("invalid mobility policy".into())}
    let occurrences:BTreeSet<&str>=scene.faces.iter().map(|f|f.key.occurrence_key.as_str()).collect();
    if occurrences.is_empty()||occurrences.len()>64{return Err("mobility supports 1..64 analytic occurrences".into())}
    let fixed:BTreeSet<&str>=s.fixed_occurrences.iter().map(String::as_str).collect();
    if fixed.len()!=s.fixed_occurrences.len()||fixed.is_empty()||!fixed.is_subset(&occurrences){return Err("explicit valid fixed occurrence required".into())}
    let free:BTreeMap<_,_>=occurrences.difference(&fixed).enumerate().map(|(i,k)|(*k,i)).collect();
    let dof=free.len()*6;
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let pc=contact::discover(scene,planes,ContactPolicy::default())?;
    let cf=fit::discover(scene,cylinders,FitPolicy::default())?;
    if pc.truncated||cf.truncated{return Err("trim evidence search truncated".into())}
    let plane_pairs:BTreeSet<_>=pc.candidates.iter().map(|c|pair(&c.a,&c.b)).collect();
    let cyl_pairs:BTreeSet<_>=cf.candidates.iter().map(|c|pair(&c.hole,&c.shaft)).collect();
    let mut used=BTreeSet::new();let mut rows=Vec::new();let mut descriptors=Vec::new();
    for (mate_index,m) in s.mates.iter().enumerate(){
        let p=pair(&m.a,&m.b);
        if !m.confirmed_ideal_bilateral||m.a.occurrence_key==m.b.occurrence_key||!used.insert((p.clone(),m.kind)){
            return Err("unconfirmed, duplicate or same-occurrence mate".into())
        }
        let a=faces.get(&m.a).ok_or("missing mate face")?;
        let b=faces.get(&m.b).ok_or("missing mate face")?;
        let (anchor,n)=match (&a.surface,&b.surface,m.kind){
            (AnalyticSurface::Plane(p1),AnalyticSurface::Plane(_),MateKind::IdealPlanar) if plane_pairs.contains(&p)=>(p1.point_mm,p1.normal),
            (AnalyticSurface::Cylinder(c),AnalyticSurface::Cylinder(_),MateKind::IdealCylindrical) if cyl_pairs.contains(&p)=>(c.axis_point_mm,c.axis_direction),
            _=>return Err("confirmed mate lacks finite geometric evidence".into()),
        };
        if !norm(n).is_finite()||(norm(n)-1.).abs()>1e-9{return Err("invalid mate direction".into())}
        let r=sub(anchor,s.reference_origin_mm).map(|x|x/s.reference_length_mm);
        let (u,v)=basis(n);
        // All free body twists use a common reference origin. Point velocity
        // is t + omega × r, translation normalized by reference length.
        let mut add=|t:[f64;3],w:[f64;3],component:&'static str,rhs_unit:&'static str,direction:[f64;3]|{
            let mut row=vec![0.;dof];
            for (key,sign) in [(&m.a.occurrence_key,-1.),(&m.b.occurrence_key,1.)]{
                if let Some(&i)=free.get(key.as_str()){
                    for j in 0..3{row[i*6+j]=sign*t[j];row[i*6+3+j]=sign*w[j];}
                }
            }
            rows.push(row);
            descriptors.push(ConstraintRow{id:format!("mate-{mate_index}:{component}"),mate_index,a:m.a.clone(),b:m.b.clone(),kind:m.kind,component,rhs_unit,direction,anchor_mm:anchor});
        };
        match m.kind{
            MateKind::IdealPlanar=>add(n,cross(r,n),"normal_translation","mm",n),
            MateKind::IdealCylindrical=>{add(u,cross(r,u),"u_translation","mm",u);add(v,cross(r,v),"v_translation","mm",v);}
        }
        add([0.;3],u,"u_rotation","rad",u);add([0.;3],v,"v_rotation","rad",v);
    }
    let independent=rank(&rows)?;
    if independent>dof{return Err("invalid numerical rank".into())}
    let mobility=MobilityReport{modeled_occurrences:occurrences.len(),fixed_occurrences:fixed.len(),free_rigid_body_dof_before_mates:dof,
        constraint_rows:rows.len(),independent_constraint_rank:independent,remaining_infinitesimal_dof:dof-independent,
        redundant_constraint_rows:rows.len()-independent,model:"linearized_ideal_bilateral_mates_not_physical_contact_motion"};
    Ok(ConstraintSystem{free_occurrences:free.keys().map(|k|(*k).to_owned()).collect(),reference_origin_mm:s.reference_origin_mm,reference_length_mm:s.reference_length_mm,rows:descriptors,normalized_jacobian:rows,mobility})
}

pub fn evaluate(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&MobilityScenario)->Result<MobilityReport,String>{Ok(system(scene,planes,cylinders,s)?.mobility)}
