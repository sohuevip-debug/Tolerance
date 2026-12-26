//! Finite rigid axis-position evaluation under explicit poses, not a contact
//! solver or automatic tolerance worst-case search.
use serde::{Deserialize,Serialize};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
use crate::{relations::{dot,norm,sub},mobility::cross};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Pose{pub pivot_mm:V,pub translation_mm:V,pub rotation_vector_rad:V}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,pub target:FaceKey,pub reference:FaceKey,
    pub stations_mm:[f64;2],pub target_pose:Pose,pub reference_pose:Pose,pub diameter_limit_mm:f64,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,pub target:FaceKey,pub reference:FaceKey,
    pub target_pose:Pose,pub reference_pose:Pose,pub target_endpoints_mm:[V;2],
    pub reference_axis_point_mm:V,pub reference_axis_direction:V,pub radial_distances_mm:[f64;2],
    pub zone_diameter_mm:f64,pub diameter_limit_mm:f64,pub pose_pass:bool,pub status:&'static str,
}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
pub fn validate(p:&Pose)->Result<(),String>{
    if !finite(p.pivot_mm)||!finite(p.translation_mm)||!finite(p.rotation_vector_rad)||norm(p.rotation_vector_rad)>std::f64::consts::PI{
        return Err("invalid explicit finite pose (rotation magnitude must be <= pi)".into())
    }Ok(())
}
pub(crate) fn rotate(v:V,r:V)->V{
    let t=norm(r);
    let (a,b)=if t<1e-5{let q=t*t;(1.-q/6.+q*q/120.,0.5-q/24.+q*q/720.)}else{(t.sin()/t,(1.-t.cos())/(t*t))};
    let c=cross(r,v);let d=cross(r,c);
    std::array::from_fn(|i|v[i]+a*c[i]+b*d[i])
}
/// Transform a point by a previously validated rigid pose.
pub fn transform(v:V,p:&Pose)->V{
    let q=rotate(sub(v,p.pivot_mm),p.rotation_vector_rad);
    std::array::from_fn(|i|q[i]+p.pivot_mm[i]+p.translation_mm[i])
}
pub fn evaluate(scene:&ValidatedScene,s:Scenario)->Result<Report,String>{
    if scene.document_key!=s.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||s.target==s.reference||
        s.stations_mm.iter().any(|v|!v.is_finite()||v.abs()>1e12)||s.stations_mm[0]>=s.stations_mm[1]||
        !s.diameter_limit_mm.is_finite()||s.diameter_limit_mm<0.{return Err("invalid or stale finite-position scenario".into())}
    validate(&s.target_pose)?;validate(&s.reference_pose)?;
    let cylinder=|key:&FaceKey|{
        let f=scene.faces.iter().find(|f|&f.key==key).ok_or("unknown nominal cylinder")?;
        match &f.surface{AnalyticSurface::Cylinder(q)=>Ok(q),_=>Err("finite axis position requires analytic cylinder")}
    };
    let a=cylinder(&s.reference)?;let b=cylinder(&s.target)?;
    let origin=transform(a.axis_point_mm,&s.reference_pose);
    let n=rotate(a.axis_direction,s.reference_pose.rotation_vector_rad);
    let len=norm(n);if !len.is_finite()||len<1e-14{return Err("invalid rotated reference axis".into())}let n=n.map(|v|v/len);
    let ends=s.stations_mm.map(|z|transform(std::array::from_fn(|i|b.axis_point_mm[i]+z*b.axis_direction[i]),&s.target_pose));
    let radial=ends.map(|p|norm(cross(sub(p,origin),n)));
    let diameter=2.*radial[0].max(radial[1]);
    if !diameter.is_finite()||!finite(origin)||ends.iter().any(|v|!finite(*v))||!dot(n,n).is_finite(){return Err("finite pose arithmetic overflow".into())}
    Ok(Report{document_key:s.document_key,reviewer:s.reviewer,source:s.source,target:s.target,reference:s.reference,target_pose:s.target_pose,reference_pose:s.reference_pose,
        target_endpoints_mm:ends,reference_axis_point_mm:origin,reference_axis_direction:n,radial_distances_mm:radial,zone_diameter_mm:diameter,
        diameter_limit_mm:s.diameter_limit_mm,pose_pass:diameter<=s.diameter_limit_mm,status:"explicit_finite_rigid_pose_only_not_contact_solver_or_worst_case"})
}
#[cfg(test)]
mod tests{
    use super::*;use tolerance_drafton_bridge::exchange::Exchange;
    fn fixture()->(ValidatedScene,Scenario){
        let e:Exchange=serde_json::from_str(include_str!("../../../examples/assembly.exchange.json")).unwrap();
        (e.validate().unwrap(),serde_json::from_str(include_str!("../../../examples/assembly.finite-position.json")).unwrap())
    }
    #[test]fn rotation_preserves_length(){let r=rotate([3.,4.,5.],[0.1,0.2,0.3]);assert!((norm(r)-50.0_f64.sqrt()).abs()<1e-12);}
    #[test]fn finite_angle_not_linear(){
        let(e,s)=fixture();let r=evaluate(&e,s).unwrap();assert!((r.zone_diameter_mm-40.*0.2_f64.sin()).abs()<1e-10);
    }
    #[test]fn common_pose_invariance(){
        let(e,mut s)=fixture();s.reference_pose=Pose{pivot_mm:s.target_pose.pivot_mm,translation_mm:s.target_pose.translation_mm,rotation_vector_rad:s.target_pose.rotation_vector_rad};
        assert!(evaluate(&e,s).unwrap().zone_diameter_mm<1e-10);
    }
}
