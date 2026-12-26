//! Ordered 3-2-1 point locator frame, not a surface datum simulator.
//! Primary fixes 3 DOF, secondary 2, tertiary 1. Explicit observations.
use crate::{gdt::{DatumSpec,Frame},relations::{dot,norm,sub},mobility::cross};
use serde::{Deserialize,Serialize};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,ValidatedScene};
type V=[f64;3];
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub observations_source:String,
    pub datum:DatumSpec,pub primary_points_mm:[V;3],pub secondary_points_mm:[V;2],pub tertiary_point_mm:V,
    pub minimum_locator_span_mm:f64,pub maximum_normal_angle_rad:f64,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub observations_source:String,pub datum:DatumSpec,
    pub nominal:Frame,pub located:Frame,pub origin_shift_mm:V,pub angular_deviation_rad:[f64;3],
    pub locator_residuals_mm:[f64;6],pub cumulative_constrained_dof:[usize;3],pub status:&'static str,
}
fn unit(a:V)->Result<V,String>{let n=norm(a);if !n.is_finite()||n<=1e-14{return Err("degenerate locator direction".into())}Ok(a.map(|x|x/n))}
fn angle(a:V,b:V)->f64{norm(cross(a,b)).atan2(dot(a,b))}
fn frame(x:V,y:V,z:V,primary:V,secondary:V,tertiary:V)->Frame{
    let origin_mm=std::array::from_fn(|i|dot(secondary,x)*x[i]+dot(tertiary,y)*y[i]+dot(primary,z)*z[i]);
    Frame{origin_mm,x,y,z}
}
pub fn evaluate(scene:&ValidatedScene,s:&Scenario)->Result<Report,String>{
    if s.document_key!=scene.document_key||s.reviewer.trim().is_empty()||s.observations_source.trim().is_empty()||
        !s.minimum_locator_span_mm.is_finite()||s.minimum_locator_span_mm<=0.||
        !s.maximum_normal_angle_rad.is_finite()||s.maximum_normal_angle_rad<=0.||s.maximum_normal_angle_rad>0.5||
        s.primary_points_mm.iter().chain(&s.secondary_points_mm).chain(std::iter::once(&s.tertiary_point_mm)).flatten().any(|x|!x.is_finite()||x.abs()>1e12){
        return Err("invalid or stale 3-2-1 locator scenario".into())
    }
    let ds=[&s.datum.primary,&s.datum.secondary,&s.datum.tertiary];
    if ds[0].face==ds[1].face||ds[1].face==ds[2].face||ds[0].face==ds[2].face||
        ds.iter().any(|d|d.face.occurrence_key!=ds[0].face.occurrence_key){return Err("three distinct planar features on one occurrence required".into())}
    let mut planes=Vec::new();
    for d in ds{
        let f=scene.faces.iter().find(|f|f.key==d.face).ok_or("unknown exact datum face")?;
        let AnalyticSurface::Plane(p)=&f.surface else{return Err("locator datum must be nominal plane".into())};
        planes.push((p.point_mm,unit(p.normal.map(|x|if d.reverse_normal{-x}else{x}))?));
    }
    let [(pz,z0),(px,x0),(py,y0)]=[planes[0],planes[1],planes[2]];
    if dot(x0,z0).abs()>1e-10||dot(y0,z0).abs()>1e-10||dot(x0,y0).abs()>1e-10||dot(cross(z0,x0),y0)<1.-1e-10{
        return Err("nominal datum planes not a right-handed orthogonal frame".into())
    }
    let nominal=frame(x0,y0,z0,pz,px,py);
    let p=s.primary_points_mm;let q=s.secondary_points_mm;
    let a=sub(p[1],p[0]);let b=sub(p[2],p[0]);let area=cross(a,b);
    let span=s.minimum_locator_span_mm;
    if norm(a)<span||norm(b)<span||norm(area)/norm(a).max(norm(b))<span{return Err("primary locator triangle poorly conditioned".into())}
    let mut z=unit(area)?;if dot(z,z0)<0.{z=z.map(|x|-x)}
    // Lock primary orientation; secondary only rotates about its normal.
    let d=sub(q[1],q[0]);let t:V=std::array::from_fn(|i|d[i]-dot(d,z)*z[i]);
    if norm(t)<span{return Err("secondary locator projected span too small".into())}
    let mut x=unit(cross(t,z))?;if dot(x,x0)<0.{x=x.map(|v|-v)}
    let y=unit(cross(z,x))?;let x=unit(cross(y,z))?;
    let angles=[angle(x,x0),angle(y,y0),angle(z,z0)];
    if angles.iter().any(|v|*v>s.maximum_normal_angle_rad){return Err("locator frame exceeds reviewed orientation domain".into())}
    let located=frame(x,y,z,p[0],q[0],s.tertiary_point_mm);
    let o=located.origin_mm;
    let residual=[dot(sub(p[0],o),z),dot(sub(p[1],o),z),dot(sub(p[2],o),z),
        dot(sub(q[0],o),x),dot(sub(q[1],o),x),dot(sub(s.tertiary_point_mm,o),y)];
    let scale=s.primary_points_mm.iter().chain(&s.secondary_points_mm).chain(std::iter::once(&s.tertiary_point_mm)).flatten().fold(1.0_f64,|a,b|a.max(b.abs()));
    if residual.iter().any(|r|!r.is_finite()||r.abs()>1024.*f64::EPSILON*scale){return Err("locator residual verification failed".into())}
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),observations_source:s.observations_source.clone(),datum:s.datum.clone(),
        origin_shift_mm:sub(o,nominal.origin_mm),nominal,located,angular_deviation_rad:angles,locator_residuals_mm:residual,
        cumulative_constrained_dof:[3,5,6],status:"ideal_ordered_point_locators_not_surface_datum_simulation_or_trim_verification"})
}
#[cfg(test)]
mod tests{
    use super::*;use tolerance_drafton_bridge::exchange::Exchange;
    fn fixture()->(ValidatedScene,Scenario){
        let e:Exchange=serde_json::from_str(include_str!("../../../examples/gdt.exchange.json")).unwrap();
        (e.validate().unwrap(),serde_json::from_str(include_str!("../../../examples/gdt.datum-321.json")).unwrap())
    }
    #[test]fn translated_frame_and_priority(){
        let(e,s)=fixture();let r=evaluate(&e,&s).unwrap();
        for(i,v)in [0.02,0.03,0.01].iter().enumerate(){assert!((r.origin_shift_mm[i]-v).abs()<1e-12)}
        assert_eq!(r.cumulative_constrained_dof,[3,5,6]);assert!(r.locator_residuals_mm.iter().all(|v|v.abs()<1e-12));
    }
    #[test]fn rejects_degenerate_and_stale(){
        let(e,mut s)=fixture();s.primary_points_mm[2]=s.primary_points_mm[1];assert!(evaluate(&e,&s).is_err());
        let(_,mut s)=fixture();s.document_key="wrong".into();assert!(evaluate(&e,&s).is_err());
    }
    #[test]fn secondary_does_not_tilt_primary(){
        let(e,mut s)=fixture();s.secondary_points_mm[1][2]+=2.;let r=evaluate(&e,&s).unwrap();
        assert_eq!(r.located.z,[0.,0.,1.]);assert!(r.angular_deviation_rad.iter().all(|x|x.abs()<1e-12));
    }
}
