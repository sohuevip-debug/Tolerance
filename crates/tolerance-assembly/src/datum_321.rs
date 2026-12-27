//! Ordered 3-2-1 point locator frame, not a surface datum simulator.
//! Primary fixes 3 DOF, secondary 2, tertiary 1. Explicit observations.
use crate::{gdt::{self,DatumSpec,Frame},relations::{dot,norm,sub},mobility::{cross,rank}};
use serde::{Deserialize,Serialize};
use tolerance_drafton_bridge::exchange::ValidatedScene;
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
    pub locator_residuals_mm:[f64;6],pub cumulative_constrained_dof:[usize;3],
    pub primary_minimum_altitude_mm:f64,pub secondary_projected_span_mm:f64,
    pub normal_row_reference_length_mm:f64,pub verified_normal_row_ranks:[usize;3],
    pub status:&'static str,
}
fn unit(a:V)->Result<V,String>{let n=norm(a);if !n.is_finite()||n<=1e-14{return Err("degenerate locator direction".into())}Ok(a.map(|x|x/n))}
fn angle(a:V,b:V)->f64{norm(cross(a,b)).atan2(dot(a,b))}
fn frame(x:V,y:V,z:V,primary:V,secondary:V,tertiary:V)->Frame{
    let dx=dot(sub(secondary,primary),x);let dy=dot(sub(tertiary,primary),y);
    let origin_mm=std::array::from_fn(|i|primary[i]+dx*x[i]+dy*y[i]);
    Frame{origin_mm,x,y,z}
}
pub fn evaluate(scene:&ValidatedScene,s:&Scenario)->Result<Report,String>{
    if s.document_key!=scene.document_key||s.reviewer.trim().is_empty()||s.observations_source.trim().is_empty()||
        !s.minimum_locator_span_mm.is_finite()||s.minimum_locator_span_mm<=0.||
        !s.maximum_normal_angle_rad.is_finite()||s.maximum_normal_angle_rad<=0.||s.maximum_normal_angle_rad>0.5||
        s.primary_points_mm.iter().chain(&s.secondary_points_mm).chain(std::iter::once(&s.tertiary_point_mm)).flatten().any(|x|!x.is_finite()||x.abs()>1e12){
        return Err("invalid or stale 3-2-1 locator scenario".into())
    }
    // Use the exact same nominal support-plane intersection as the GD&T
    // engine and rigid-frame transfer, rather than rebuilding it differently.
    let nominal=gdt::nominal_frame(scene,&s.datum)?;
    let (x0,y0,z0)=(nominal.x,nominal.y,nominal.z);
    let p=s.primary_points_mm;let q=s.secondary_points_mm;
    let a=sub(p[1],p[0]);let b=sub(p[2],p[0]);let area=cross(a,b);
    let span=s.minimum_locator_span_mm;
    let primary_max_edge=norm(a).max(norm(b)).max(norm(sub(p[2],p[1])));
    let altitude=norm(area)/primary_max_edge;
    if !altitude.is_finite()||altitude<span{return Err("primary locator triangle poorly conditioned".into())}
    let mut z=unit(area)?;if dot(z,z0)<0.{z=z.map(|x|-x)}
    // Lock primary orientation; secondary only rotates about its normal.
    let d=sub(q[1],q[0]);let t:V=std::array::from_fn(|i|d[i]-dot(d,z)*z[i]);
    let secondary_span=norm(t);
    if !secondary_span.is_finite()||secondary_span<span{return Err("secondary locator projected span too small".into())}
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
    // Numerical rank of these actual ordered point-normal rows, not a
    // generalized or physical datum simulator. Use relative lever arms and
    // one declared geometry length to avoid mixing millimetres with radians.
    let locators=[(p[0],z),(p[1],z),(p[2],z),(q[0],x),(q[1],x),(s.tertiary_point_mm,y)];
    let length=locators.iter().map(|(v,_)|norm(sub(*v,o))).fold(primary_max_edge.max(secondary_span),f64::max);
    if !length.is_finite()||length<=0.{return Err("invalid locator rank reference length".into())}
    let rows:Vec<Vec<f64>>=locators.iter().map(|(v,n)|{
        let lever=sub(*v,o).map(|q|q/length);
        let m=cross(lever,*n);
        vec![n[0],n[1],n[2],m[0],m[1],m[2]]
    }).collect();
    let ranks=[rank(&rows[..3])?,rank(&rows[..5])?,rank(&rows)?];
    if ranks!=[3,5,6]{return Err("ordered locator point-normal rows numerically rank deficient".into())}
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),observations_source:s.observations_source.clone(),datum:s.datum.clone(),
        origin_shift_mm:sub(o,nominal.origin_mm),nominal,located,angular_deviation_rad:angles,locator_residuals_mm:residual,
        cumulative_constrained_dof:ranks,primary_minimum_altitude_mm:altitude,secondary_projected_span_mm:secondary_span,
        normal_row_reference_length_mm:length,verified_normal_row_ranks:ranks,status:"ideal_ordered_point_locators_not_surface_datum_simulation_or_trim_verification"})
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
