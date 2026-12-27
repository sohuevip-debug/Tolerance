//! Transfer reviewed observations between explicit orthonormal datum frames.
//! No best fit, surface simulation, datum mobility or independent tolerance inference.
use crate::{gdt::Frame,finite_position::{self as pose,Pose},relations::{dot,sub,norm},mobility::cross};
type V=[f64;3];
fn valid(f:&Frame)->bool{
    f.origin_mm.iter().chain(&f.x).chain(&f.y).chain(&f.z).all(|x|x.is_finite()&&x.abs()<=1e12)&&
        [f.x,f.y,f.z].iter().all(|v|(norm(*v)-1.0).abs()<=1e-9)&&
        dot(f.x,f.y).abs()<=1e-9&&dot(f.x,f.z).abs()<=1e-9&&dot(f.y,f.z).abs()<=1e-9&&dot(cross(f.x,f.y),f.z)>=1.0-1e-9
}
pub fn rigid(nominal:&Frame,p:&Pose)->Result<Frame,String>{
    pose::validate(p)?;
    if !valid(nominal){return Err("invalid nominal datum frame".into())}
    let f=Frame{origin_mm:pose::transform(nominal.origin_mm,p),x:pose::rotate(nominal.x,p.rotation_vector_rad),
        y:pose::rotate(nominal.y,p.rotation_vector_rad),z:pose::rotate(nominal.z,p.rotation_vector_rad)};
    if !valid(&f){return Err("invalid rigid datum frame".into())}Ok(f)
}
/// Express a world observation in the located frame, then reconstruct it in
/// the nominal frame. The nominal GD&T engine can then evaluate unchanged.
pub fn transfer(point:V,located:&Frame,nominal:&Frame)->Result<V,String>{
    if !valid(located)||!valid(nominal)||point.iter().any(|v|!v.is_finite()||v.abs()>1e12){return Err("invalid datum-frame transfer input".into())}
    let d=sub(point,located.origin_mm);let c=[dot(d,located.x),dot(d,located.y),dot(d,located.z)];
    let out=std::array::from_fn(|i|nominal.origin_mm[i]+c[0]*nominal.x[i]+c[1]*nominal.y[i]+c[2]*nominal.z[i]);
    if out.iter().any(|v|!v.is_finite()||v.abs()>1e12){return Err("datum-frame transfer overflow".into())}Ok(out)
}
