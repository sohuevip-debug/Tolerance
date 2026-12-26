//! Convex translation-only rigid assembly feasibility by cyclic Dykstra
//! projections. Nonlinear radial disks, signed slabs and per-body boxes.
//! An iteration limit is NOT an infeasibility certificate.
use serde::Serialize;
pub type V=[f64;3];
fn dot(a:V,b:V)->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn sub(a:V,b:V)->V{std::array::from_fn(|i|a[i]-b[i])}
fn add(a:V,b:V)->V{std::array::from_fn(|i|a[i]+b[i])}
fn scale(a:V,s:f64)->V{a.map(|x|x*s)}
fn norm(a:V)->f64{dot(a,a).sqrt()}
fn finite(a:V)->bool{a.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
#[derive(Clone,Debug)]
pub struct Body{pub preferred:V,pub lower:V,pub upper:V}
#[derive(Clone,Debug)]
pub enum Domain{
    /// lower <= axis·(translation_b - translation_a) <= upper
    Slab{axis:V,lower:f64,upper:f64},
    /// ||P_axis (translation_b - translation_a) + offset|| <= radius.
    RadialDisk{axis:V,offset:V,radius:f64},
}
#[derive(Clone,Debug)]
pub struct Constraint{pub a:usize,pub b:usize,pub domain:Domain}
#[derive(Debug,Serialize)]
pub struct Report{pub translations_mm:Vec<V>,pub iterations:usize,pub max_violation_mm:f64,
    pub objective_distance_squared_mm2:f64,pub converged:bool,pub feasible_within_residual:bool}
fn unit(a:V)->bool{finite(a)&&(norm(a)-1.).abs()<=1e-10}
fn correction(d:V,domain:&Domain)->V{
    match domain{
        Domain::Slab{axis,lower,upper}=>{let v=dot(d,*axis);scale(*axis,v.clamp(*lower,*upper)-v)}
        Domain::RadialDisk{axis,offset,radius}=>{
            let r=add(sub(d,scale(*axis,dot(d,*axis))),*offset);
            let length=norm(r);
            if length<=*radius||length==0.{[0.;3]}else{scale(r,*radius/length-1.)}
        }
    }
}
fn violation(x:&[V],b:&[Body],c:&[Constraint])->f64{
    let mut v=0.0_f64;
    for (p,q) in x.iter().zip(b){for j in 0..3{v=v.max(q.lower[j]-p[j]).max(p[j]-q.upper[j]);}}
    for q in c{v=v.max(norm(correction(sub(x[q.b],x[q.a]),&q.domain)));}v
}
pub fn solve(b:&[Body],c:&[Constraint],tolerance:f64,max_iterations:usize)->Result<Report,String>{
    if b.len()<2||b.len()>64||c.is_empty()||c.len()>512||!tolerance.is_finite()||tolerance<=0.||tolerance>0.01||
        max_iterations==0||max_iterations>10000{return Err("invalid projection solver budget".into())}
    for q in b{
        if !finite(q.preferred)||!finite(q.lower)||!finite(q.upper)||(0..3).any(|i|q.lower[i]>q.upper[i]){
            return Err("invalid body translation box".into())
        }
    }
    for q in c{
        if q.a>=b.len()||q.b>=b.len()||q.a==q.b{return Err("invalid constraint endpoints".into())}
        match &q.domain{
            Domain::Slab{axis,lower,upper} if unit(*axis)&&lower.is_finite()&&upper.is_finite()&&lower<=upper=>(),
            Domain::RadialDisk{axis,offset,radius} if unit(*axis)&&finite(*offset)&&dot(*axis,*offset).abs()<=1e-9*norm(*offset).max(1.)&&radius.is_finite()&&*radius>=0.=>(),
            _=>return Err("invalid convex constraint domain".into()),
        }
    }
    let mut x:Vec<V>=b.iter().map(|q|q.preferred).collect();
    let mut box_correction=vec![[0.;3];b.len()];
    let mut pair_correction=vec![[0.;3];c.len()];
    let mut converged=false;let mut iterations=0;
    for it in 1..=max_iterations{
        iterations=it;let old=x.clone();
        for (i,q) in b.iter().enumerate(){
            let p=add(x[i],box_correction[i]);
            x[i]=std::array::from_fn(|j|p[j].clamp(q.lower[j],q.upper[j]));box_correction[i]=sub(p,x[i]);
        }
        for (i,q) in c.iter().enumerate(){
            let a=add(x[q.a],pair_correction[i]);let b=sub(x[q.b],pair_correction[i]);
            let delta=scale(correction(sub(b,a),&q.domain),0.5);
            x[q.a]=sub(a,delta);x[q.b]=add(b,delta);pair_correction[i]=delta;
        }
        if x.iter().any(|v|!finite(*v)){return Err("projection iteration overflow".into())}
        let movement=x.iter().zip(&old).map(|(a,b)|norm(sub(*a,*b))).fold(0.,f64::max);
        if movement<=tolerance*0.1&&violation(&x,b,c)<=tolerance{converged=true;break}
    }
    // Return positions inside the exact body boxes, including anchored bodies.
    // Reverify all constraints after this final projection.
    for (p,q) in x.iter_mut().zip(b){for j in 0..3{p[j]=p[j].clamp(q.lower[j],q.upper[j]);}}
    let v=violation(&x,b,c);
    let objective=x.iter().zip(b).map(|(p,q)|dot(sub(*p,q.preferred),sub(*p,q.preferred))).sum::<f64>();
    if !v.is_finite()||!objective.is_finite(){return Err("projection result overflow".into())}
    Ok(Report{translations_mm:x,iterations,max_violation_mm:v,objective_distance_squared_mm2:objective,
        converged:converged&&v<=tolerance,feasible_within_residual:v<=tolerance})
}
#[cfg(test)]
mod tests{
    use super::*;
    fn body(p:V)->Body{Body{preferred:p,lower:[-10.;3],upper:[10.;3]}}
    fn root()->Body{Body{preferred:[0.;3],lower:[0.;3],upper:[0.;3]}}
    #[test]fn three_body_chain(){
        let b=[root(),body([0.;3]),body([0.;3])];
        let c=[Constraint{a:0,b:1,domain:Domain::Slab{axis:[0.,0.,1.],lower:1.,upper:1.}},Constraint{a:1,b:2,domain:Domain::Slab{axis:[0.,0.,1.],lower:2.,upper:2.}}];
        let r=solve(&b,&c,1e-8,2000).unwrap();assert!(r.converged);assert!((r.translations_mm[2][2]-3.).abs()<1e-7);
    }
    #[test]fn radial_disk_projection(){
        let b=[root(),body([3.,4.,2.])];
        let c=[Constraint{a:0,b:1,domain:Domain::RadialDisk{axis:[0.,0.,1.],offset:[0.;3],radius:1.}}];
        let r=solve(&b,&c,1e-8,1000).unwrap();assert!(r.converged);
        assert!((r.translations_mm[1][0]-0.6).abs()<1e-7);assert!((r.translations_mm[1][1]-0.8).abs()<1e-7);assert_eq!(r.translations_mm[1][2],2.);
    }
    #[test]fn incompatible_is_not_claimed_feasible(){
        let b=[root(),root()];let c=[Constraint{a:0,b:1,domain:Domain::Slab{axis:[1.,0.,0.],lower:1.,upper:2.}}];
        let r=solve(&b,&c,1e-8,50).unwrap();assert!(!r.feasible_within_residual&&!r.converged);assert_eq!(r.translations_mm,vec![[0.;3];2]);
    }
}
