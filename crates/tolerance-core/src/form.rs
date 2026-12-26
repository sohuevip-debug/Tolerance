//! Finite measured-point form evaluation, in mm. Not surface certification.
use serde::{Deserialize,Serialize};
use std::{cmp::Ordering,collections::BinaryHeap};
type P=[f64;2];
type V=[f64;3];
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Geometry{
    Flatness3d{points_mm:Vec<V>,error_mm:f64,max_cells:usize},
    BoundedAxisCylindricity{points_mm:Vec<V>,origin_mm:V,center_box_mm:[P;2],slope_box:[P;2],error_mm:f64,max_cells:usize},
    Straightness2d{points_mm:Vec<P>},
    Circularity{points_mm:Vec<V>,frame_origin_mm:V,axis_direction:V,section_tolerance_mm:f64,center_box_mm:[P;2],error_mm:f64,max_cells:usize},
    ParallelAxisCylindricity{points_mm:Vec<V>,frame_origin_mm:V,axis_direction:V,center_box_mm:[P;2],error_mm:f64,max_cells:usize},
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{pub observation_source:String,pub limit_mm:f64,pub geometry:Geometry}
#[derive(Debug,Serialize)]
pub struct Report{
    pub observation_source:String,pub method:&'static str,pub sample_count:usize,
    pub sampled_width_lower_mm:f64,pub sampled_width_upper_mm:f64,pub limit_mm:f64,
    pub search_center_mm:Option<P>,pub strip_normal:Option<P>,pub axis_anchor_mm:Option<V>,pub direction_3d:Option<V>,pub evaluated_cells:usize,
    pub converged:bool,pub status:&'static str,
}
fn bounded(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
fn dot(a:V,b:V)->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn cross(a:V,b:V)->V{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn normalized(a:V)->Result<V,String>{let n=dot(a,a).sqrt();if !n.is_finite()||n<1e-14{return Err("invalid axis".into())}Ok(a.map(|x|x/n))}
fn project(points:&[V],origin:V,axis:V,section:Option<f64>)->Result<Vec<P>,String>{
    if !origin.iter().chain(&axis).all(|x|bounded(*x))||points.len()<3||points.len()>10000||
        points.iter().flatten().any(|x|!bounded(*x)){return Err("invalid measurement coordinates".into())}
    let n=normalized(axis)?;
    let seed=if n[0].abs()<=0.8{[1.,0.,0.]}else{[0.,1.,0.]};
    let u=normalized(cross(seed,n))?;let v=cross(n,u);
    let mut out=Vec::with_capacity(points.len());
    let mut z_min=f64::INFINITY;let mut z_max=f64::NEG_INFINITY;
    for p in points{
        let d=std::array::from_fn(|i|p[i]-origin[i]);let z=dot(d,n);
        z_min=z_min.min(z);z_max=z_max.max(z);out.push([dot(d,u),dot(d,v)]);
    }
    if let Some(t)=section{
        if !t.is_finite()||t<0.||z_max-z_min>t{return Err("observations not in one perpendicular section".into())}
    }
    Ok(out)
}
fn turn(a:P,b:P,c:P)->f64{(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])}
fn strip(points:&[P])->Result<(f64,P),String>{
    if points.len()<3||points.len()>10000||points.iter().flatten().any(|x|!bounded(*x)){return Err("invalid straightness observations".into())}
    let mut p=points.to_vec();p.sort_by(|a,b|a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));p.dedup();
    if p.len()<3{return Err("need at least three distinct observations".into())}
    let mut hull=Vec::new();
    for &q in &p{while hull.len()>=2&&turn(hull[hull.len()-2],hull[hull.len()-1],q)<=0.{hull.pop();}hull.push(q);}
    let lower=hull.len();
    for &q in p[..p.len()-1].iter().rev(){while hull.len()>lower&&turn(hull[hull.len()-2],hull[hull.len()-1],q)<=0.{hull.pop();}hull.push(q);}
    hull.pop();
    let mut best=f64::INFINITY;let mut normal=[0.,0.];
    for i in 0..hull.len(){
        let a=hull[i];let b=hull[(i+1)%hull.len()];
        let d=[b[0]-a[0],b[1]-a[1]];let length=d[0].hypot(d[1]);if length==0.{continue}
        let n=[-d[1]/length,d[0]/length];
        let (mut lo,mut hi)=(0.0_f64,0.0_f64);
        for q in &hull{let x=(q[0]-a[0])*n[0]+(q[1]-a[1])*n[1];lo=lo.min(x);hi=hi.max(x);}
        if hi-lo<best{best=hi-lo;normal=n;}
    }
    if !best.is_finite(){return Err("degenerate straightness hull".into())}Ok((best,normal))
}
fn spread(points:&[P],c:P)->f64{
    let mut lo=f64::INFINITY;let mut hi=0.0_f64;
    for p in points{let r=(p[0]-c[0]).hypot(p[1]-c[1]);lo=lo.min(r);hi=hi.max(r);}hi-lo
}
#[derive(Clone,Copy)]
struct Cell{lo:P,hi:P,lower:f64}
impl PartialEq for Cell{fn eq(&self,o:&Self)->bool{self.lower.total_cmp(&o.lower)==Ordering::Equal}}
impl Eq for Cell{}
impl PartialOrd for Cell{fn partial_cmp(&self,o:&Self)->Option<Ordering>{Some(self.cmp(o))}}
impl Ord for Cell{fn cmp(&self,o:&Self)->Ordering{o.lower.total_cmp(&self.lower)}}
fn cell(points:&[P],lo:P,hi:P,margin:f64)->(Cell,P,f64){
    let c=std::array::from_fn(|i|lo[i]+(hi[i]-lo[i])/2.);
    let w=spread(points,c);
    let radius=((hi[0]-lo[0])/2.).hypot((hi[1]-lo[1])/2.);
    (Cell{lo,hi,lower:(w-2.*radius-margin).max(0.)},c,w+margin)
}
fn annulus(points:&[P],bounds:[P;2],error:f64,max_cells:usize)->Result<(f64,f64,P,usize,bool),String>{
    if points.len()<3||points.iter().flatten().any(|x|!bounded(*x))||
        bounds.iter().flatten().any(|x|!bounded(*x))||(0..2).any(|i|bounds[0][i]>=bounds[1][i])||
        !error.is_finite()||error<=0.||max_cells<1||max_cells>1_000_000||
        max_cells.saturating_mul(points.len())>20_000_000{return Err("invalid annulus search domain or computational budget".into())}
    let mut unique=points.to_vec();unique.sort_by(|a,b|a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));unique.dedup();
    if unique.len()<3{return Err("need at least three distinct projected observations".into())}
    let scale=points.iter().flatten().chain(bounds.iter().flatten()).fold(1.0_f64,|s,x|s.max(x.abs()));
    let margin=64.*f64::EPSILON*scale;
    let (root,mut center,mut best)=cell(points,bounds[0],bounds[1],margin);
    let mut heap=BinaryHeap::from([root]);let mut count=1;
    while let Some(top)=heap.peek(){
        if best-top.lower<=error||count+2>max_cells{break}
        let c=heap.pop().unwrap();let k=if c.hi[1]-c.lo[1]>c.hi[0]-c.lo[0]{1}else{0};
        let mid=c.lo[k]+(c.hi[k]-c.lo[k])/2.;
        if mid==c.lo[k]||mid==c.hi[k]{heap.push(c);break}
        let mut left=c.hi;left[k]=mid;let mut right=c.lo;right[k]=mid;
        for (lo,hi) in [(c.lo,left),(right,c.hi)]{
            let (child,p,w)=cell(points,lo,hi,margin);count+=1;
            if w<best{best=w;center=p;}
            if child.lower<=best{heap.push(child);}
        }
    }
    let low=heap.peek().map_or(best,|c|c.lower.min(best));
    Ok((low,best,center,count,best-low<=error))
}
pub fn evaluate(s:&Scenario)->Result<Report,String>{
    if s.observation_source.trim().is_empty()||!s.limit_mm.is_finite()||s.limit_mm<0.{return Err("explicit observation evidence and limit required".into())}
    let mut direction_3d=None;let mut axis_anchor_mm=None;
    let (method,n,lo,hi,center,normal,cells,converged)=match &s.geometry{
        Geometry::Flatness3d{points_mm,error_mm,max_cells}=>{
            let r=crate::form3d::flatness(points_mm,*error_mm,*max_cells)?;direction_3d=Some(r.direction);
            ("sampled_minimum_slab_all_normal_charts",points_mm.len(),r.lower,r.upper,None,None,r.cells,r.converged)
        }
        Geometry::BoundedAxisCylindricity{points_mm,origin_mm,center_box_mm,slope_box,error_mm,max_cells}=>{
            let r=crate::form3d::cylinder(points_mm,*origin_mm,*center_box_mm,*slope_box,*error_mm,*max_cells)?;direction_3d=Some(r.direction);axis_anchor_mm=r.center;
            ("sampled_minimum_cylindrical_zone_bounded_axis_domain",points_mm.len(),r.lower,r.upper,None,None,r.cells,r.converged)
        }
        Geometry::Straightness2d{points_mm}=>{
            let (w,n)=strip(points_mm)?;
            let scale=points_mm.iter().flatten().fold(1.0_f64,|s,x|s.max(x.abs()));
            let margin=64.*f64::EPSILON*scale;
            ("sampled_2d_minimum_strip",points_mm.len(),(w-margin).max(0.),w+margin,None,Some(n),0,true)
        }
        Geometry::Circularity{points_mm,frame_origin_mm,axis_direction,section_tolerance_mm,center_box_mm,error_mm,max_cells}=>{
            let p=project(points_mm,*frame_origin_mm,*axis_direction,Some(*section_tolerance_mm))?;
            let (l,h,c,count,done)=annulus(&p,*center_box_mm,*error_mm,*max_cells)?;
            ("sampled_section_bounded_minimum_annulus",p.len(),l,h,Some(c),None,count,done)
        }
        Geometry::ParallelAxisCylindricity{points_mm,frame_origin_mm,axis_direction,center_box_mm,error_mm,max_cells}=>{
            let p=project(points_mm,*frame_origin_mm,*axis_direction,None)?;
            let (l,h,c,count,done)=annulus(&p,*center_box_mm,*error_mm,*max_cells)?;
            ("sampled_parallel_axis_bounded_annulus_not_free_axis_cylindricity",p.len(),l,h,Some(c),None,count,done)
        }
    };
    let status=if hi<=s.limit_mm{"sampled_zone_within_limit"}else if lo>s.limit_mm{"sampled_bounded_zone_exceeds_limit"}else{"indeterminate_numerical_interval"};
    Ok(Report{observation_source:s.observation_source.clone(),method,sample_count:n,sampled_width_lower_mm:lo,sampled_width_upper_mm:hi,limit_mm:s.limit_mm,search_center_mm:center,strip_normal:normal,axis_anchor_mm,direction_3d,evaluated_cells:cells,converged,status})
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn rectangle_strip(){
        let (w,_)=strip(&[[0.,0.],[4.,0.],[4.,0.2],[0.,0.2],[2.,0.1]]).unwrap();
        assert!((w-0.2).abs()<1e-12);
        assert!(strip(&[[0.,0.],[1.,1.],[2.,2.]]).unwrap().0<1e-12);
    }
    #[test]fn exact_circle_and_bounded_offset(){
        let p=[[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]];
        let (l,h,_,_,done)=annulus(&p,[[-0.2,-0.2],[0.2,0.2]],1e-9,100).unwrap();
        assert!(done&&l==0.&&h<1e-9);
        let (l,h,_,_,_)=annulus(&p,[[0.1,-0.01],[0.2,0.01]],1e-4,10000).unwrap();
        assert!(l>0.19&&h>=l&&h<0.21);
    }
    #[test]fn section_and_parallel_axis(){
        let p=[[1.,0.,0.],[-1.,0.,0.],[0.,1.,1.],[0.,-1.,2.]];
        assert!(project(&p,[0.;3],[0.,0.,1.],Some(0.01)).is_err());
        let q=project(&p,[0.;3],[0.,0.,1.],None).unwrap();
        assert!(annulus(&q,[[-0.1,-0.1],[0.1,0.1]],1e-8,100).unwrap().1<1e-8);
    }
    #[test]fn budget_limit_is_not_false_certification(){
        let p=[[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]];
        let (l,h,_,n,done)=annulus(&p,[[0.1,-0.1],[0.3,0.1]],1e-12,1).unwrap();
        assert!(h>l&&n==1&&!done);
    }
}
