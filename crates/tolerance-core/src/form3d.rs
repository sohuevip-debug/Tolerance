//! Minimum-zone searches on finite observed points. Numerical bounds for the
//! specified parameter domain, not certification of an entire surface.
use std::{cmp::Ordering,collections::BinaryHeap};
type V=[f64;3];
fn dot(a:V,b:V)->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn sub(a:V,b:V)->V{std::array::from_fn(|i|a[i]-b[i])}
fn cross(a:V,b:V)->V{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn norm(v:V)->f64{dot(v,v).sqrt()}
fn unit(v:V)->V{let n=norm(v);v.map(|x|x/n)}
fn valid(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
#[derive(Debug)]
pub struct Result3d{pub lower:f64,pub upper:f64,pub center:Option<V>,pub direction:V,pub cells:usize,pub converged:bool}
#[derive(Clone,Copy)]
struct Cell<const N:usize>{lo:[f64;N],hi:[f64;N],chart:usize,lower:f64}
impl<const N:usize> PartialEq for Cell<N>{fn eq(&self,o:&Self)->bool{self.lower.total_cmp(&o.lower)==Ordering::Equal}}
impl<const N:usize> Eq for Cell<N>{}
impl<const N:usize> PartialOrd for Cell<N>{fn partial_cmp(&self,o:&Self)->Option<Ordering>{Some(self.cmp(o))}}
impl<const N:usize> Ord for Cell<N>{fn cmp(&self,o:&Self)->Ordering{o.lower.total_cmp(&self.lower)}}
fn search<const N:usize>(roots:Vec<([f64;N],[f64;N],usize)>,weights:[f64;N],margin:f64,error:f64,max_cells:usize,
    eval:impl Fn([f64;N],usize)->f64)->(f64,f64,[f64;N],usize,usize,bool){
    let make=|lo:[f64;N],hi:[f64;N],chart:usize|{
        let mid=std::array::from_fn(|i|lo[i]+(hi[i]-lo[i])/2.);
        let width=eval(mid,chart);
        // Sum coordinate-wise Lipschitz bounds; conservative over the box.
        let delta=(0..N).map(|i|weights[i]*(hi[i]-lo[i])/2.).sum::<f64>();
        (Cell{lo,hi,chart,lower:(width-delta-margin).max(0.)},mid,width+margin)
    };
    let mut heap=BinaryHeap::new();let mut best=f64::INFINITY;let mut at=[0.;N];let mut best_chart=0;let mut count=0;
    for (lo,hi,chart) in roots{let(c,p,w)=make(lo,hi,chart);count+=1;if w<best{best=w;at=p;best_chart=chart;}heap.push(c);}
    while let Some(t)=heap.peek(){
        if best-t.lower<=error||count+2>max_cells{break}
        let c=heap.pop().unwrap();
        let k=(0..N).max_by(|&i,&j|(weights[i]*(c.hi[i]-c.lo[i])).total_cmp(&(weights[j]*(c.hi[j]-c.lo[j])))).unwrap();
        let mid=c.lo[k]+(c.hi[k]-c.lo[k])/2.;
        if mid==c.lo[k]||mid==c.hi[k]{heap.push(c);break}
        let mut left=c.hi;left[k]=mid;let mut right=c.lo;right[k]=mid;
        for (lo,hi) in [(c.lo,left),(right,c.hi)]{
            let(child,p,w)=make(lo,hi,c.chart);count+=1;
            if w<best{best=w;at=p;best_chart=c.chart;}
            if child.lower<=best{heap.push(child);}
        }
    }
    let lower=heap.peek().map_or(best,|c|c.lower.min(best));
    (lower,best,at,best_chart,count,best-lower<=error)
}
fn validate(points:&[V],error:f64,max_cells:usize,min:usize)->Result<(),String>{
    if points.len()<4||points.len()>10000||points.iter().flatten().any(|x|!valid(*x))||
        !error.is_finite()||error<=0.||max_cells<min||max_cells>1_000_000||
        max_cells.saturating_mul(points.len())>20_000_000{return Err("invalid 3D form observations/search budget".into())}
    let mut p=points.to_vec();p.sort_by(|a,b|a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])).then(a[2].total_cmp(&b[2])));p.dedup();
    if p.len()<4{return Err("at least four distinct observations required".into())}Ok(())
}
fn normal(p:[f64;2],chart:usize)->V{
    let mut a=[0.;3];a[chart]=1.;a[(chart+1)%3]=p[0];a[(chart+2)%3]=p[1];unit(a)
}
/// Three overlapping charts cover all unoriented normals. Normalization
/// of a vector with a fixed unit component has derivative norm <= 1.
/// Projection range is Lipschitz in the normal with constant <= 2R.
pub fn flatness(points:&[V],error:f64,max_cells:usize)->Result<Result3d,String>{
    validate(points,error,max_cells,3)?;
    let p:Vec<_>=points.iter().map(|v|sub(*v,points[0])).collect();
    let r=p.iter().map(|v|norm(*v)).fold(0.,f64::max);
    let scale=points.iter().flatten().fold(1.0_f64,|a,x|a.max(x.abs())).max(r);
    let margin=256.*f64::EPSILON*scale;
    let eval=|q,chart|{let n=normal(q,chart);let(mut lo,mut hi)=(0.0_f64,0.0_f64);for &v in &p{let x=dot(v,n);lo=lo.min(x);hi=hi.max(x);}hi-lo};
    let(l,h,q,chart,cells,converged)=search((0..3).map(|i|([-1.;2],[1.;2],i)).collect(),[2.*r;2],margin,error,max_cells,eval);
    Ok(Result3d{lower:l,upper:h,center:None,direction:normal(q,chart),cells,converged})
}
/// Search lines through (cx,cy,0) with direction normalize(sx,sy,1)
/// in world-aligned coordinates relative to origin. Slopes and center
/// are bounded explicitly; this is not an unrestricted axis search.
pub fn cylinder(points:&[V],origin:V,center_box:[[f64;2];2],slope_box:[[f64;2];2],error:f64,max_cells:usize)->Result<Result3d,String>{
    validate(points,error,max_cells,1)?;
    if origin.iter().any(|x|!valid(*x))||center_box.iter().flatten().any(|x|!valid(*x))||
        slope_box.iter().flatten().any(|x|!x.is_finite()||x.abs()>1.)||
        (0..2).any(|i|center_box[0][i]>=center_box[1][i]||slope_box[0][i]>=slope_box[1][i]){
        return Err("invalid axis center/slope domain".into())
    }
    let p:Vec<_>=points.iter().map(|v|sub(*v,origin)).collect();
    let r=p.iter().map(|v|norm(*v)).fold(0.,f64::max)
        +center_box.iter().flatten().map(|x|x.abs()).fold(0.,f64::max)*2.;
    let scale=points.iter().flatten().chain(&origin).fold(1.0_f64,|a,x|a.max(x.abs())).max(r);
    let margin=256.*f64::EPSILON*scale;
    let eval=|q:[f64;4],_|{let c=[q[0],q[1],0.];let n=unit([q[2],q[3],1.]);let(mut lo,mut hi)=(f64::INFINITY,0.0_f64);
        for &v in &p{let d=norm(cross(sub(v,c),n));lo=lo.min(d);hi=hi.max(d);}hi-lo};
    // Distance to a line is Lipschitz in its anchor and direction, with
    // constants 1 and R (cross product). Range doubles these constants.
    let lo=[center_box[0][0],center_box[0][1],slope_box[0][0],slope_box[0][1]];
    let hi=[center_box[1][0],center_box[1][1],slope_box[1][0],slope_box[1][1]];
    let(l,h,q,_,cells,converged)=search(vec![(lo,hi,0)],[2.,2.,2.*r,2.*r],margin,error,max_cells,eval);
    Ok(Result3d{lower:l,upper:h,center:Some([origin[0]+q[0],origin[1]+q[1],origin[2]]),direction:unit([q[2],q[3],1.]),cells,converged})
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn planar_and_thickness(){
        let p=[[0.,0.,0.],[2.,0.,0.],[2.,2.,0.],[0.,2.,0.]];
        let r=flatness(&p,1e-8,100).unwrap();assert!(r.converged&&r.upper<1e-8);
        let p=[[0.,0.,0.],[2.,0.,0.],[2.,2.,0.],[0.,2.,0.],[0.,0.,0.1],[2.,0.,0.1],[2.,2.,0.1],[0.,2.,0.1]];
        let r=flatness(&p,0.001,10000).unwrap();assert!(r.lower<=0.1&&r.upper>=0.1&&r.upper<0.101);
    }
    #[test]fn tilted_cylinder(){
        let slope=0.1;let n=unit([slope,0.,1.]);let u=unit([1.,0.,-slope]);let v=[0.,1.,0.];
        let mut p=Vec::new();for z in [-5.,5.]{for e in [u,u.map(|x|-x),v,v.map(|x|-x)]{p.push(std::array::from_fn(|i|z*n[i]+2.*e[i]));}}
        let r=cylinder(&p,[0.;3],[[-0.5,-0.5],[0.5,0.5]],[[0.,-0.1],[0.2,0.1]],1e-8,100).unwrap();
        assert!(r.converged&&r.upper<1e-8&&(r.direction[0]-n[0]).abs()<1e-12);
    }
    #[test]fn invalid_and_unconverged(){
        let p=[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]];
        let r=flatness(&p,1e-12,3).unwrap();assert!(!r.converged&&r.lower<=r.upper);
        assert!(cylinder(&p,[0.;3],[[-1.,-1.],[1.,1.]],[[-2.,-1.],[1.,1.]],1e-4,100).is_err());
    }
}
