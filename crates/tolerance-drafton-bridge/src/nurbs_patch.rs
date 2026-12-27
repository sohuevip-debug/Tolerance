//! Positive-weight tensor-product NURBS, including exact unwrapped periodic bases.
//! Control net is [u][v], knots expanded with multiplicity; C1 interior only.
use super::*;
use serde::{Serialize,Deserialize};
type V=[f64;3];
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Nurbs {
    pub degree:[usize;2],
    pub knots:[Vec<f64>;2],
    pub poles:Vec<Vec<V>>,
    pub weights:Vec<Vec<f64>>,
    /// Producer/reviewer must certify regularity and uniform |dN/du|, |dN/dv|
    /// on the entire requested rectangular trim, including knot interfaces.
    pub normal_derivative_bound:[f64;2],
    pub regularity_evidence:String,
}
fn invalid()->GeometryError{GeometryError::InvalidGeometry}
fn axis(k:&[f64],p:usize,n:usize)->bool{
    if !(2..=8).contains(&p)||n<=p||n>256||k.len()!=n+p+1||
        !k.iter().all(|v|v.is_finite())||!k.windows(2).all(|w|w[1]>=w[0])||
        k[p]>=k[n]||!(k[n]-k[p]).is_finite() {return false}
    // An unwrapped periodic basis need not be clamped. Only the active
    // interval [k[p], k[n]] is evaluable; every internal join must be C1.
    let mut i=0;
    while i<k.len() {
        let start=i;
        while i<k.len()&&k[i]==k[start]{i+=1}
        let m=i-start;
        if m>p+1||(k[start]>k[p]&&k[start]<k[n]&&m>=p){return false}
    }
    true
}
pub(crate) fn basis(k:&[f64],p:usize,n:usize,t:f64)->(Vec<f64>,Vec<f64>){
    let mut b=vec![0.0;k.len()-1];
    if t==k[n] {
        // Left limit at active end; unlike a clamped basis, exterior knots
        // remain present and repeated knots can move the final nonzero span.
        if let Some(i)=(0..n).rev().find(|&i|k[i]<t&&k[i+1]==t){b[i]=1.0}
    }
    else {for i in 0..b.len(){if k[i]<=t&&t<k[i+1]{b[i]=1.0;break}}}
    let mut lower=Vec::new();
    for d in 1..=p{
        if d==p {lower=b.clone()}
        let mut next=vec![0.0;b.len()-1];
        for i in 0..next.len(){
            let a=k[i+d]-k[i]; let z=k[i+d+1]-k[i+1];
            if a>0.0{next[i]+=(t-k[i])/a*b[i]}
            if z>0.0{next[i]+=(k[i+d+1]-t)/z*b[i+1]}
        }
        b=next;
    }
    let mut der=vec![0.0;n];
    for i in 0..n{
        let a=k[i+p]-k[i]; let z=k[i+p+1]-k[i+1];
        if a>0.0{der[i]+=p as f64/a*lower[i]}
        if z>0.0{der[i]-=p as f64/z*lower[i+1]}
    }
    (b,der)
}
impl Nurbs{
    pub(crate) fn validate(&self,u:[f64;2],v:[f64;2])->Result<(),GeometryError>{
        let a=self.poles.len(); let b=self.poles.first().map_or(0,Vec::len);
        if !axis(&self.knots[0],self.degree[0],a)||!axis(&self.knots[1],self.degree[1],b)||
            a*b>16384||self.weights.len()!=a||
            !self.poles.iter().all(|r|r.len()==b&&r.iter().copied().all(valid_point))||
            !self.weights.iter().all(|r|r.len()==b&&r.iter().all(|w|w.is_finite()&&*w>0.0))||
            !self.normal_derivative_bound.iter().all(|x|x.is_finite()&&*x>=0.0)||
            self.regularity_evidence.trim().is_empty() {return Err(invalid())}
        for (j,(range,n)) in [(u,a),(v,b)].into_iter().enumerate(){
            if range[0]<self.knots[j][self.degree[j]]||range[1]>self.knots[j][n] {return Err(invalid())}
        }
        if !self.point_derivative_bound().iter().all(|x|x.is_finite()){return Err(invalid())}
        Ok(())
    }
    /// Convex-hull diameter bound on distances from any rational point to poles.
    /// Homogeneous derivative control-net differences give the conservative
    /// 2*p*wmax*diameter/(wmin*minimum positive knot interval).
    pub(crate) fn point_derivative_bound(&self)->[f64;2]{
        let mut lo=[f64::INFINITY;3]; let mut hi=[f64::NEG_INFINITY;3];
        for p in self.poles.iter().flatten(){for j in 0..3{lo[j]=lo[j].min(p[j]);hi[j]=hi[j].max(p[j]);}}
        let d=(hi[0]-lo[0]).hypot(hi[1]-lo[1]).hypot(hi[2]-lo[2]);
        let min_w=self.weights.iter().flatten().copied().fold(f64::INFINITY,f64::min);
        let max_w=self.weights.iter().flatten().copied().fold(0.0_f64,f64::max);
        std::array::from_fn(|j|{
            let span=self.knots[j].windows(2).map(|w|w[1]-w[0]).filter(|v|*v>0.0).fold(f64::INFINITY,f64::min);
            2.0*self.degree[j] as f64*(max_w/min_w)*d/span
        })
    }
    pub(crate) fn sample(&self,u:f64,v:f64)->Result<(V,V),GeometryError>{
        let (point,du,dv)=self.differential(u,v)?;
        Ok((point,unit(cross(unit(du)?,unit(dv)?))?))
    }
    pub(crate) fn differential(&self,u:f64,v:f64)->Result<(V,V,V),GeometryError>{
        let (a,da)=basis(&self.knots[0],self.degree[0],self.poles.len(),u);
        let (b,db)=basis(&self.knots[1],self.degree[1],self.poles[0].len(),v);
        let max_w=self.weights.iter().flatten().copied().fold(0.0_f64,f64::max);
        let origin=self.poles[0][0];
        let mut h=[[0.0;3];3]; let mut w=[0.0;3];
        for i in 0..a.len(){for j in 0..b.len(){
            let weight=self.weights[i][j]/max_w;
            let coeff=[a[i]*b[j]*weight,da[i]*b[j]*weight,a[i]*db[j]*weight];
            let p=sub(self.poles[i][j],origin);
            for k in 0..3{w[k]+=coeff[k];for l in 0..3{h[k][l]+=coeff[k]*p[l]}}
        }}
        if !w[0].is_finite()||w[0]<=0.0{return Err(invalid())}
        let p=h[0].map(|x|x/w[0]);
        let du=std::array::from_fn(|j|(h[1][j]-p[j]*w[1])/w[0]);
        let dv=std::array::from_fn(|j|(h[2][j]-p[j]*w[2])/w[0]);
        let point=std::array::from_fn(|j|p[j]+origin[j]);
        if !valid_point(point)||!valid_point(du)||!valid_point(dv){return Err(invalid())}
        Ok((point,du,dv))
    }
}
