//! Reviewed linear UV wire domain. Exclusion is conservative: any cell
//! touching an edge AABB, or with ambiguous parity, stays in the cover.
use serde::{Serialize,Deserialize};
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinearTrim {
    pub loops:Vec<Vec<[f64;2]>>,
    pub evidence:String,
}
impl LinearTrim{
    pub fn validate(&self,u:[f64;2],v:[f64;2])->bool{
        let mut count=0usize;
        if self.loops.is_empty()||self.loops.len()>128||self.evidence.trim().is_empty(){return false}
        for l in &self.loops{
            count=count.saturating_add(l.len());
            if l.len()<3||count>4096||l.iter().any(|p|!p[0].is_finite()||!p[1].is_finite()||
                p[0]<u[0]||p[0]>u[1]||p[1]<v[0]||p[1]>v[1]){return false}
            if (0..l.len()).any(|i|l[i]==l[(i+1)%l.len()]){return false}
        }
        true
    }
    /// True = cannot exclude. Even-odd domain assertion is supplied by the
    /// reviewer; this is not a B-Rep topology validity checker.
    pub fn keep_cell(&self,u:[f64;2],v:[f64;2])->bool{
        let x=u[0]+(u[1]-u[0])*0.5;
        let y=v[0]+(v[1]-v[0])*0.5;
        let scale=u.into_iter().chain(v).fold(1.0_f64,|a,b|a.max(b.abs()));
        let guard=scale*1e-10;
        let mut inside=false;
        for l in &self.loops{
            for i in 0..l.len(){
                let a=l[i];let b=l[(i+1)%l.len()];
                if a[0].min(b[0])<=u[1]+guard&&a[0].max(b[0])>=u[0]-guard&&
                    a[1].min(b[1])<=v[1]+guard&&a[1].max(b[1])>=v[0]-guard{return true}
                // A ray passing close to a vertex has ambiguous parity.
                if (a[1]-y).abs()<=guard||(b[1]-y).abs()<=guard{return true}
                if (a[1]>y)!=(b[1]>y){
                    let dy=b[1]-a[1];
                    if dy.abs()<=guard{return true}
                    let hit=a[0]+(b[0]-a[0])*((y-a[1])/dy);
                    if !hit.is_finite()||(hit-x).abs()<=guard{return true}
                    if hit>x{inside=!inside}
                }
            }
        }
        inside
    }
}
