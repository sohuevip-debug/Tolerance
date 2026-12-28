//! Reviewed linear UV wire domain. Exclusion is conservative: any cell
//! touching an edge AABB, or with ambiguous parity, stays in the cover.
use serde::{Serialize,Deserialize};
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinearTrim {
    pub loops:Vec<Vec<[f64;2]>>,
    pub evidence:String,
    /// Optional per-loop, per-chord enclosing boxes for the original curved boundary.
    #[serde(default)]
    pub boundary_boxes:Vec<Vec<[[f64;2];2]>>,
}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum CellClass { Outside, Inside, Boundary }
impl LinearTrim{
    pub fn validate(&self,u:[f64;2],v:[f64;2])->bool{
        let mut count=0usize;
        if self.loops.is_empty()||self.loops.len()>128||self.evidence.trim().is_empty(){return false}
        if !self.boundary_boxes.is_empty()&&self.boundary_boxes.len()!=self.loops.len(){return false}
        for (li,l) in self.loops.iter().enumerate(){
            count=count.saturating_add(l.len());
            if l.len()<3||count>4096||l.iter().any(|p|!p[0].is_finite()||!p[1].is_finite()||
                p[0]<u[0]||p[0]>u[1]||p[1]<v[0]||p[1]>v[1]){return false}
            if (0..l.len()).any(|i|l[i]==l[(i+1)%l.len()]){return false}
            if let Some(boxes)=self.boundary_boxes.get(li){
                if boxes.len()!=l.len(){return false}
                for (i,b) in boxes.iter().enumerate(){
                    let a=l[i];let z=l[(i+1)%l.len()];
                    for j in 0..2{if !b[j][0].is_finite()||!b[j][1].is_finite()||b[j][0]>a[j].min(z[j])||b[j][1]<a[j].max(z[j]){return false}}
                }
            }
        }
        true
    }
    /// True = cannot exclude. Even-odd domain assertion is supplied by the
    /// reviewer; this is not a B-Rep topology validity checker.
    pub fn keep_cell(&self,u:[f64;2],v:[f64;2])->bool{self.classify_cell(u,v)!=CellClass::Outside}
    pub fn classify_cell(&self,u:[f64;2],v:[f64;2])->CellClass{
        let x=u[0]+(u[1]-u[0])*0.5;
        let y=v[0]+(v[1]-v[0])*0.5;
        let scale=u.into_iter().chain(v).fold(1.0_f64,|a,b|a.max(b.abs()));
        let guard=scale*1e-10;
        let mut inside=false;
        for (li,l) in self.loops.iter().enumerate(){
            for i in 0..l.len(){
                let a=l[i];let b=l[(i+1)%l.len()];
                if let Some(boxes)=self.boundary_boxes.get(li){
                    let bounds=boxes[i];
                    if bounds[0][0]<=u[1]+guard&&bounds[0][1]>=u[0]-guard&&bounds[1][0]<=v[1]+guard&&bounds[1][1]>=v[0]-guard{return CellClass::Boundary}
                }
                if a[0].min(b[0])<=u[1]+guard&&a[0].max(b[0])>=u[0]-guard&&
                    a[1].min(b[1])<=v[1]+guard&&a[1].max(b[1])>=v[0]-guard{return CellClass::Boundary}
                // A ray passing close to a vertex has ambiguous parity.
                if (a[1]-y).abs()<=guard||(b[1]-y).abs()<=guard{return CellClass::Boundary}
                if (a[1]>y)!=(b[1]>y){
                    let dy=b[1]-a[1];
                    if dy.abs()<=guard{return CellClass::Boundary}
                    let hit=a[0]+(b[0]-a[0])*((y-a[1])/dy);
                    if !hit.is_finite()||(hit-x).abs()<=guard{return CellClass::Boundary}
                    if hit>x{inside=!inside}
                }
            }
        }
        if inside{CellClass::Inside}else{CellClass::Outside}
    }
}
