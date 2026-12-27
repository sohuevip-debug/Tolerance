//! Adaptive, positive-weight clamped P-curve enclosure. Polyline chords
//! are used only for parity away from boxes containing the entire true curve.
//! No sampled curve is accepted as an exact boundary.
use crate::{parametric_candidate::{Candidate,CurvedTrimReview,PCurve},parametric::Surface,trim_domain::LinearTrim};
use std::collections::HashSet;
type P=[f64;2];
type B=[[f64;2];2];
#[derive(Clone,Copy)]
struct Segment{a:P,b:P,bounds:B}
struct Curve<'a>{pc:&'a PCurve,k:Vec<f64>,w:Vec<f64>,hull:B,speed:P}
impl<'a> Curve<'a>{
    fn new(pc:&'a PCurve)->Result<Self,String>{
        let hull=pc.hull()?;
        let d=pc.degree as usize;
        if pc.periodic||pc.range!=pc.basis_range||d>8||pc.poles.len()>256||
            pc.multiplicities[1..pc.multiplicities.len()-1].iter().any(|m|*m as usize>d){
            return Err("curved trim requires continuous, complete nonperiodic clamped pcurve".into())
        }
        let k:Vec<f64>=pc.knots.iter().zip(&pc.multiplicities).flat_map(|(x,m)|std::iter::repeat(*x).take(*m as usize)).collect();
        let maxw=if pc.rational{pc.weights.iter().copied().fold(0.0_f64,f64::max)}else{1.0};
        let w=if pc.rational{pc.weights.iter().map(|x|x/maxw).collect::<Vec<_>>()}else{vec![1.0;pc.poles.len()]};
        let minw=w.iter().copied().fold(f64::INFINITY,f64::min);
        let span=pc.knots.windows(2).map(|x|x[1]-x[0]).fold(f64::INFINITY,f64::min);
        // Homogeneous derivative control polygon: for each coordinate,
        // |P'| <= 2 p * wmax/wmin * control-hull width / min knot span.
        let speed=std::array::from_fn(|j|2.0*d as f64*(hull[j][1]-hull[j][0])/minw/span);
        if minw<=0.0||!speed.iter().all(|v|v.is_finite()){return Err("unbounded pcurve derivative".into())}
        Ok(Self{pc,k,w,hull,speed})
    }
    fn point(&self,t:f64)->Result<P,String>{
        if t==self.pc.range[0]{return Ok(self.pc.poles[0])}
        if t==self.pc.range[1]{return Ok(*self.pc.poles.last().ok_or("missing endpoint")?)}
        let (b,_)=crate::nurbs_patch::basis(&self.k,self.pc.degree as usize,self.pc.poles.len(),t);
        let origin=self.pc.poles[0];
        let mut h=[0.0;2];let mut w=0.0;
        for (i,coef) in b.iter().enumerate(){
            let c=coef*self.w[i];w+=c;
            for j in 0..2{h[j]+=c*(self.pc.poles[i][j]-origin[j]);}
        }
        let p=std::array::from_fn(|j|origin[j]+h[j]/w);
        if !w.is_finite()||w<=0.0||!p.iter().all(|x|x.is_finite()){return Err("invalid pcurve point".into())}
        Ok(p)
    }
    fn split(&self,t0:f64,t1:f64,a:P,b:P,depth:u8,policy:&CurvedTrimReview,out:&mut Vec<Segment>)->Result<(),String>{
        if out.len()>=4096{return Err("curved trim subdivision budget exceeded".into())}
        let mid=t0+(t1-t0)*0.5;
        let m=self.point(mid)?;
        let dt=(mid-t0).max(t1-mid);
        let radius=self.speed.map(|s|s*dt);
        let guard=1e-12*self.hull.iter().flatten().fold(1.0_f64,|a,b|a.max(b.abs()));
        let bounds=std::array::from_fn(|j|[
            (m[j]-radius[j]-guard).max(self.hull[j][0]-guard).min(a[j]).min(b[j]),
            (m[j]+radius[j]+guard).min(self.hull[j][1]+guard).max(a[j]).max(b[j])]);
        if bounds.iter().flatten().any(|x|!x.is_finite()){return Err("invalid curve boundary enclosure".into())}
        let size=(0..2).map(|j|(bounds[j][1]-bounds[j][0])*0.5).fold(0.0_f64,f64::max);
        if depth<policy.max_depth&&size>policy.target_uv_radius&&mid>t0&&mid<t1{
            self.split(t0,mid,a,m,depth+1,policy,out)?;
            self.split(mid,t1,m,b,depth+1,policy,out)?;
        }else{
            if a==b{return Err("degenerate curved chord; refine or retain rectangular cover".into())}
            out.push(Segment{a,b,bounds});
        }
        Ok(())
    }
}
pub(crate) fn build(c:&Candidate,r:&CurvedTrimReview)->Result<LinearTrim,String>{
    if r.evidence.trim().is_empty()||!r.target_uv_radius.is_finite()||r.target_uv_radius<=0.0||
        r.max_depth==0||r.max_depth>16||r.wires.len()!=c.native_wire_count||r.wires.len()>128{
        return Err("invalid curved trim policy".into())
    }
    let mut used=HashSet::new();let mut loops=Vec::new();let mut boundary_boxes=Vec::new();let mut total=0usize;
    for wire in &r.wires{
        let mut segments=Vec::new();
        if wire.is_empty()||wire.len()>4096{return Err("invalid curved trim wire".into())}
        for u in wire{
            if !used.insert((u.topology_id,u.rank))||used.len()>4096{return Err("duplicate curved edge use".into())}
            let e=c.edges.iter().find(|e|e.topology_id==u.topology_id).ok_or("unknown curved edge")?;
            let pc=e.pcurves.iter().find(|p|p.rank==u.rank).ok_or("unknown curved pcurve rank")?;
            let curve=Curve::new(pc)?;
            let [t0,t1]=pc.range;
            let mut pieces=Vec::new();
            // Split at native knot interfaces to avoid chord spanning a corner.
            for k in pc.knots.windows(2){
                curve.split(k[0],k[1],curve.point(k[0])?,curve.point(k[1])?,0,r,&mut pieces)?;
            }
            if pieces.is_empty()||t0>=t1{return Err("empty curve subdivision".into())}
            if u.reverse{pieces.reverse();for s in &mut pieces{std::mem::swap(&mut s.a,&mut s.b);}}
            total+=pieces.len();
            if total>4096{return Err("total curved trim segment budget exceeded".into())}
            segments.extend(pieces);
        }
        if segments.len()<3||(0..segments.len()).any(|i|segments[i].b!=segments[(i+1)%segments.len()].a){
            return Err("curved wire does not close exactly".into())
        }
        if let Surface::Cone{semi_angle,..}=&c.surface{
            let scale=semi_angle.cos();
            if !scale.is_finite()||scale<=0.0{return Err("invalid cone UV scale".into())}
            for s in &mut segments{s.a[1]*=scale;s.b[1]*=scale;s.bounds[1]=s.bounds[1].map(|x|x*scale);}
        }
        loops.push(segments.iter().map(|s|s.a).collect());
        boundary_boxes.push(segments.iter().map(|s|s.bounds).collect());
    }
    if used.len()!=c.edges.iter().map(|e|e.pcurves.len()).sum::<usize>(){return Err("curved trim review omitted native edge uses".into())}
    Ok(LinearTrim{loops,boundary_boxes,evidence:format!("adaptive curved pcurve enclosure; {}",r.evidence)})
}
