//! Finite planar contact evidence for an explicitly supplied, exact, convex
//! one-loop straight-edge trim. No mesh, bounding-box or support-plane-only
//! contact promotion. Trim witness provenance remains the producer's claim.
use crate::relations::{dot,sub,norm};
use serde::{Deserialize,Serialize};
use std::collections::BTreeMap;
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};

#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrimInput {
    pub document_key:String,
    pub planar_patches:Vec<PlanarPatch>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlanarPatch {
    pub face:FaceKey,
    /// World mm; one ordered closed polygon (do not repeat first vertex).
    /// True only for an exact outer loop of straight edges, no holes.
    pub exact_single_convex_loop:bool,
    pub vertices_mm:Vec<[f64;3]>,
    /// Solid exterior normal, not merely the surface parameter normal.
    pub outward_normal:[f64;3],
}
#[derive(Clone,Debug,Serialize)]
pub struct ContactCandidate {
    pub a:FaceKey,pub b:FaceKey,
    pub projected_overlap_mm2:f64,
    pub max_absolute_separation_mm:f64,
    /// Geometric witness is not an assembly mate or functional datum.
    pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct ContactReport {
    pub candidates:Vec<ContactCandidate>,
    /// Cross-occurrence pairs evaluated; same-body pairs are ineligible.\n    pub checked_pairs:usize,
    pub truncated:bool,
    pub skipped_unsupported:usize,
}
#[derive(Clone,Copy)]
pub struct ContactPolicy {
    pub max_gap_mm:f64,
    pub min_overlap_mm2:f64,
    pub max_pairs:usize,
}
impl Default for ContactPolicy {
    fn default()->Self{Self{max_gap_mm:1e-5,min_overlap_mm2:1e-6,max_pairs:200_000}}
}
type P2=[f64;2];
fn cross(a:[f64;3],b:[f64;3])->[f64;3]{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn normal(a:[f64;3])->Option<[f64;3]>{let n=norm(a);if !n.is_finite()||n<1e-14{None}else{Some(a.map(|x|x/n))}}
pub(crate) fn basis(n:[f64;3])->Option<([f64;3],[f64;3])>{
    let a=if n[0].abs()<0.8{[1.,0.,0.]}else{[0.,1.,0.]};
    let u=normal(cross(n,a))?;Some((u,cross(n,u)))
}
fn orient(a:P2,b:P2,c:P2)->f64{(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])}
fn signed_area(p:&[P2])->f64{
    if p.len()<3{return 0.}
    (1..p.len()-1).map(|i|orient(p[0],p[i],p[i+1])).sum::<f64>()*0.5
}
pub(crate) fn project(p:&[[f64;3]],origin:[f64;3],u:[f64;3],v:[f64;3])->Vec<P2>{
    p.iter().map(|x|{let d=sub(*x,origin);[dot(d,u),dot(d,v)]}).collect()
}
/// Strict convexity, consistent winding, no duplicate or self-intersecting loop.
pub(crate) fn checked_polygon(mut p:Vec<P2>)->Result<Vec<P2>,String>{
    if p.iter().flatten().any(|x| !x.is_finite()){return Err("nonfinite trim".into())}
    let area=signed_area(&p);
    if !area.is_finite()||area.abs()<=1e-14{return Err("degenerate trim".into())}
    if area<0.{p.reverse()}
    for i in 0..p.len(){let j=(i+1)%p.len();
        for k in 0..p.len(){if k!=i&&k!=j {
            let side=orient(p[i],p[j],p[k]);
            if !side.is_finite()||side<=1e-14{return Err("trim is not strictly convex".into())}
        }}
    }
    Ok(p)
}
/// Convex polygon clipping against all half-planes. No area from point/edge touch.
pub(crate) fn intersection(mut p:Vec<P2>,q:&[P2])->Result<Vec<P2>,String>{
    for i in 0..q.len(){
        let a=q[i];let b=q[(i+1)%q.len()];
        if p.is_empty(){return Ok(p)}
        let prev=std::mem::take(&mut p);
        let mut s=*prev.last().unwrap();
        let mut ds=orient(a,b,s);
        for e in prev{
            let de=orient(a,b,e);
            if !ds.is_finite()||!de.is_finite(){return Err("clip arithmetic overflow".into())}
            if (ds>=0.)!=(de>=0.){
                let t=ds/(ds-de);
                let hit=[s[0]+t*(e[0]-s[0]),s[1]+t*(e[1]-s[1])];
                if hit.iter().any(|x|!x.is_finite()){return Err("clip arithmetic overflow".into())}
                p.push(hit);
            }
            if de>=0.{p.push(e)}
            s=e;ds=de;
        }
    }
    Ok(p)
}
pub(crate) fn overlap(p:Vec<P2>,q:&[P2])->Result<f64,String>{
    let p=intersection(p,q)?;
    let a=signed_area(&p).abs();
    if !a.is_finite(){return Err("area overflow".into())}Ok(a)
}
struct Patch<'a>{data:&'a PlanarPatch,n:[f64;3],point:[f64;3],error:f64}
/// Enumerate only cross-occurrence pairs in an already occurrence-sorted
/// catalog. Same-body exclusions cost O(n), not O(n²) pair budget/work.
pub(crate) fn cross_occurrence_pairs<'a,T:'a>(items:&'a [T],key:impl Fn(&'a T)->&'a str)
    ->Result<impl Iterator<Item=(&'a T,&'a T)>+'a,String>{
    let mut ends=vec![items.len();items.len()];
    let mut end=items.len();
    for i in (0..items.len()).rev(){
        if i+1<items.len(){
            let a=key(&items[i]);let b=key(&items[i+1]);
            if a>b{return Err("cross-occurrence catalog is not sorted".into())}
            if a!=b{end=i+1;}
        }
        ends[i]=end;
    }
    Ok(items.iter().zip(ends).flat_map(move |(a,end)|items[end..].iter().map(move |b|(a,b))))
}
pub fn discover(scene:&ValidatedScene,input:&TrimInput,policy:ContactPolicy)->Result<ContactReport,String>{
    if input.document_key!=scene.document_key{return Err("trim document mismatch".into())}
    if !policy.max_gap_mm.is_finite()||policy.max_gap_mm<=0.||!policy.min_overlap_mm2.is_finite()||
        policy.min_overlap_mm2<=0.||policy.max_pairs==0||policy.max_pairs>1_000_000||input.planar_patches.len()>100_000{
        return Err("invalid contact policy".into())
    }
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut patches=BTreeMap::new();
    let mut seen=std::collections::BTreeSet::new();
    let mut report=ContactReport{candidates:vec![],checked_pairs:0,truncated:false,skipped_unsupported:0};
    for p in &input.planar_patches{
        if !seen.insert(&p.face){return Err("duplicate trim witness".into())}
        let f=faces.get(&p.face).ok_or("unknown trim face")?;
        if !p.exact_single_convex_loop{report.skipped_unsupported+=1;continue}
        let AnalyticSurface::Plane(plane)=&f.surface else{return Err("trim is not a plane".into())};
        let n=normal(p.outward_normal).ok_or("invalid exterior normal")?;
        if norm(cross(n,plane.normal))>1e-10||p.vertices_mm.len()<3||p.vertices_mm.len()>64{
            return Err("invalid trim orientation or vertex count".into())
        }
        let error=f.geometric_error_mm;
        if !error.is_finite()||error<0.{return Err("invalid geometric error".into())}
        // A witness must be on its supporting plane to within its declared
        // reconstruction error (at least a tiny numerical floor).
        for v in &p.vertices_mm{
            let d=dot(plane.normal,sub(*v,plane.point_mm));
            if !d.is_finite()||d.abs()>error.max(1e-9){return Err("trim vertex off support plane".into())}
        }
        let (u,v)=basis(n).ok_or("invalid basis")?;
        checked_polygon(project(&p.vertices_mm,p.vertices_mm[0],u,v))?;
        patches.insert(&p.face,Patch{data:p,n,point:plane.point_mm,error});
    }
    let patches:Vec<_>=patches.into_values().collect();
    for (a,b) in cross_occurrence_pairs(&patches,|p|p.data.face.occurrence_key.as_str())?{
        if report.checked_pairs>=policy.max_pairs{report.truncated=true;return Ok(report)}
        report.checked_pairs+=1;
        if dot(a.n,b.n)>=0.||norm(cross(a.n,b.n))>1e-10{continue}
        // Bound separation over both complete convex domains, not only anchors.
        let mut gap=0.0_f64;
        for d in a.data.vertices_mm.iter().map(|p|dot(b.n,sub(*p,b.point)).abs())
            .chain(b.data.vertices_mm.iter().map(|p|dot(a.n,sub(*p,a.point)).abs())){
            if !d.is_finite(){return Err("contact separation overflow".into())}
            gap=gap.max(d);
        }
        if gap+a.error+b.error>policy.max_gap_mm{continue}
        // Broad rejection by projected bounds before clipping.
        let (u,v)=basis(a.n).ok_or("invalid contact basis")?;
        let origin=a.data.vertices_mm[0];
        let pa=checked_polygon(project(&a.data.vertices_mm,origin,u,v))?;
        let pb=checked_polygon(project(&b.data.vertices_mm,origin,u,v))?;
        let bounds=|p:&[P2],axis:usize|p.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(lo,hi),v|(lo.min(v[axis]),hi.max(v[axis])));
        if (0..2).any(|axis|{let (al,ah)=bounds(&pa,axis);let (bl,bh)=bounds(&pb,axis);ah<=bl||bh<=al}){continue}
        let area=overlap(pa,&pb)?;
        if area<policy.min_overlap_mm2{continue}
        report.candidates.push(ContactCandidate{a:a.data.face.clone(),b:b.data.face.clone(),projected_overlap_mm2:area,
            max_absolute_separation_mm:gap,requires_engineering_confirmation:true});
    }
    Ok(report)
}

#[cfg(test)]
mod tests{
    use super::*;
    use tolerance_drafton_bridge::{WorldPlane,ExactCapability,GeometryWitness,exchange::ExactFace};
    fn fixture()->(ValidatedScene,TrimInput){
        let mk=|s:&str,z:f64,n:f64|{
            let key=FaceKey{occurrence_key:s.into(),geometry_id:1,topology_id:1};
            let f=ExactFace{key:key.clone(),geometric_error_mm:1e-7,surface:AnalyticSurface::Plane(WorldPlane{
                witness:GeometryWitness{occurrence_key:s.into(),geometry_id:1,source_topology_id:1,occt_tshape_id:Some(1)},
                point_mm:[0.,0.,z],normal:[0.,0.,n],capability:ExactCapability{exact_brep:true,unambiguous_topology_id:true,scale_to_mm:Some(1.)}})};
            let p=PlanarPatch{face:key,exact_single_convex_loop:true,vertices_mm:vec![[0.,0.,z],[2.,0.,z],[2.,2.,z],[0.,2.,z]],outward_normal:[0.,0.,n]};
            (f,p)
        };
        let(a,pa)=mk("a",0.,1.);let(b,pb)=mk("b",0.,-1.);
        (ValidatedScene{document_key:"test".into(),faces:vec![a,b],diagnostics:vec![]},
         TrimInput{document_key:"test".into(),planar_patches:vec![pa,pb]})
    }
    #[test]fn positive_area_and_reversed_winding(){
        let(s,mut t)=fixture();t.planar_patches[1].vertices_mm.reverse();
        for p in &mut t.planar_patches[1].vertices_mm{p[0]+=1.}
        let r=discover(&s,&t,ContactPolicy::default()).unwrap();
        assert_eq!(r.candidates.len(),1);assert!((r.candidates[0].projected_overlap_mm2-2.).abs()<1e-10);
    }
    #[test]fn disjoint_and_edge_touch_are_not_contacts(){
        let(s,mut t)=fixture();for p in &mut t.planar_patches[1].vertices_mm{p[0]+=2.}
        assert!(discover(&s,&t,ContactPolicy::default()).unwrap().candidates.is_empty());
        for p in &mut t.planar_patches[1].vertices_mm{p[0]+=1.}
        assert!(discover(&s,&t,ContactPolicy::default()).unwrap().candidates.is_empty());
    }
    #[test]fn same_material_side_and_unsupported_abstain(){
        let(s,mut t)=fixture();t.planar_patches[1].outward_normal=[0.,0.,1.];
        assert!(discover(&s,&t,ContactPolicy::default()).unwrap().candidates.is_empty());
        t.planar_patches[1].exact_single_convex_loop=false;
        assert_eq!(discover(&s,&t,ContactPolicy::default()).unwrap().skipped_unsupported,1);
    }
    #[test]fn invalid_trim_rejected(){
        let(s,mut t)=fixture();t.planar_patches[1].vertices_mm.swap(1,2);
        assert!(discover(&s,&t,ContactPolicy::default()).is_err());
    }
    #[test]fn geometric_gap_or_stale_revision_rejected(){
        let(mut s,mut t)=fixture();
        if let AnalyticSurface::Plane(p)=&mut s.faces[1].surface{p.point_mm[2]=0.1}
        for p in &mut t.planar_patches[1].vertices_mm{p[2]=0.1}
        assert!(discover(&s,&t,ContactPolicy::default()).unwrap().candidates.is_empty());
        t.document_key="stale".into();assert!(discover(&s,&t,ContactPolicy::default()).is_err());
    }
}
