//! Nominal-only axial path recommendation. No tolerance values are invented.
use crate::{contact::{self,TrimInput,ContactPolicy},relations::{dot,sub,norm,aligned}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,VecDeque};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};

#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Target {
    pub start:FaceKey,pub end:FaceKey,pub direction:[f64;3],
}
#[derive(Debug,Serialize)]
pub struct ProposedEdge {
    pub from:FaceKey,pub to:FaceKey,
    pub nominal_mm:f64,
    pub kind:&'static str,
    pub requires_user_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct Proposal {
    pub document_key:String,
    pub edges:Vec<ProposedEdge>,
    pub nominal_mm:f64,
    pub checked_dimension_pairs:usize,
    pub status:&'static str,
}
/// Shortest edge-count path in a bounded graph. The shortest path is not
/// necessarily the design chain; user/AI review must confirm each contributor.
pub fn propose(scene:&ValidatedScene,trim:&TrimInput,target:&Target)->Result<Proposal,String>{
    let n=norm(target.direction);
    if !n.is_finite()||n<1e-14||target.start==target.end{return Err("invalid target".into())}
    let axis=target.direction.map(|x|x/n);
    let planes:Vec<_>=scene.faces.iter().filter_map(|f|match &f.surface{
        AnalyticSurface::Plane(p) if aligned(p.normal,axis,1e-10)=>Some((&f.key,p.point_mm)),
        _=>None}).collect();
    let index:BTreeMap<_,_>=planes.iter().enumerate().map(|(i,(k,_))|(*k,i)).collect();
    let start=*index.get(&target.start).ok_or("missing axial start plane")?;
    let end=*index.get(&target.end).ok_or("missing axial end plane")?;
    if planes.len()>100_000{return Err("axial search budget exceeded".into())}
    let report=contact::discover(scene,trim,ContactPolicy::default())?;
    if report.truncated{return Err("contact search truncated; cannot rank complete graph".into())}
    let mut adj=vec![Vec::<(usize,&'static str)>::new();planes.len()];
    let mut groups:BTreeMap<&str,Vec<usize>>=BTreeMap::new();
    for (i,(k,_)) in planes.iter().enumerate(){groups.entry(&k.occurrence_key).or_default().push(i);}
    let mut checks=0usize;
    for group in groups.values(){
        for (i,&a) in group.iter().enumerate(){for &b in &group[i+1..]{
            checks+=1;if checks>200_000{return Err("axial dimension pair budget exceeded".into())}
            adj[a].push((b,"same_occurrence_dimension"));adj[b].push((a,"same_occurrence_dimension"));
        }}
    }
    for c in report.candidates{
        if let (Some(&a),Some(&b))=(index.get(&c.a),index.get(&c.b)){
            adj[a].push((b,"finite_planar_contact_candidate"));adj[b].push((a,"finite_planar_contact_candidate"));
        }
    }
    for ns in &mut adj{ns.sort_unstable();}
    let mut predecessor=vec![None;planes.len()];
    predecessor[start]=Some((start,"start"));
    let mut q=VecDeque::from([start]);
    while let Some(a)=q.pop_front(){
        if a==end{break}
        for &(b,k) in &adj[a]{if predecessor[b].is_none(){predecessor[b]=Some((a,k));q.push_back(b);}}
    }
    let mut here=end;
    let mut edges=Vec::new();
    while here!=start{
        let (prev,k)=predecessor[here].ok_or("no candidate path; missing finite contact evidence")?;
        let nominal_mm=dot(axis,sub(planes[here].1,planes[prev].1));
        if !nominal_mm.is_finite(){return Err("nominal overflow".into())}
        edges.push(ProposedEdge{from:planes[prev].0.clone(),to:planes[here].0.clone(),nominal_mm,kind:k,requires_user_confirmation:true});
        here=prev;
    }
    edges.reverse();
    let nominal_mm=dot(axis,sub(planes[end].1,planes[start].1));
    let sum=edges.iter().map(|e|e.nominal_mm).sum::<f64>();
    if !sum.is_finite()||!nominal_mm.is_finite()||(sum-nominal_mm).abs()>1e-8*(1.+nominal_mm.abs()){
        return Err("candidate closure failed".into())
    }
    Ok(Proposal{document_key:scene.document_key.clone(),edges,nominal_mm,checked_dimension_pairs:checks,status:"nominal_only_requires_confirmation_and_tolerances"})
}
