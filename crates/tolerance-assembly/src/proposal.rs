//! Nominal-only axial path recommendation. No tolerance values are invented.
use crate::{contact::{self,TrimInput,ContactPolicy},relations::{dot,sub,norm,aligned}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet,BinaryHeap,VecDeque};
use std::cmp::Ordering;
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};

#[derive(Clone,Debug,Deserialize,Serialize)]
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
    /// Number of eligible same-occurrence pairs represented implicitly.\n    pub checked_dimension_pairs:usize,
    pub status:&'static str,
}
/// Shortest edge-count path in a bounded graph. The shortest path is not
/// necessarily the design chain; user/AI review must confirm each contributor.
pub fn propose(scene:&ValidatedScene,trim:&TrimInput,target:&Target)->Result<Proposal,String>{
    solve(scene,trim,target,None,None)
}
/// Rank scores only weight finite contact hypotheses; abstained or absent edges are excluded.
pub fn ranked(scene:&ValidatedScene,trim:&TrimInput,target:&Target,rank:&crate::semantic::RankReport)->Result<Proposal,String>{
    if rank.document_key!=scene.document_key{return Err("rank revision mismatch".into())}
    let contacts=contact::discover(scene,trim,ContactPolicy::default())?;
    ranked_with_contacts(scene,target,rank,&contacts)
}
/// Borrow a contact graph freshly validated by this crate's current workflow.
/// It must originate from the same scene and trim input; never accepts JSON.
pub(crate) fn ranked_with_contacts(scene:&ValidatedScene,target:&Target,rank:&crate::semantic::RankReport,contacts:&contact::ContactReport)->Result<Proposal,String>{
    if rank.document_key!=scene.document_key{return Err("rank revision mismatch".into())}
    solve_with_contacts(scene,target,Some(rank),None,contacts)
}
/// Explicitly selected path must be simple, connected and supported by the current graph.
pub fn selected(scene:&ValidatedScene,trim:&TrimInput,target:&Target,nodes:&[FaceKey])->Result<Proposal,String>{
    solve(scene,trim,target,None,Some(nodes))
}
#[derive(Clone,Copy)]
struct QueueEntry{cost:f64,node:usize}
impl PartialEq for QueueEntry{fn eq(&self,o:&Self)->bool{self.cost.total_cmp(&o.cost)==Ordering::Equal&&self.node==o.node}}
impl Eq for QueueEntry{}
impl Ord for QueueEntry{fn cmp(&self,o:&Self)->Ordering{o.cost.total_cmp(&self.cost).then_with(||o.node.cmp(&self.node))}}
impl PartialOrd for QueueEntry{fn partial_cmp(&self,o:&Self)->Option<Ordering>{Some(self.cmp(o))}}
fn solve(scene:&ValidatedScene,trim:&TrimInput,target:&Target,rank:Option<&crate::semantic::RankReport>,selected:Option<&[FaceKey]>)->Result<Proposal,String>{
    let contacts=contact::discover(scene,trim,ContactPolicy::default())?;
    solve_with_contacts(scene,target,rank,selected,&contacts)
}
fn solve_with_contacts(scene:&ValidatedScene,target:&Target,rank:Option<&crate::semantic::RankReport>,selected:Option<&[FaceKey]>,report:&contact::ContactReport)->Result<Proposal,String>{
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
    if report.truncated{return Err("contact search truncated; cannot rank complete graph".into())}
    // Same-occurrence axial dimensions form a complete graph with unit cost.
    // Represent each clique implicitly: the first BFS/Dijkstra settlement in
    // that occurrence can relax every member, and later settlements cannot
    // improve any such unit-cost edge. Explicitly reviewed direct dimensions
    // still refer to the original two faces, never synthetic hub geometry.
    let mut adj=vec![Vec::<(usize,&'static str)>::new();planes.len()];
    let mut groups:BTreeMap<&str,Vec<usize>>=BTreeMap::new();
    for (i,(k,_)) in planes.iter().enumerate(){groups.entry(&k.occurrence_key).or_default().push(i);}
    let mut checks=0usize;
    for group in groups.values(){
        let n=group.len();
        let count=(if n%2==0{(n/2).checked_mul(n.saturating_sub(1))}else{n.checked_mul(n/2)})
            .ok_or("axial dimension pair count overflow")?;
        checks=checks.checked_add(count).ok_or("axial dimension pair count overflow")?;
    }
    for c in &report.candidates{
        if let (Some(&a),Some(&b))=(index.get(&c.a),index.get(&c.b)){
            adj[a].push((b,"finite_planar_contact_candidate"));adj[b].push((a,"finite_planar_contact_candidate"));
        }
    }
    for ns in &mut adj{ns.sort_unstable();}
    let mut expanded_groups=BTreeSet::new();
    let mut predecessor=vec![None;planes.len()];
    predecessor[start]=Some((start,"start"));
    if let Some(nodes)=selected{
        if nodes.len()<2||nodes.len()>planes.len()||nodes.first()!=Some(&target.start)||nodes.last()!=Some(&target.end){
            return Err("selected path endpoint or length mismatch".into())
        }
        let mut visited=BTreeSet::new();
        let mut prev=start;visited.insert(start);
        for key in &nodes[1..]{
            let b=*index.get(key).ok_or("selected path contains non-axial face")?;
            if !visited.insert(b){return Err("selected path repeats a face".into())}
            let kind=if planes[prev].0.occurrence_key==planes[b].0.occurrence_key{
                "same_occurrence_dimension"
            }else{
                adj[prev].iter().find(|(n,_)|*n==b).map(|(_,kind)|*kind).ok_or("selected path edge has no geometry evidence")?
            };
            predecessor[b]=Some((prev,kind));prev=b;
        }
    }else if let Some(rank)=rank{
        let mut weights=BTreeMap::new();
        for r in &rank.candidates{
            if r.candidate.relation_kind!="finite_planar_contact"||r.abstained{continue}
            let a=&r.candidate.a;let b=&r.candidate.b;
            if !r.raw_score.is_finite(){return Err("invalid rank score".into())}
            // Positive bounded cost, monotonic with raw relevance, not probability.
            let cost=2.0-r.raw_score.tanh();
            if weights.insert((a.min(b),a.max(b)),cost).is_some(){return Err("duplicate ranked link".into())}
        }
        let mut distance=vec![f64::INFINITY;planes.len()];distance[start]=0.;
        let mut queue=BinaryHeap::from([QueueEntry{cost:0.,node:start}]);
        while let Some(QueueEntry{cost,node:a})=queue.pop(){
            if cost>distance[a]{continue}
            if a==end{break}
            let occurrence=planes[a].0.occurrence_key.as_str();
            if expanded_groups.insert(occurrence){
                for &b in &groups[occurrence]{
                    let next=cost+1.;
                    if next<distance[b]{distance[b]=next;predecessor[b]=Some((a,"same_occurrence_dimension"));queue.push(QueueEntry{cost:next,node:b});}
                }
            }
            for &(b,k) in &adj[a]{
                let w=if k=="finite_planar_contact_candidate"{
                    let (x,y)=(planes[a].0,planes[b].0);
                    let Some(w)=weights.get(&(x.min(y),x.max(y)))else{continue};*w
                }else{1.};
                let next=cost+w;
                if next<distance[b]{distance[b]=next;predecessor[b]=Some((a,k));queue.push(QueueEntry{cost:next,node:b});}
            }
        }
    }else{
        let mut q=VecDeque::from([start]);
        while let Some(a)=q.pop_front(){
            if a==end{break}
            let occurrence=planes[a].0.occurrence_key.as_str();
            if expanded_groups.insert(occurrence){
                // Preserve the former sorted adjacency tie order on first
                // expansion without materializing all clique edges.
                let mut neighbors=adj[a].clone();
                neighbors.extend(groups[occurrence].iter().copied().filter(|&b|b!=a).map(|b|(b,"same_occurrence_dimension")));
                neighbors.sort_unstable();
                for (b,k) in neighbors{if predecessor[b].is_none(){predecessor[b]=Some((a,k));q.push_back(b);}}
            }else{
                for &(b,k) in &adj[a]{if predecessor[b].is_none(){predecessor[b]=Some((a,k));q.push_back(b);}}
            }
        }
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
    Ok(Proposal{document_key:scene.document_key.clone(),edges,nominal_mm,checked_dimension_pairs:checks,status:if rank.is_some(){"ranked_nominal_path_requires_confirmation"}else if selected.is_some(){"selected_nominal_path_revalidated"}else{"nominal_only_requires_confirmation_and_tolerances"}})
}
