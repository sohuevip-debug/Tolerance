//! Structural multi-loop and multi-target analysis of a reviewed scenario.
//! Contact graph cycles are not additive scalar chains, DOF rank or sensitivity.
//! No new geometry, inferred manufacturing tolerances or solve.
use serde::Serialize;
use std::collections::{BTreeMap,BTreeSet,VecDeque};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{parametric_pose as pose,parametric_propagation::{Scenario,Model}};
#[derive(Debug,Serialize)]
pub struct Step{pub contact_id:String,pub from_occurrence:String,pub to_occurrence:String,pub reversed:bool}
#[derive(Debug,Serialize)]
pub struct Loop{pub closing_contact_id:String,pub component:usize,pub oriented_steps:Vec<Step>}
#[derive(Debug,Serialize)]
pub struct Component{
    pub index:usize,pub occurrences:Vec<String>,pub contact_ids:Vec<String>,
    pub spanning_tree_contact_ids:Vec<String>,pub cycle_rank:usize,
}
#[derive(Debug,Serialize)]
pub struct VariableLink{
    pub variable_id:String,pub directly_bound_measurement_faces:Vec<FaceKey>,
    pub contact_bound_faces:Vec<FaceKey>,pub reachable_components:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct Target{
    pub measurement_id:String,pub a:FaceKey,pub b:FaceKey,pub components:Vec<usize>,
    pub shortest_contact_path:Option<Vec<Step>>,pub reachable_loop_ids:Vec<String>,
    pub links:Vec<VariableLink>,
}
#[derive(Debug,Serialize)]
pub struct FaceInventory{
    pub face:FaceKey,pub occt_tshape_id:u64,pub contact_ids:Vec<String>,
    pub measurement_ids:Vec<String>,pub bound_variable_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Coupling{
    pub a_measurement_id:String,pub b_measurement_id:String,
    pub shared_candidate_variable_ids:Vec<String>,pub common_contact_components:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub components:Vec<Component>,
    pub loops:Vec<Loop>,pub targets:Vec<Target>,pub target_couplings:Vec<Coupling>,
    pub face_inventory:Vec<FaceInventory>,pub unbound_reviewed_face_count:usize,
    pub total_contact_cycle_rank:usize,
    pub equivalent_measurement_limit_groups:Vec<crate::parametric_measurement::EquivalentLimitGroup>,
    pub exact_scalar_limit_conflict_count:usize,
}
type Adj=Vec<Vec<(usize,usize)>>;
fn path(adj:&Adj,start:usize,end:usize)->Option<Vec<(usize,usize,usize)>>{
    if start==end{return Some(vec![])}
    let mut parent=vec![None;adj.len()];
    let mut seen=vec![false;adj.len()];seen[start]=true;
    let mut q=VecDeque::from([start]);
    while let Some(a)=q.pop_front(){
        for &(b,e) in &adj[a]{
            if seen[b]{continue}seen[b]=true;parent[b]=Some((a,e));q.push_back(b);
        }
        if seen[end]{break}
    }
    if !seen[end]{return None}
    let mut out=Vec::new();let mut at=end;
    while at!=start{let (from,e)=parent[at]?;out.push((from,at,e));at=from;}
    out.reverse();Some(out)
}
fn step(s:&Scenario,a:usize,b:usize,e:usize)->Step{
    let from=&s.assembly.parts[a].occurrence_key;let to=&s.assembly.parts[b].occurrence_key;
    let mate=&s.assembly.mates[e];
    Step{contact_id:mate.id.clone(),from_occurrence:from.clone(),to_occurrence:to.clone(),
        reversed:&mate.a.face.occurrence_key!=from}
}
pub fn analyze(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    pose::validate_scenario(exchange,&s.assembly)?;
    Model::new(exchange,s,1)?;
    let n=s.assembly.parts.len();
    let index:BTreeMap<_,_>=s.assembly.parts.iter().enumerate().map(|(i,p)|(p.occurrence_key.as_str(),i)).collect();
    let mut adj:Adj=vec![vec![];n];let mut tree:Adj=vec![vec![];n];
    let mut edges=Vec::new();
    for (e,m) in s.assembly.mates.iter().enumerate(){
        let a=*index.get(m.a.face.occurrence_key.as_str()).ok_or("unknown contact occurrence A")?;
        let b=*index.get(m.b.face.occurrence_key.as_str()).ok_or("unknown contact occurrence B")?;
        edges.push((a,b));adj[a].push((b,e));adj[b].push((a,e));
    }
    for list in &mut adj{list.sort_by(|a,b|s.assembly.mates[a.1].id.cmp(&s.assembly.mates[b.1].id));}
    let mut roots:Vec<_>=(0..n).collect();roots.sort_by_key(|&i|s.assembly.parts[i].occurrence_key.as_str());
    let mut assignment=vec![usize::MAX;n];let mut components=Vec::new();let mut used=BTreeSet::new();
    for root in roots{
        if assignment[root]!=usize::MAX{continue}
        let c=components.len();assignment[root]=c;
        let mut q=VecDeque::from([root]);let mut members=vec![];let mut contact_edges=BTreeSet::new();let mut tree_edges=vec![];
        while let Some(a)=q.pop_front(){
            members.push(s.assembly.parts[a].occurrence_key.clone());
            for &(b,e) in &adj[a]{
                contact_edges.insert(e);
                if assignment[b]!=usize::MAX{continue}
                assignment[b]=c;used.insert(e);tree_edges.push(s.assembly.mates[e].id.clone());
                tree[a].push((b,e));tree[b].push((a,e));q.push_back(b);
            }
        }
        members.sort();tree_edges.sort();
        let mut contact_ids:Vec<_>=contact_edges.iter().map(|&e|s.assembly.mates[e].id.clone()).collect();contact_ids.sort();
        let cycle_rank=contact_edges.len()+1-members.len();
        components.push(Component{index:c,occurrences:members,contact_ids,spanning_tree_contact_ids:tree_edges,cycle_rank});
    }
    let mut loops=Vec::new();
    for (e,&(a,b)) in edges.iter().enumerate(){
        if used.contains(&e){continue}
        let mut steps=vec![step(s,a,b,e)];
        let reverse=path(&tree,b,a).ok_or("missing spanning tree path")?;
        steps.extend(reverse.into_iter().map(|(a,b,e)|step(s,a,b,e)));
        loops.push(Loop{closing_contact_id:s.assembly.mates[e].id.clone(),component:assignment[a],oriented_steps:steps});
    }
    loops.sort_by(|a,b|a.closing_contact_id.cmp(&b.closing_contact_id));
    let mut faces=BTreeMap::<FaceKey,FaceInventory>::new();
    for (w,id,contact) in s.assembly.mates.iter().flat_map(|m|[(&m.a,&m.id,true),(&m.b,&m.id,true)])
        .chain(s.measurements.iter().flat_map(|m|[(&m.a,&m.id,false),(&m.b,&m.id,false)])){
        let row=faces.entry(w.face.clone()).or_insert_with(||FaceInventory{face:w.face.clone(),occt_tshape_id:w.occt_tshape_id,
            contact_ids:vec![],measurement_ids:vec![],bound_variable_ids:vec![]});
        if row.occt_tshape_id!=w.occt_tshape_id{return Err("inconsistent face identity".into())}
        if contact{row.contact_ids.push(id.clone())}else{row.measurement_ids.push(id.clone())}
    }
    for bind in &s.bindings{
        let f=faces.get_mut(&bind.face).ok_or("binding outside reviewed witness inventory")?;
        if f.occt_tshape_id!=bind.occt_tshape_id{return Err("binding native identity mismatch".into())}
        f.bound_variable_ids.push(bind.variable_id.clone());
    }
    for f in faces.values_mut(){
        f.contact_ids.sort();f.contact_ids.dedup();f.measurement_ids.sort();f.measurement_ids.dedup();
        f.bound_variable_ids.sort();f.bound_variable_ids.dedup();
    }
    let mut targets=Vec::new();
    for m in &s.measurements{
        let a=index[m.a.face.occurrence_key.as_str()];let b=index[m.b.face.occurrence_key.as_str()];
        let scope=BTreeSet::from([assignment[a],assignment[b]]);
        let mut links=Vec::new();
        for v in &s.variables{
            let mut direct=BTreeSet::new();let mut contact=BTreeSet::new();let mut reachable=BTreeSet::new();
            for bind in s.bindings.iter().filter(|b|b.variable_id==v.id){
                if bind.face==m.a.face||bind.face==m.b.face{direct.insert(bind.face.clone());}
                let c=assignment[index[bind.face.occurrence_key.as_str()]];
                if scope.contains(&c)&&!faces[&bind.face].contact_ids.is_empty(){
                    contact.insert(bind.face.clone());reachable.insert(c);
                }
            }
            if !direct.is_empty()||!contact.is_empty(){
                links.push(VariableLink{variable_id:v.id.clone(),directly_bound_measurement_faces:direct.into_iter().collect(),
                    contact_bound_faces:contact.into_iter().collect(),reachable_components:reachable.into_iter().collect()});
            }
        }
        targets.push(Target{measurement_id:m.id.clone(),a:m.a.face.clone(),b:m.b.face.clone(),components:scope.iter().copied().collect(),
            shortest_contact_path:path(&adj,a,b).map(|p|p.into_iter().map(|(a,b,e)|step(s,a,b,e)).collect()),
            reachable_loop_ids:loops.iter().filter(|l|scope.contains(&l.component)).map(|l|l.closing_contact_id.clone()).collect(),links});
    }
    let mut target_couplings=Vec::new();
    for i in 0..targets.len(){for j in i+1..targets.len(){
        let a=&targets[i];let b=&targets[j];
        let shared:Vec<_>=a.links.iter().filter(|x|b.links.iter().any(|y|x.variable_id==y.variable_id)).map(|x|x.variable_id.clone()).collect();
        let common:Vec<_>=a.components.iter().copied().filter(|c|b.components.contains(c)).collect();
        if !shared.is_empty()||!common.is_empty(){target_couplings.push(Coupling{a_measurement_id:a.measurement_id.clone(),
            b_measurement_id:b.measurement_id.clone(),shared_candidate_variable_ids:shared,common_contact_components:common});}
    }}
    let total_contact_cycle_rank=components.iter().map(|c|c.cycle_rank).sum();
    let unbound_reviewed_face_count=faces.values().filter(|f|f.bound_variable_ids.is_empty()).count();
    let equivalent_measurement_limit_groups=crate::parametric_measurement::equivalent_limit_groups(&s.measurements);
    let exact_scalar_limit_conflict_count=equivalent_measurement_limit_groups.iter().filter(|g|g.conflicting).count();
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Reviewed structural contact multigraph and exact face binding inventory. Fundamental loops include parallel contacts; reachability only over-approximates possible reseating influence, not numerical sensitivity, covariance or independent scalar stackups. Unbound faces do not imply missing tolerance. Exact equivalent measurement interval contradictions concern identical scalar expressions, not unrelated contact or assembly feasibility.",components,loops,targets,target_couplings,face_inventory:faces.into_values().collect(),unbound_reviewed_face_count,total_contact_cycle_rank,equivalent_measurement_limit_groups,exact_scalar_limit_conflict_count})
}
