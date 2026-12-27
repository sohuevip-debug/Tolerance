//! Structural grouping plus full high-dimensional box screening. Local
//! block slices fix all other offsets at the same anchor. Never combine
//! independently solved block witnesses into a synthetic joint solution.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use crate::{floating_envelope as floating,floating_case_qualification as qual,floating_joint_projection as joint,floating_joint_allocation as allocation};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub axes:Vec<allocation::Axis>,pub candidate_box:Vec<be::Interval>,
    pub max_block_size:usize,pub acknowledge_conditional_slices:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub highdimensional:Policy}
#[derive(Debug,Serialize)]
pub struct Component{
    pub id:usize,pub axis_indices:Vec<usize>,pub structural_edge_count:usize,
}
#[derive(Debug,Serialize)]
pub struct Block{
    pub id:usize,pub component_id:usize,pub axis_indices:Vec<usize>,pub crossing_neighbor_axis_indices:Vec<usize>,
    pub intervals:Vec<be::Interval>,pub status:&'static str,pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub axes:Vec<allocation::Axis>,pub candidate_box:Vec<be::Interval>,
    pub anchor_case_id:String,pub anchor_values:Vec<f64>,pub components:Vec<Component>,pub blocks:Vec<Block>,
    pub crossing_structural_edges:usize,pub full_result:qual::CaseResult,pub full_fixed_adjustable_proof:bool,
    pub universal_counterexample_block_ids:Vec<usize>,pub status:&'static str,pub requires_engineering_confirmation:bool,
}
fn query(c:&qual::Context<'_>,q:&qual::CaseSet,columns:&[usize],bounds:&[be::Interval],id:String)->Result<qual::CaseResult,String>{
    let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
        cases:vec![qual::Case{id,values:q.cases[0].values.clone()}],targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
    let mut evaluated=qual::evaluate_boxes(c,&request,columns,&[bounds.to_vec()])?;
    evaluated.cases.pop().ok_or("missing high-dimensional box query".into())
}
fn intersects(a:&BTreeSet<usize>,b:&BTreeSet<usize>)->bool{a.iter().any(|i|b.contains(i))}
pub(crate) fn screen(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Policy)->Result<Report,String>{
    if q.cases.len()!=1||!(5..=16).contains(&r.axes.len())||r.axes.len()!=r.candidate_box.len()||
        !(2..=4).contains(&r.max_block_size)||!r.acknowledge_conditional_slices||r.reviewer.trim().is_empty()||r.source.trim().is_empty(){
        return Err("high-dimensional screen requires 5..16 reviewed axes, matching box, 2..4 block size and acknowledgement".into())
    }
    let anchor=&q.cases[0];let base=baseline.cases.first().ok_or("missing high-dimensional anchor")?;
    if base.status=="outside_reviewed_model_domain"{return Err("high-dimensional anchor outside reviewed model".into())}
    let mut seen=BTreeSet::new();let mut columns=Vec::new();
    for (a,b) in r.axes.iter().zip(&r.candidate_box){
        let j=c.scenario.variables.iter().position(|v|v.id==a.variable_id).ok_or("unknown high-dimensional axis")?;
        let v=&c.scenario.variables[j];
        if !seen.insert(j)||a.unit!=v.unit||!b.0.is_finite()||!b.1.is_finite()||b.0>=b.1||b.0<v.lower||b.1>v.upper||
            anchor.values[j]<b.0||anchor.values[j]>b.1{
            return Err("distinct native-unit candidate intervals must be nondegenerate, inside model and contain anchor".into())
        }
        columns.push(j);
    }
    let inf=&baseline.influence;
    let mut factors=Vec::new();let mut adjustables=Vec::new();let mut targets=Vec::new();
    for &i in &columns{
        let v=inf.variables.get(i).ok_or("missing structural variable")?;
        if v.variable_id!=c.scenario.variables[i].id{return Err("structural variable order mismatch".into())}
        let f:BTreeSet<usize>=v.direct_links.iter().map(|l|l.factor_index).chain(v.potential_indirect_selected_factors.iter().copied()).collect();
        let t:BTreeSet<usize>=baseline.selected_targets.iter().enumerate().filter_map(|(j,t)|t.influence_factor_indices.iter().any(|i|f.contains(i)).then_some(j)).collect();
        factors.push(f);targets.push(t);adjustables.push(v.reachable_adjustable_columns.iter().copied().collect::<BTreeSet<_>>());
    }
    let n=columns.len();let mut graph=vec![vec![false;n];n];
    for i in 0..n{for j in i+1..n{
        let edge=intersects(&factors[i],&factors[j])||intersects(&targets[i],&targets[j])||intersects(&adjustables[i],&adjustables[j]);
        graph[i][j]=edge;graph[j][i]=edge;
    }}
    let mut components=Vec::new();let mut assigned=vec![false;n];
    for i in 0..n{
        if assigned[i]{continue}
        let mut members=vec![i];assigned[i]=true;let mut p=0;
        while p<members.len(){let j=members[p];for k in 0..n{if graph[j][k]&&!assigned[k]{assigned[k]=true;members.push(k);}}p+=1;}
        members.sort_unstable();
        let edges=members.iter().map(|&a|members.iter().filter(|&&b|a<b&&graph[a][b]).count()).sum();
        components.push(Component{id:components.len(),axis_indices:members,structural_edge_count:edges});
    }
    // Greedy graph-local blocks, bounded to 4 axes. Cross-block edges are
    // retained as a warning, not treated as eliminated dependence.
    let mut planned=Vec::<(usize,Vec<usize>)>::new();
    for comp in &components{
        let mut remaining:BTreeSet<_>=comp.axis_indices.iter().copied().collect();
        while !remaining.is_empty(){
            let seed=*remaining.iter().max_by_key(|&&i|(graph[i].iter().filter(|&&e|e).count(),std::cmp::Reverse(i))).ok_or("missing grouping seed")?;
            remaining.remove(&seed);let mut block=vec![seed];
            while block.len()<r.max_block_size&&!remaining.is_empty(){
                let i=*remaining.iter().max_by_key(|&&i|(block.iter().filter(|&&j|graph[i][j]).count(),std::cmp::Reverse(i))).ok_or("missing grouping member")?;
                remaining.remove(&i);block.push(i);
            }
            block.sort_unstable();planned.push((comp.id,block));
        }
    }
    joint::budget(c,q,planned.len()+1)?;
    let full=query(c,q,&columns,&r.candidate_box,"highdimensional/full".into())?;
    let full_proof=full.fixed_adjustable_box_certificate.as_ref().is_some_and(|v|v.fully_enclosed);
    let mut blocks=Vec::new();let mut counterexamples=Vec::new();let mut owner=vec![usize::MAX;n];
    for (i,(_,members)) in planned.iter().enumerate(){for &j in members{owner[j]=i;}}
    let crossing=(0..n).map(|i|(i+1..n).filter(|&j|graph[i][j]&&owner[i]!=owner[j]).count()).sum();
    for (id,(component,members)) in planned.into_iter().enumerate(){
        let sub_columns:Vec<_>=members.iter().map(|&j|columns[j]).collect();
        let intervals:Vec<_>=members.iter().map(|&j|r.candidate_box[j]).collect();
        let crossing_neighbors:BTreeSet<_>=(0..n).filter(|&j|owner[j]!=id&&members.iter().any(|&i|graph[i][j])).collect();
        let result=query(c,q,&sub_columns,&intervals,format!("highdimensional/block/{id}"))?;
        if result.status==joint::BAD{counterexamples.push(id);}
        if (full.status==joint::BAD&&result.status==joint::GOOD)||(full_proof&&result.status==joint::BAD){
            return Err("contradictory full-box and anchor-contained block result".into())
        }
        blocks.push(Block{id,component_id:component,axis_indices:members,crossing_neighbor_axis_indices:crossing_neighbors.into_iter().collect(),
            intervals,status:result.status,result});
    }
    if full.status==joint::BAD&&base.status==joint::GOOD{return Err("full candidate excludes reviewed anchor witness".into())}
    let status=if full.status==joint::BAD{"full_candidate_proven_empty"}
        else if full_proof{"full_candidate_sufficient_fixed_adjustable"}
        else if !counterexamples.is_empty(){"full_candidate_has_universally_infeasible_conditional_slice"}
        else{"full_candidate_coverage_unresolved"};
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Full 5..16-variable box query uses the existing compiled first-order model, and structural factor/target/adjustable connectivity suggests bounded local slices. All omitted variables are fixed at the same anchor inside the full box. Block evidence cannot be combined into a common joint witness or justify dropping variables. Only full fixed-adjustable certificate proves whole-box numerical feasibility. A proven-empty contained slice disproves universal feasibility. Structural components are not probabilistic independence, and crossing edges remain explicit. No physical pose guarantee, automatic dimensional reduction, or release.",
        axes:r.axes.clone(),candidate_box:r.candidate_box.clone(),anchor_case_id:anchor.id.clone(),anchor_values:anchor.values.clone(),
        components,blocks,crossing_structural_edges:crossing,full_result:full,full_fixed_adjustable_proof:full_proof,
        universal_counterexample_block_ids:counterexamples,status,requires_engineering_confirmation:true})
}
