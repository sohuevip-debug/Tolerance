//! Conditional joint projection of up to four reviewed manufacturing
//! coordinates. No marginal recombination or assumed independence.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use crate::{floating_envelope as floating,floating_case_qualification as qual};
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Axis{
    pub variable_id:String,pub unit:String,pub partition_edges:Vec<f64>,pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub axes:Vec<Axis>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub joint_projection:Policy,
}
#[derive(Debug,Serialize)]
pub struct Cell{
    pub id:String,pub intervals:Vec<be::Interval>,pub status:&'static str,
    pub joint_witness:Option<Vec<f64>>,pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub anchor_case_id:String,pub anchor_status:&'static str,
    pub axes:Vec<Axis>,pub anchor_values:Vec<f64>,pub cells:Vec<Cell>,
    pub possible_outer_cell_ids:Vec<String>,pub proven_empty_cell_ids:Vec<String>,pub fixed_adjustable_sufficient_cell_ids:Vec<String>,pub witnessed_joint_vectors:Vec<Vec<f64>>,
    pub status:&'static str,pub requires_engineering_confirmation:bool,
}
pub(crate) const GOOD:&str="common_configuration_witness_in_linear_model";
pub(crate) const BAD:&str="no_common_configuration_in_linear_model";
pub(crate) fn within(point:&[f64],bounds:&[be::Interval])->bool{
    point.len()==bounds.len()&&point.iter().zip(bounds).all(|(&x,b)|x.is_finite()&&x>=b.0&&x<=b.1)
}
pub(crate) fn budget(c:&qual::Context<'_>,q:&qual::CaseSet,queries:usize)->Result<(),String>{
    let pairs=c.slabs.iter().map(|s|s.differences.len()).sum::<usize>();
    let members=c.groups.iter().map(|g|g.axis_indices.len()).sum::<usize>();
    let per_node=c.rows.len().max(1).saturating_mul(q.policy.contraction_passes)
        .saturating_add(6*c.probes.len()+204*c.zones.len()+16*pairs+114*members+24*c.required.len());
    if queries.saturating_mul(2).saturating_add(3).saturating_mul(q.policy.max_nodes)
        .saturating_mul(c.domain.len().max(1)).saturating_mul(per_node)>60_000_000{
        return Err("joint manufacturing-domain aggregate work budget exceeded".into())
    }
    Ok(())
}
pub(crate) fn project(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Policy)->Result<Report,String>{
    if q.cases.len()!=1||!(2..=4).contains(&r.axes.len())||r.reviewer.trim().is_empty()||r.source.trim().is_empty(){
        return Err("joint projection requires one anchor and 2..4 reviewed axes".into())
    }
    let base=baseline.cases.first().ok_or("missing joint projection anchor")?;
    if base.status=="outside_reviewed_model_domain"{return Err("joint projection anchor outside reviewed domain".into())}
    let anchor=&q.cases[0];let mut seen=BTreeSet::new();let mut columns=Vec::new();let mut count=1usize;
    for axis in &r.axes{
        let i=c.scenario.variables.iter().position(|v|v.id==axis.variable_id).ok_or("unknown joint projection variable")?;
        let v=&c.scenario.variables[i];let e=&axis.partition_edges;
        if !seen.insert(i)||axis.unit!=v.unit||axis.evidence.trim().is_empty()||!(2..=25).contains(&e.len())||
            e.first()!=Some(&v.lower)||e.last()!=Some(&v.upper)||e.iter().any(|x|!x.is_finite())||e.windows(2).any(|w|w[0]>=w[1]){
            return Err("joint projection axes must be distinct and cover reviewed domains with strict documented edges".into())
        }
        columns.push(i);count=count.saturating_mul(e.len()-1);
        if count>24{return Err("Cartesian joint projection limited to 24 cells".into())}
    }
    budget(c,q,count)?;
    let mut boxes=vec![Vec::new()];
    for a in &r.axes{
        let mut next=Vec::new();
        for prefix in boxes{for w in a.partition_edges.windows(2){
            let mut b=prefix.clone();b.push(be::Interval(w[0],w[1]));next.push(b);
        }}boxes=next;
    }
    let cases=(0..boxes.len()).map(|i|qual::Case{id:format!("joint_projection/{i}"),values:anchor.values.clone()}).collect();
    let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
        cases,targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
    let evaluated=qual::evaluate_boxes(c,&request,&columns,&boxes)?;
    let offset=c.system.free_occurrences.len()*6;
    let mut cells=Vec::new();let mut possible=Vec::new();let mut empty=Vec::new();let mut witnesses=Vec::new();let mut sufficient=Vec::new();
    for (bounds,result) in boxes.into_iter().zip(evaluated.cases){
        let status=result.status;
        let point=result.witness.as_ref().map(|w|columns.iter().map(|&i|w.normalized_vector[offset+i]).collect::<Vec<_>>());
        if let Some(p)=&point{
            if status!=GOOD||!within(p,&bounds){return Err("inconsistent joint projection witness".into())}
            witnesses.push(p.clone());
        }
        if result.fixed_adjustable_box_certificate.as_ref().is_some_and(|c|c.fully_enclosed){
            if status!=GOOD||point.is_none(){return Err("uncontracted box proof lacks witness".into())}
            sufficient.push(result.id.clone());
        }
        if status==BAD{empty.push(result.id.clone());}else{possible.push(result.id.clone());}
        cells.push(Cell{id:result.id.clone(),intervals:bounds,status,joint_witness:point,result});
    }
    if let Some(w)=&base.witness{
        let p:Vec<_>=columns.iter().map(|&i|w.normalized_vector[offset+i]).collect();
        if base.status!=GOOD||p.iter().any(|x|!x.is_finite()){return Err("invalid joint projection anchor witness".into())}
        witnesses.push(p);
    }
    if cells.iter().filter(|c|c.status==BAD).any(|c|witnesses.iter().any(|p|within(p,&c.intervals))){
        return Err("contradictory joint witness and excluded closed cell".into())
    }
    let status=if possible.is_empty(){"no_joint_vector_in_reviewed_domain_can_satisfy_model"}
        else if !witnesses.is_empty(){"joint_possible_outer_cells_with_witnesses"}else{"joint_possible_outer_cells_unresolved"};
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Cartesian closed cells of 2..4 reviewed manufacturing variables; all unlisted offsets fixed at anchor. Excluded cells contain no common first-order model configuration. Non-excluded cells are a necessary outer set, not guaranteed feasible regions. Witnesses are joint vectors, never independently combined marginal coordinates. Fixed-adjustable sufficient cells have a single numerical adjustable configuration whose original uncontracted manufacturing box satisfies all selected model limits, with sufficient profile limits where requested. Lack of this proof is inconclusive. No independence assumption, manufacturing distribution, physical assembly or release.",
        anchor_case_id:anchor.id.clone(),anchor_status:base.status,anchor_values:anchor.values.clone(),
        axes:r.axes.iter().map(|a|Axis{variable_id:a.variable_id.clone(),unit:a.unit.clone(),partition_edges:a.partition_edges.clone(),evidence:a.evidence.clone()}).collect(),
        cells,possible_outer_cell_ids:possible,proven_empty_cell_ids:empty,fixed_adjustable_sufficient_cell_ids:sufficient,witnessed_joint_vectors:witnesses,status,requires_engineering_confirmation:true})
}
