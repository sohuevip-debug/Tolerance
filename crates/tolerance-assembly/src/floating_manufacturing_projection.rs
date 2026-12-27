//! Necessary outer projection of possible manufacturing values conditional
//! on one fixed vector of all other manufacturing offsets. No universal
//! feasibility interval is inferred from an interval witness.
use serde::{Deserialize,Serialize};
use tolerance_core::bounded_envelope as be;
use crate::{floating_envelope as floating,floating_case_qualification as qual};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub variable_id:String,pub unit:String,
    /// Explicit closed partition of the entire reviewed variable domain.
    pub partition_edges:Vec<f64>,pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub projection:Policy}
#[derive(Debug,Serialize)]
pub struct Slice{
    pub interval:be::Interval,pub status:&'static str,pub witnessed_variable_value:Option<f64>,
    pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub evidence:String,
    pub anchor_case_id:String,pub anchor_status:&'static str,pub variable_id:String,pub unit:String,
    pub anchor_values:Vec<f64>,pub original_domain:be::Interval,pub slices:Vec<Slice>,
    pub possible_outer_intervals:Vec<be::Interval>,pub proven_empty_intervals:Vec<be::Interval>,
    pub witnessed_values:Vec<f64>,pub status:&'static str,pub requires_engineering_confirmation:bool,
}
const GOOD:&str="common_configuration_witness_in_linear_model";
const BAD:&str="no_common_configuration_in_linear_model";
pub(crate) fn project(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Policy)->Result<Report,String>{
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||r.evidence.trim().is_empty()||
        q.cases.len()!=1||!(2..=25).contains(&r.partition_edges.len()){
        return Err("conditional projection requires one anchor and 2..25 explicit reviewed partition edges".into())
    }
    let i=c.scenario.variables.iter().position(|x|x.id==r.variable_id).ok_or("unknown projection variable")?;
    let v=&c.scenario.variables[i];let edges=&r.partition_edges;
    if r.unit!=v.unit||edges.first()!=Some(&v.lower)||edges.last()!=Some(&v.upper)||
        edges.iter().any(|x|!x.is_finite())||edges.windows(2).any(|w|w[0]>=w[1]){
        return Err("partition must strictly cover the entire reviewed variable domain in its original unit".into())
    }
    let anchor=&q.cases[0];let base=baseline.cases.first().ok_or("missing projection anchor result")?;
    if base.status=="outside_reviewed_model_domain"{return Err("projection anchor outside reviewed manufacturing domain".into())}
    let ranges:Vec<_>=edges.windows(2).map(|w|be::Interval(w[0],w[1])).collect();
    let pairs=c.slabs.iter().map(|s|s.differences.len()).sum::<usize>();
    let members=c.groups.iter().map(|g|g.axis_indices.len()).sum::<usize>();
    let per_node=c.rows.len().max(1).saturating_mul(q.policy.contraction_passes)
        .saturating_add(6*c.probes.len()+204*c.zones.len()+16*pairs+114*members+24*c.required.len());
    if ranges.len().saturating_mul(2).saturating_add(3).saturating_mul(q.policy.max_nodes)
        .saturating_mul(c.domain.len().max(1)).saturating_mul(per_node)>60_000_000{
        return Err("aggregate manufacturing projection work budget exceeded".into())
    }
    let cases=ranges.iter().enumerate().map(|(k,_)|qual::Case{id:format!("projection/{k}"),values:anchor.values.clone()}).collect();
    let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
        cases,targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
    let evaluated=qual::evaluate_ranges(c,&request,i,&ranges)?;
    let column=c.system.free_occurrences.len()*6+i;
    let mut slices=Vec::new();let mut possible:Vec<be::Interval>=Vec::new();let mut empty=Vec::new();let mut points=Vec::new();
    for (interval,result) in ranges.into_iter().zip(evaluated.cases){
        let status=result.status;
        if status==BAD{empty.push(interval);}else{
            // Non-excluded bins form a necessary outer set only.
            if let Some(last)=possible.last_mut().filter(|b|b.1==interval.0){last.1=interval.1;}else{possible.push(interval);}
        }
        let witness=result.witness.as_ref().and_then(|w|w.normalized_vector.get(column)).copied();
        if let Some(x)=witness{
            if status!=GOOD||x<interval.0||x>interval.1||!x.is_finite(){return Err("inconsistent projected witness coordinate".into())}
            points.push(x);
        }
        slices.push(Slice{interval,status,witnessed_variable_value:witness,result});
    }
    if points.iter().any(|&x|empty.iter().any(|e|x>=e.0&&x<=e.1)){return Err("contradictory projected witness and proven-empty slice; review numerical model".into())}
    let status=if possible.is_empty(){"no_value_in_reviewed_domain_can_satisfy_model"}
        else if !points.is_empty(){"conditional_possible_outer_set_with_witness_points"}
        else{"conditional_possible_outer_set_unresolved"};
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),evidence:r.evidence.clone(),
        basis:"One manufacturing variable is free on each closed reviewed partition interval, all others fixed at the anchor. Excluded bins contain no common numerical configuration; non-excluded bins form a necessary outer projection, not an allowable or guaranteed interval. A witness certifies only its exact numerical manufacturing coordinate. Adjacent bins share endpoints. No uniform distribution, yield, physical assembly or tolerance allocation approval.",
        anchor_case_id:anchor.id.clone(),anchor_status:base.status,variable_id:v.id.clone(),unit:v.unit.clone(),anchor_values:anchor.values.clone(),
        original_domain:be::Interval(v.lower,v.upper),slices,possible_outer_intervals:possible,proven_empty_intervals:empty,witnessed_values:points,status,requires_engineering_confirmation:true})
}
