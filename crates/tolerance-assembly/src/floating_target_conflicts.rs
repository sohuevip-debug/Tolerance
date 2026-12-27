//! Counterfactual deletion of selected acceptance targets only.
//! Assembly bands, datum boundaries, manufacturing values and pose bounds
//! are never removed. Infeasible subsets and witness-based essentiality
//! concern this numerical model, not an engineering release decision.
use serde::{Deserialize,Serialize};
use crate::{floating_envelope as floating,floating_case_qualification as qual};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Diagnostic{
    pub reviewer:String,pub source:String,pub max_deletion_queries:usize,
    pub acknowledge_not_tolerance_release:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub diagnostic:Diagnostic,
}
#[derive(Debug,Serialize)]
pub struct Attempt{
    pub removed_target_index:usize,pub retained_candidate_indices:Vec<usize>,
    pub status:&'static str,pub accepted_removal:bool,pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub case_id:String,pub baseline_status:&'static str,
    pub status:&'static str,pub retained_infeasible_target_indices:Vec<usize>,
    pub witnessed_essential_target_indices:Vec<usize>,pub not_proven_essential_target_indices:Vec<usize>,
    pub removed_target_indices:Vec<usize>,pub attempts:Vec<Attempt>,pub query_budget_exhausted:bool,
    pub requires_engineering_confirmation:bool,
}
const GOOD:&str="common_configuration_witness_in_linear_model";
const BAD:&str="no_common_configuration_in_linear_model";
pub(crate) fn diagnose(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Diagnostic)->Result<Report,String>{
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||!r.acknowledge_not_tolerance_release||
        q.cases.len()!=1||!(1..=12).contains(&q.targets.len())||!(1..=24).contains(&r.max_deletion_queries){
        return Err("target conflict diagnosis requires one reviewed case, 1..12 targets, 1..24 queries and acknowledgement".into())
    }
    let base=baseline.cases.first().ok_or("missing target conflict baseline")?;
    let n=q.targets.len();
    if base.status==BAD{
        let pairs=c.slabs.iter().map(|s|s.differences.len()).sum::<usize>();
        let members=c.groups.iter().map(|g|g.axis_indices.len()).sum::<usize>();
        let per_node=c.rows.len().max(1).saturating_mul(q.policy.contraction_passes)
            .saturating_add(6*c.probes.len()+204*c.zones.len()+16*pairs+114*members+24*c.required.len());
        if r.max_deletion_queries.saturating_mul(2).saturating_add(3).saturating_mul(q.policy.max_nodes)
            .saturating_mul(c.domain.len().max(1)).saturating_mul(per_node)>60_000_000{
            return Err("aggregate target conflict search work budget exceeded".into())
        }
    }
    let mut active:Vec<usize>=if base.status==BAD{(0..n).collect()}else{Vec::new()};
    let mut essential=vec![false;n];let mut last:Vec<Option<Vec<usize>>>=vec![None;n];let mut attempts=Vec::new();
    // Active scope remains proven infeasible. A witness after deleting target
    // t certifies t is essential in any subsequently reduced active scope
    // that still contains t. Unknown classifications never justify removal.
    while base.status==BAD&&attempts.len()<r.max_deletion_queries{
        let Some(i)=active.iter().copied().find(|&i|!essential[i]&&last[i].as_ref()!=Some(&active))else{break};
        last[i]=Some(active.clone());
        let subset:Vec<_>=active.iter().copied().filter(|&j|j!=i).collect();
        let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
            cases:q.cases.clone(),targets:subset.iter().map(|&j|q.targets[j].clone()).collect(),diagnose_unqualified_cases:false,policy:q.policy};
        let mut evaluated=qual::evaluate_subset(c,&request)?;
        let result=evaluated.cases.pop().ok_or("missing target deletion result")?;
        let status=result.status;let accepted=status==BAD;
        if accepted{active=subset.clone();}else if status==GOOD{essential[i]=true;}
        attempts.push(Attempt{removed_target_index:i,retained_candidate_indices:subset,status,accepted_removal:accepted,result});
    }
    let essential_indices:Vec<_>=active.iter().copied().filter(|&i|essential[i]).collect();
    let unknown:Vec<_>=active.iter().copied().filter(|&i|!essential[i]).collect();
    let pending=active.iter().any(|&i|!essential[i]&&last[i].as_ref()!=Some(&active));
    let exhausted=base.status==BAD&&attempts.len()==r.max_deletion_queries&&pending;
    let status=if base.status!=BAD{"baseline_not_proven_infeasible"}
        else if active.is_empty(){"base_assembly_infeasible_without_selected_targets"}
        else if unknown.is_empty(){"inclusion_minimal_selected_target_conflict_in_model"}
        else{"proven_infeasible_subset_minimality_unresolved"};
    let removed=if base.status==BAD{(0..n).filter(|i|!active.contains(i)).collect()}else{Vec::new()};
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Counterfactual removal of reviewed selected acceptance targets only, in original target order. Every accepted removal preserves proven numerical infeasibility. A retained target is essential only if a deletion search produces a witness; unknown results cannot prove minimality. An inclusion-minimal conflict is order-dependent and not minimum cardinality or unique. Empty conflict identifies base assembly/datum infeasibility. No tolerance change, PMI modification, physical fixture change or approval.",
        case_id:base.id.clone(),baseline_status:base.status,status,retained_infeasible_target_indices:active,
        witnessed_essential_target_indices:essential_indices,not_proven_essential_target_indices:unknown,removed_target_indices:removed,
        attempts,query_budget_exhausted:exhausted,requires_engineering_confirmation:true})
}
