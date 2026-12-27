//! Explicit counterfactual release of one reviewed datum stage for one
//! manufacturing case. Existing mate bands and all other stages stay active.
//! This diagnoses model constraint conflicts; not a datum priority/standards
//! seating algorithm or a recommendation to remove a real datum.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::FaceKey;
use crate::{floating_envelope as floating,floating_case_qualification as qual};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Release{
    pub id:String,pub case_id:String,pub frame_id:String,pub priority:usize,pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Diagnostic{
    pub reviewer:String,pub source:String,pub releases:Vec<Release>,
    /// Explicit acknowledgement that released results are counterfactual.
    pub acknowledge_not_physical_datum_release:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub diagnostic:Diagnostic}
#[derive(Debug,Serialize)]
pub struct ReleaseResult{
    pub id:String,pub case_id:String,pub frame_id:String,pub priority:usize,pub face:FaceKey,pub evidence:String,
    pub removed_row_indices:Vec<usize>,pub removed_required_boundary_index:Option<usize>,
    pub original_potential_rank_before:usize,pub original_potential_rank_after:usize,
    pub original_status:&'static str,pub released_status:&'static str,pub interpretation:&'static str,
    pub released_case:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub comparisons:Vec<ReleaseResult>,
    pub recovered_model_witnesses:usize,pub contradictory_classifications:usize,pub requires_engineering_confirmation:bool,
}
pub(crate) fn diagnose(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Diagnostic)->Result<Report,String>{
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||!r.acknowledge_not_physical_datum_release||!(1..=8).contains(&r.releases.len()){
        return Err("invalid explicit counterfactual datum release policy".into())
    }
    // Aggregate diagnostic work guard; base qualification has its own guard.
    let pairs=c.slabs.iter().map(|z|z.differences.len()).sum::<usize>();
    let members=c.groups.iter().map(|g|g.axis_indices.len()).sum::<usize>();
    let per_node=c.rows.len().max(1).saturating_mul(q.policy.contraction_passes)
        .saturating_add(6*c.probes.len()+204*c.zones.len()+16*pairs+114*members+24*c.required.len());
    if r.releases.len().saturating_mul(2).saturating_mul(q.policy.max_nodes).saturating_mul(c.domain.len().max(1)).saturating_mul(per_node)>60_000_000{
        return Err("aggregate datum release interval work budget exceeded".into())
    }
    let mut seen=BTreeSet::new();let mut identities=BTreeSet::new();
    for p in &r.releases{
        if p.id.trim().is_empty()||p.evidence.trim().is_empty()||!seen.insert(p.id.as_str())||
            !identities.insert((p.case_id.as_str(),p.frame_id.as_str(),p.priority))||!q.cases.iter().any(|k|k.id==p.case_id){
            return Err("duplicate or undocumented datum release or case identity".into())
        }
        let f=c.scenario.datum_frames.iter().find(|f|f.id==p.frame_id).ok_or("unknown reviewed datum frame")?;
        if p.priority==0||p.priority>f.stages.len(){return Err("unknown reviewed datum stage priority".into())}
    }
    let mut comparisons=Vec::new();let(mut recovered,mut contradictory)=(0,0);
    for p in &r.releases{
        let k=q.cases.iter().find(|k|k.id==p.case_id).ok_or("missing diagnostic case")?;
        let original=baseline.cases.iter().find(|v|v.id==p.case_id).ok_or("missing baseline case result")?;
        let definition=c.scenario.datum_frames.iter().find(|f|f.id==p.frame_id).ok_or("missing reviewed datum definition")?;
        let frame=c.frames.iter().find(|f|f.id==p.frame_id).ok_or("missing compiled datum trace")?;
        let stage=p.priority-1;
        let removed=frame.stage_row_indices.get(stage).ok_or("missing compiled stage row indices")?.clone();
        let boundary=*frame.stage_boundary_indices.get(stage).ok_or("missing compiled stage boundary index")?;
        if removed.is_empty()&&boundary.is_none(){return Err("datum stage has no compiled constraints to diagnose".into())}
        if removed.iter().any(|&i|i>=c.rows.len())||boundary.is_some_and(|i|!c.required.contains(&i)){
            return Err("datum stage trace does not match compiled model".into())
        }
        let rows:Vec<_>=c.rows.iter().enumerate().filter(|(i,_)|!removed.contains(i)).map(|(_,r)|r.clone()).collect();
        let required:Vec<_>=c.required.iter().copied().filter(|i|Some(*i)!=boundary).collect();
        let released_context=qual::Context{rows:&rows,required:&required,..*c};
        let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
            cases:vec![k.clone()],targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
        let mut evaluated=qual::evaluate(&released_context,&request)?;
        let case=evaluated.cases.pop().ok_or("missing released case result")?;
        let interpretation=match (original.status,case.status){
            ("no_common_configuration_in_linear_model","common_configuration_witness_in_linear_model")=>{recovered+=1;"counterfactual_release_recovers_model_witness"},
            ("common_configuration_witness_in_linear_model","no_common_configuration_in_linear_model")=>{contradictory+=1;"contradictory_monotonicity_review_required"},
            ("common_configuration_witness_in_linear_model","common_configuration_unresolved")=>"original_witness_still_valid_under_constraint_removal",
            ("common_configuration_witness_in_linear_model","common_configuration_witness_in_linear_model")=>"both_model_witnessed",
            ("no_common_configuration_in_linear_model","no_common_configuration_in_linear_model")=>"both_model_infeasible",
            ("outside_reviewed_model_domain",_)=>"outside_reviewed_domain_no_release_inference",
            _=>"counterfactual_result_inconclusive_or_new_witness",
        };
        comparisons.push(ReleaseResult{id:p.id.clone(),case_id:p.case_id.clone(),frame_id:p.frame_id.clone(),priority:p.priority,
            face:definition.stages[stage].face.clone(),evidence:p.evidence.clone(),removed_row_indices:removed,removed_required_boundary_index:boundary,
            original_potential_rank_before:if stage==0{0}else{frame.cumulative_potential_rank[stage-1]},
            original_potential_rank_after:frame.cumulative_potential_rank[stage],original_status:original.status,released_status:case.status,
            interpretation,released_case:case});
    }
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),basis:"One explicitly selected datum stage is omitted at a time from the compiled numerical first-order model; all other constraints, manufacturing offsets, selected acceptance targets and column bounds are kept. Potential rank describes original stage rows, not actual locked DOF or sequential seating. Recovered witness is a conflict diagnostic only, not approval to release a real datum or move a fixture.",
        comparisons,recovered_model_witnesses:recovered,contradictory_classifications:contradictory,requires_engineering_confirmation:true})
}
