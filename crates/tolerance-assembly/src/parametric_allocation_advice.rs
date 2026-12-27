//! Interpretable allocation recommendations from the complete evaluated
//! discrete catalog. No learned attribution or causal manufacturing claim.
use serde::Serialize;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::parametric_allocation::{self as allocation,Alternative,Level};
#[derive(Debug,Serialize)]
pub struct TargetDelta{
    pub measurement_id:String,pub before_pass_bounds:[f64;2],pub after_pass_bounds:[f64;2],
    pub change_in_conservative_pass_fraction:f64,
}
#[derive(Debug,Serialize)]
pub struct Contrast{
    pub before_index:usize,pub after_index:usize,
    pub cost_delta_per_unit:f64,
    pub before_joint_pass_bounds:[f64;2],pub after_joint_pass_bounds:[f64;2],
    pub joint_conservative_pass_fraction_delta:f64,pub unknown_fraction_delta:f64,
    pub before_meets_sample_policy:bool,pub after_meets_sample_policy:bool,
    pub targets:Vec<TargetDelta>,
}
#[derive(Debug,Serialize)]
pub struct Change{
    pub variable_id:String,pub baseline_level:Level,pub recommended_level:Level,
    /// Change only this variable, keeping all others at baseline levels.
    pub isolated_from_baseline:Contrast,
    /// Add this variable's change last, keeping all others at recommended levels.
    pub conditional_at_recommended_context:Contrast,
    /// Context dependence of the aggregate pass score, not an interaction proof.
    pub context_delta_difference:f64,
    pub structurally_related_target_ids:Vec<String>,pub exact_bound_faces:Vec<tolerance_drafton_bridge::exchange::FaceKey>,
    pub equivalent_nonfixed_action_variable_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct PolicyDiagnostic{
    pub alternative_index:usize,pub nominal_within_limits:bool,
    pub joint_pass_shortfall:f64,pub unknown_fraction_excess:f64,
    pub target_shortfalls:Vec<(String,f64)>,
}
#[derive(Debug,Serialize)]
pub struct GateCoverage{
    pub gate:&'static str,pub measurement_id:Option<String>,
    pub required:f64,pub best_observed:f64,pub satisfying_alternative_count:usize,
    pub best_alternative_index:usize,
}
#[derive(Debug,Serialize)]
pub struct StructuralPolicyAdvice{
    pub scalar_conflict_findings:Vec<crate::parametric_scenario_edit::ConflictFinding>,
    pub nonfixed_variables_without_structural_target_link:Vec<String>,
    pub equivalent_nonfixed_action_pair_count:usize,pub sample_qualified_alternative_count:usize,
    pub policy_gates:Vec<GateCoverage>,pub nominal_within_all_limits:bool,
    pub all_numeric_gates_individually_reachable:bool,pub numeric_gates_jointly_reachable:bool,
    pub sample_recommendation_without_detected_scalar_conflicts:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub allocation:allocation::Report,
    pub baseline_diagnostic:PolicyDiagnostic,
    pub recommended_vs_baseline:Option<Contrast>,
    pub changes:Vec<Change>,
    /// Diagnostic only, not an approved alternative if no candidate qualifies.
    pub highest_joint_conservative_pass_index:usize,
    pub highest_joint_pass_diagnostic:PolicyDiagnostic,pub structural_policy_advice:StructuralPolicyAdvice,
}
fn compare(a:&Alternative,b:&Alternative)->Result<Contrast,String>{
    if a.targets.len()!=b.targets.len()||a.targets.iter().zip(&b.targets).any(|(a,b)|a.measurement_id!=b.measurement_id){
        return Err("allocation recommendation target identity mismatch".into())
    }
    Ok(Contrast{before_index:a.index,after_index:b.index,cost_delta_per_unit:b.total_cost_per_unit-a.total_cost_per_unit,
        before_joint_pass_bounds:a.joint_pass_fraction_bounds,after_joint_pass_bounds:b.joint_pass_fraction_bounds,
        joint_conservative_pass_fraction_delta:b.joint_pass_fraction_bounds[0]-a.joint_pass_fraction_bounds[0],
        unknown_fraction_delta:b.unknown_fraction-a.unknown_fraction,before_meets_sample_policy:a.meets_sample_policy,
        after_meets_sample_policy:b.meets_sample_policy,targets:a.targets.iter().zip(&b.targets).map(|(a,b)|TargetDelta{
            measurement_id:a.measurement_id.clone(),before_pass_bounds:a.pass_fraction_bounds,after_pass_bounds:b.pass_fraction_bounds,
            change_in_conservative_pass_fraction:b.pass_fraction_bounds[0]-a.pass_fraction_bounds[0]}).collect()})
}
fn diagnostic(a:&Alternative,p:&allocation::Policy,nominal:bool)->PolicyDiagnostic{
    PolicyDiagnostic{alternative_index:a.index,nominal_within_limits:nominal,
        joint_pass_shortfall:(p.minimum_joint_pass_fraction-a.joint_pass_fraction_bounds[0]).max(0.0),
        unknown_fraction_excess:(a.unknown_fraction-p.max_unknown_fraction).max(0.0),
        target_shortfalls:a.targets.iter().filter_map(|q|{
            let d=(q.required_pass_fraction-q.pass_fraction_bounds[0]).max(0.0);
            (d>0.0).then(||(q.measurement_id.clone(),d))
        }).collect()}
}
/// Modify one catalog ID in a fully evaluated configuration and recover its
/// actual evaluated alternative, without a new solver call or interpolation.
fn substitute<'a>(all:&'a [Alternative],a:&Alternative,i:usize,level:&str)->Result<&'a Alternative,String>{
    all.iter().find(|b|b.choices.len()==a.choices.len()&&b.choices.iter().zip(&a.choices).enumerate().all(|(j,(x,y))|{
        x.variable_id==y.variable_id&&if i==j{x.level.id==level}else{x.level.id==y.level.id}
    })).ok_or("missing evaluated single-variable counterfactual".into())
}
fn coverage(all:&[Alternative],gate:&'static str,id:Option<String>,required:f64,lower_is_better:bool,
    value:impl Fn(&Alternative)->f64)->Result<GateCoverage,String>{
    let best=all.iter().min_by(|a,b|{
        let order=value(a).total_cmp(&value(b));
        (if lower_is_better{order}else{order.reverse()}).then(a.index.cmp(&b.index))
    }).ok_or("empty allocation gate inventory")?;
    let satisfying_alternative_count=all.iter().filter(|a|if lower_is_better{value(a)<=required}else{value(a)>=required}).count();
    Ok(GateCoverage{gate,measurement_id:id,required,best_observed:value(best),satisfying_alternative_count,best_alternative_index:best.index})
}
pub fn evaluate(exchange:&Exchange,r:&allocation::Request)->Result<Report,String>{
    let structure=crate::parametric_chain_graph::analyze(exchange,&r.model)?;
    let result=allocation::optimize(exchange,r)?;
    let all=&result.alternatives;
    if all.iter().any(|a|a.targets.len()!=r.policy.targets.len()||a.targets.iter().zip(&r.policy.targets).any(|(a,b)|a.measurement_id!=b.measurement_id)){
        return Err("allocation advice gate target identity mismatch".into())
    }
    let baseline=all.get(result.baseline_index).ok_or("missing allocation baseline")?;
    let best=all.iter().max_by(|a,b|a.joint_pass.cmp(&b.joint_pass)
        .then(b.unknown_fraction.total_cmp(&a.unknown_fraction))
        .then(b.total_cost_per_unit.total_cmp(&a.total_cost_per_unit))
        .then(b.index.cmp(&a.index))).ok_or("empty allocation result")?;
    let highest_joint_pass_diagnostic=diagnostic(best,&r.policy,result.nominal_within_all_limits);
    let highest_joint_conservative_pass_index=best.index;
    let baseline_diagnostic=diagnostic(baseline,&r.policy,result.nominal_within_all_limits);
    let mut changes=Vec::new();let mut recommended_vs_baseline=None;
    if let Some(index)=result.recommended_index{
        let target=all.get(index).ok_or("missing recommended allocation")?;
        recommended_vs_baseline=Some(compare(baseline,target)?);
        for (i,(a,b)) in baseline.choices.iter().zip(&target.choices).enumerate(){
            if a.variable_id!=b.variable_id{return Err("allocation variable identity mismatch".into())}
            if a.level.id==b.level.id{continue}
            let isolated=substitute(all,baseline,i,&b.level.id)?;
            let rollback=substitute(all,target,i,&a.level.id)?;
            let x=compare(baseline,isolated)?;let y=compare(rollback,target)?;
            changes.push(Change{variable_id:a.variable_id.clone(),baseline_level:a.level.clone(),recommended_level:b.level.clone(),
                context_delta_difference:y.joint_conservative_pass_fraction_delta-x.joint_conservative_pass_fraction_delta,
                isolated_from_baseline:x,conditional_at_recommended_context:y,
                structurally_related_target_ids:structure.targets.iter().filter(|t|t.links.iter().any(|v|v.variable_id==a.variable_id)).map(|t|t.measurement_id.clone()).collect(),
                exact_bound_faces:structure.face_inventory.iter().filter(|f|f.bound_variable_ids.contains(&a.variable_id)).map(|f|f.face.clone()).collect(),
                equivalent_nonfixed_action_variable_ids:structure.equivalent_variable_actions.iter().filter(|v|v.both_nonfixed)
                    .filter_map(|v|if v.a_variable_id==a.variable_id{Some(v.b_variable_id.clone())}else if v.b_variable_id==a.variable_id{Some(v.a_variable_id.clone())}else{None}).collect()});
        }
    }
    let mut policy_gates=vec![
        coverage(all,"minimum_joint_pass",None,r.policy.minimum_joint_pass_fraction,false,|a|a.joint_pass_fraction_bounds[0])?,
        coverage(all,"maximum_unknown",None,r.policy.max_unknown_fraction,true,|a|a.unknown_fraction)?,
    ];
    for (j,t) in r.policy.targets.iter().enumerate(){
        policy_gates.push(coverage(all,"minimum_target_pass",Some(t.measurement_id.clone()),t.minimum_pass_fraction,false,|a|a.targets[j].pass_fraction_bounds[0])?);
    }
    let all_numeric_gates_individually_reachable=policy_gates.iter().all(|g|g.satisfying_alternative_count>0);
    let numeric_gates_jointly_reachable=all.iter().any(|a|a.joint_pass_fraction_bounds[0]>=r.policy.minimum_joint_pass_fraction&&
        a.unknown_fraction<=r.policy.max_unknown_fraction&&a.targets.iter().zip(&r.policy.targets).all(|(x,t)|x.pass_fraction_bounds[0]>=t.minimum_pass_fraction));
    let scalar_conflict_findings:Vec<_>=crate::parametric_scenario_edit::findings(&structure).into_iter().collect();
    let structural_policy_advice=StructuralPolicyAdvice{
        sample_recommendation_without_detected_scalar_conflicts:result.recommended_index.is_some()&&scalar_conflict_findings.is_empty(),
        scalar_conflict_findings,nonfixed_variables_without_structural_target_link:structure.nonfixed_variables_without_structural_target_link,
        equivalent_nonfixed_action_pair_count:structure.equivalent_variable_actions.iter().filter(|v|v.both_nonfixed).count(),
        sample_qualified_alternative_count:all.iter().filter(|a|a.meets_sample_policy).count(),
        policy_gates,nominal_within_all_limits:result.nominal_within_all_limits,all_numeric_gates_individually_reachable,numeric_gates_jointly_reachable,
    };
    Ok(Report{document_key:result.document_key.clone(),basis:"Discrete evaluated alternatives using common process records; per-variable baseline and recommended-context contrasts; no additive attribution, causal claim, continuous extrapolation or certified yield. No recommendation if no catalog option meets policy. Gate coverage is over the same finite evaluated alternatives; structural conflicts and equivalent actions require review, not automatic model changes.",
        allocation:result,baseline_diagnostic,recommended_vs_baseline,changes,highest_joint_conservative_pass_index,highest_joint_pass_diagnostic,structural_policy_advice})
}
