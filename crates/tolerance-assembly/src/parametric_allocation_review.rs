//! Engineering handoff of a freshly re-evaluated process allocation.
//! Process offset scaling NEVER becomes a drawing tolerance or a revised
//! manufacturing domain without independently specified engineering bounds.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_allocation_compare as compare,parametric_scenario_edit as revision};
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Decision{
    pub variable_id:String,pub expected_before_level_id:String,pub expected_after_level_id:String,
    pub expected_before_scale:f64,pub expected_after_scale:f64,
    pub expected_before_cost_per_unit:f64,pub expected_after_cost_per_unit:f64,
    pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoundChange{
    pub variable_id:String,pub expected:[f64;2],pub replacement:[f64;2],
    /// Independent basis for the proposed domain, not merely offset scale.
    pub engineering_bound_evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Revision{
    pub parent_revision_id:String,pub revision_id:String,pub source:String,pub bounds:Vec<BoundChange>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Review{
    pub expected_document_key:String,pub expected_comparison_id:String,pub reviewer:String,pub source:String,
    pub decisions:Vec<Decision>,pub maximum_after_cost_per_unit:f64,
    pub minimum_paired_joint_pass_change:f64,pub maximum_observed_joint_regressions:usize,
    /// Explicit acceptance of the finite-sample/local-solve limitation.
    pub acknowledge_sample_only:bool,
    pub requested_revision:Option<Revision>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub comparison:compare::Request,pub review:Review}
#[derive(Debug,Serialize)]
pub struct Gate{pub name:&'static str,pub satisfied:bool,pub observed:String,pub required:String}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,pub status:&'static str,pub basis:&'static str,
    pub gates:Vec<Gate>,pub decisions:Vec<Decision>,pub comparison:compare::Report,
    pub revised_scenario:Option<revision::Report>,pub requires_new_process_evidence:bool,
    pub requires_reanalysis_before_engineering_release:bool,pub cad_or_pmi_modified:bool,
}
fn present(s:&str)->bool{!s.trim().is_empty()}
pub fn evaluate(exchange:&Exchange,r:Request)->Result<Report,String>{
    let Review{expected_document_key,expected_comparison_id,reviewer,source,decisions,maximum_after_cost_per_unit,
        minimum_paired_joint_pass_change,maximum_observed_joint_regressions,acknowledge_sample_only,requested_revision}=r.review;
    if expected_document_key!=exchange.document_key||expected_document_key!=r.comparison.model.assembly.document_key||
        expected_comparison_id!=r.comparison.comparison_id||!present(&reviewer)||!present(&source)||!acknowledge_sample_only||
        !maximum_after_cost_per_unit.is_finite()||maximum_after_cost_per_unit<0.0||
        !minimum_paired_joint_pass_change.is_finite()||!(-1.0..=1.0).contains(&minimum_paired_joint_pass_change)||
        decisions.len()!=r.comparison.changes.len(){return Err("invalid engineering allocation review scope or policy".into())}
    let mut seen=BTreeSet::new();let mut changed=BTreeSet::new();
    for (d,c) in decisions.iter().zip(&r.comparison.changes){
        if d.variable_id!=c.variable_id||!seen.insert(d.variable_id.as_str())||!present(&d.evidence)||
            d.expected_before_level_id!=c.before.id||d.expected_after_level_id!=c.after.id||
            d.expected_before_scale!=c.before.offset_scale||d.expected_after_scale!=c.after.offset_scale||
            d.expected_before_cost_per_unit!=c.before.cost_per_unit||d.expected_after_cost_per_unit!=c.after.cost_per_unit{
            return Err("stale or undocumented process allocation decision".into())
        }
        if c.before.offset_scale!=c.after.offset_scale||c.before.id!=c.after.id||c.before.cost_per_unit!=c.after.cost_per_unit{
            changed.insert(c.variable_id.clone());
        }
    }
    if changed.is_empty(){return Err("no changed process allocation to review".into())}
    let model_snapshot=if let Some(rev)=&requested_revision{
        if !present(&rev.parent_revision_id)||!present(&rev.revision_id)||rev.parent_revision_id==rev.revision_id||
            !present(&rev.source)||rev.bounds.is_empty()||rev.bounds.len()>48{return Err("invalid requested independent bound revision".into())}
        let mut edits=BTreeSet::new();
        for b in &rev.bounds{
            if !changed.contains(&b.variable_id)||!edits.insert(b.variable_id.as_str())||!present(&b.engineering_bound_evidence){
                return Err("requested bound change lacks matching allocation decision or independent evidence".into())
            }
            let v=r.comparison.model.variables.iter().find(|v|v.id==b.variable_id).ok_or("unknown variable in independent bound revision")?;
            if [v.lower,v.upper]!=b.expected||b.expected==b.replacement||b.replacement.iter().any(|x|!x.is_finite()||x.abs()>1e12)||
                b.replacement[0]>0.0||b.replacement[1]<0.0{return Err("invalid or stale explicit manufacturing interval".into())}
        }
        Some(serde_json::to_value(&r.comparison.model).map_err(|e|e.to_string())?)
    }else{None};
    // Re-evaluate rather than trusting a previously saved report or claimed
    // recommended option, with the original reviewed model and common records.
    let comparison=compare::evaluate(exchange,r.comparison)?;
    let lower_change=comparison.joint.paired_pass_fraction_change_bounds[0];
    let regressions=comparison.joint.observed_regressions;
    let gates=vec![
        Gate{name:"after_sample_policy",satisfied:comparison.after_meets_sample_policy,
            observed:comparison.after_meets_sample_policy.to_string(),required:"true".into()},
        Gate{name:"after_cost_cap",satisfied:comparison.after_cost_per_unit<=maximum_after_cost_per_unit,
            observed:comparison.after_cost_per_unit.to_string(),required:format!("at most {maximum_after_cost_per_unit}")},
        Gate{name:"conservative_paired_joint_change",satisfied:lower_change>=minimum_paired_joint_pass_change,
            observed:lower_change.to_string(),required:format!("at least {minimum_paired_joint_pass_change}")},
        Gate{name:"observed_joint_regression_limit",satisfied:regressions<=maximum_observed_joint_regressions,
            observed:regressions.to_string(),required:format!("at most {maximum_observed_joint_regressions}")},
    ];
    let passed=gates.iter().all(|g|g.satisfied);
    let revised_scenario=if passed{
        if let (Some(rev),Some(model))=(requested_revision,model_snapshot){
            let model=serde_json::from_value(model).map_err(|e|e.to_string())?;
            let edits=rev.bounds.into_iter().map(|b|revision::Edit::VariableBounds{variable_id:b.variable_id,
                expected:b.expected,replacement:b.replacement,evidence:b.engineering_bound_evidence}).collect();
            Some(revision::apply(exchange,revision::Request{document_key:expected_document_key.clone(),
                parent_revision_id:rev.parent_revision_id,revision_id:rev.revision_id,reviewer:reviewer.clone(),
                source:rev.source,model,edits})?)
        }else{None}
    }else{None};
    let status=if !passed{"review_gates_not_met_no_revision"}else if revised_scenario.is_some(){
        "reviewed_domain_revision_prepared_new_analysis_required"
    }else{"sample_policy_process_allocation_reviewed_no_domain_revision"};
    Ok(Report{document_key:exchange.document_key.clone(),reviewer,source,status,
        basis:"Fresh paired record evaluation against explicit review gates. Accepted offset scale is a process hypothesis, not a drawing tolerance. Optional independent domain changes are applied by existing revision validation only; comparison outcomes refer to the original domain. No manufacturing release or CAD/PMI modification.",
        gates,decisions,comparison,revised_scenario,requires_new_process_evidence:true,requires_reanalysis_before_engineering_release:true,cad_or_pmi_modified:false})
}
