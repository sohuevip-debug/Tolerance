//! Explicit review of a freshly recalculated allocation. Creates a proposed
//! manufacturing-domain change record, never modifies the scenario or PMI.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_joint_allocation as allocation,floating_case_qualification as qual,contact::TrimInput,fit::CylinderTrimInput};
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct BoundChange{
    pub variable_id:String,pub unit:String,pub expected_original:be::Interval,pub proposed:be::Interval,
    pub independent_engineering_evidence:String,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Revision{
    pub parent_revision_id:String,pub proposed_revision_id:String,pub source:String,pub changes:Vec<BoundChange>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Review{
    pub expected_document_key:String,pub expected_baseline_option_id:String,pub expected_option:allocation::OptionInput,
    pub expected_axes:Vec<allocation::Axis>,pub expected_variable_order:Vec<String>,pub expected_anchor:qual::Case,
    pub expected_targets:Vec<qual::Target>,pub expected_pareto_option_ids:Vec<String>,
    pub expected_cost_unit:String,pub expected_comparable_cost_scope:String,pub expected_maximum_cost:Option<f64>,
    #[serde(default)]pub expected_piecewise_policy:Option<allocation::PiecewisePolicy>,#[serde(default)]pub expected_proof_kind:Option<String>,
    pub reviewer:String,pub source:String,pub acknowledge_conditional_not_release:bool,pub requested_revision:Revision,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub allocation_request:allocation::Request,pub review:Review}
#[derive(Debug,Serialize)]
pub struct Gate{pub name:&'static str,pub satisfied:bool}
#[derive(Debug,Serialize)]
pub struct Proposal<'a>{
    pub schema_version:u32,pub document_key:String,pub selected_option_id:String,pub reviewer:String,pub source:String,
    pub revision:&'a Revision,pub requires_reanalysis:bool,pub engineering_release_authorized:bool,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub status:&'static str,pub selected_option_id:String,
    pub gates:Vec<Gate>,pub proposal:Option<Proposal<'a>>,pub analysis:floating::Report<'a>,
    pub requires_engineering_confirmation:bool,pub cad_or_pmi_modified:bool,pub engineering_release_authorized:bool,
}
fn same<T:Serialize>(a:&T,b:&T)->Result<bool,String>{
    Ok(serde_json::to_value(a).map_err(|e|e.to_string())?==serde_json::to_value(b).map_err(|e|e.to_string())?)
}
fn same_interval(a:be::Interval,b:be::Interval)->bool{a.0==b.0&&a.1==b.1}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    let a=&r.allocation_request;let v=&r.review;let rev=&v.requested_revision;
    if v.expected_document_key!=scene.document_key||v.expected_baseline_option_id!=a.allocation.baseline_option_id||
        v.reviewer.trim().is_empty()||v.source.trim().is_empty()||!v.acknowledge_conditional_not_release||
        rev.parent_revision_id.trim().is_empty()||rev.proposed_revision_id.trim().is_empty()||rev.parent_revision_id==rev.proposed_revision_id||
        rev.source.trim().is_empty()||!(1..=4).contains(&rev.changes.len())||a.qualification.cases.len()!=1||
        !same(&v.expected_axes,&a.allocation.axes)?||v.expected_variable_order!=a.qualification.variable_order||
        !same(&v.expected_anchor,&a.qualification.cases[0])?||!same(&v.expected_targets,&a.qualification.targets)?||
        v.expected_cost_unit!=a.allocation.cost_unit||v.expected_comparable_cost_scope!=a.allocation.comparable_cost_scope||
        v.expected_maximum_cost!=a.allocation.maximum_recurring_cost_per_started_unit||!same(&v.expected_piecewise_policy,&a.allocation.piecewise_policy)?{
        return Err("stale or incomplete joint allocation review identity/engineering acknowledgement".into())
    }
    let selected=a.allocation.options.iter().find(|o|o.id==v.expected_option.id).ok_or("reviewed option no longer exists")?;
    if !same(&v.expected_option,selected)?{return Err("reviewed option bounds, capability or cost snapshot changed".into())}
    if selected.proposed_intervals.len()!=a.allocation.axes.len(){return Err("reviewed axis interval count mismatch".into())}
    let mut changed=BTreeSet::new();
    for (axis,&proposed) in a.allocation.axes.iter().zip(&selected.proposed_intervals){
        let orig=a.scenario.variables.iter().find(|x|x.id==axis.variable_id).ok_or("review option axis not in original scenario")?;
        if !same_interval(proposed,be::Interval(orig.lower,orig.upper)){changed.insert(axis.variable_id.as_str());}
    }
    let mut edits=BTreeSet::new();
    for edit in &rev.changes{
        let i=a.allocation.axes.iter().position(|x|x.variable_id==edit.variable_id).ok_or("revision change not in reviewed allocation axes")?;
        let orig=a.scenario.variables.iter().find(|x|x.id==edit.variable_id).ok_or("unknown revision variable")?;
        if !changed.contains(edit.variable_id.as_str())||!edits.insert(edit.variable_id.as_str())||edit.unit!=orig.unit||
            edit.independent_engineering_evidence.trim().is_empty()||!same_interval(edit.expected_original,be::Interval(orig.lower,orig.upper))||
            !same_interval(edit.proposed,selected.proposed_intervals[i]){
            return Err("stale, incomplete or unsupported independent bound change".into())
        }
    }
    if changed!=edits{return Err("independent engineering evidence required for every changed variable".into())}
    let analysis=floating::evaluate_with_joint_allocation(scene,planes,cylinders,&a.scenario,&a.qualification,&a.allocation)?;
    let report=analysis.joint_allocation.as_ref().ok_or("missing recalculated allocation")?;
    let option=report.options.iter().find(|o|o.id==selected.id).ok_or("missing recalculated reviewed option")?;
    let expected_kind=v.expected_proof_kind.as_deref().unwrap_or("fixed_adjustable");
    if !matches!(expected_kind,"fixed_adjustable"|"piecewise_adjustable"){return Err("invalid expected reviewed allocation proof kind".into())}
    let gates=vec![
        Gate{name:"expected_pareto_snapshot_unchanged",satisfied:report.pareto_option_ids==v.expected_pareto_option_ids},
        Gate{name:"selected_option_in_recalculated_pareto_front",satisfied:report.pareto_option_ids.contains(&selected.id)},
        Gate{name:"reviewed_whole_box_proof_kind_unchanged",satisfied:option.proof_kind==expected_kind&&option.whole_box_model_proven},
        Gate{name:"reviewed_process_envelope_contained",satisfied:option.capability_not_contained_axis_indices.is_empty()},
        Gate{name:"reviewed_cost_ceiling_met",satisfied:option.within_cost_ceiling},
    ];
    let passed=gates.iter().all(|g|g.satisfied);
    let proposal=passed.then(||Proposal{schema_version:1,document_key:scene.document_key.clone(),selected_option_id:selected.id.clone(),
        reviewer:v.reviewer.clone(),source:v.source.clone(),revision:rev,requires_reanalysis:true,engineering_release_authorized:false});
    Ok(Report{document_key:scene.document_key.clone(),reviewer:v.reviewer.clone(),source:v.source.clone(),
        status:if passed{"reviewed_change_proposal_requires_reanalysis"}else{"review_blocked_no_change_proposal"},
        selected_option_id:selected.id.clone(),gates,proposal,analysis,requires_engineering_confirmation:true,cad_or_pmi_modified:false,engineering_release_authorized:false})
}
