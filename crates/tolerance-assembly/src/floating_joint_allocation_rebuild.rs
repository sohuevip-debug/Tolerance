//! Rebuild a separate proposed manufacturing scenario and rerun the
//! compiled numerical model from the same native geometry. No in-place
//! mutation, drawing tolerance change or release authorization.
use serde::{Deserialize,Serialize};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_joint_allocation as allocation,floating_joint_allocation_review as review,
    floating_case_qualification as qual,contact::TrimInput,fit::CylinderTrimInput};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Reanalysis{
    pub reviewer:String,pub source:String,pub expected_document_key:String,pub expected_proposed_revision_id:String,
    /// Explicitly reviewed fresh anchor; unselected manufacturing values
    /// must remain exactly unchanged, and selected values lie in revised box.
    pub variable_order:Vec<String>,pub revised_anchor:qual::Case,pub acknowledge_not_release:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub review_request:review::Request,pub reanalysis:Reanalysis}
#[derive(Debug,Serialize)]
pub struct Draft{
    pub schema_version:u32,pub document_key:String,pub parent_revision_id:String,pub proposed_revision_id:String,
    pub reviewer:String,pub source:String,pub selected_option_id:String,pub scenario:floating::Scenario,
    pub variable_order:Vec<String>,pub revised_anchor:qual::Case,pub targets:Vec<qual::Target>,
    pub engineering_release_authorized:bool,pub cad_or_pmi_modified:bool,pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub status:&'static str,pub basis:&'static str,
    pub original_review:review::Report<'a>,pub reanalysis:Option<Value>,pub revised_model_draft:Option<Draft>,
    pub requires_engineering_confirmation:bool,pub engineering_release_authorized:bool,pub cad_or_pmi_modified:bool,
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    let p=&r.reanalysis;let request=&r.review_request;let a=&request.allocation_request;
    let revision=&request.review.requested_revision;
    if p.reviewer.trim().is_empty()||p.source.trim().is_empty()||!p.acknowledge_not_release||
        p.expected_document_key!=scene.document_key||p.expected_proposed_revision_id!=revision.proposed_revision_id||
        p.variable_order!=a.qualification.variable_order||p.revised_anchor.id.trim().is_empty()||
        p.revised_anchor.values.len()!=a.scenario.variables.len()||a.qualification.cases.len()!=1{
        return Err("invalid independent proposed-model reanalysis identity or explicit anchor".into())
    }
    let original_review=review::evaluate(scene,planes,cylinders,request)?;
    let basis="Fresh original review and separate rebuilt scenario from the same document and exact reviewed target scope. Apply only independently documented narrowed manufacturing bounds into a new model object; other offsets remain fixed at original anchor. Recompile and recalculate the selected candidate under the explicit revised anchor. A draft is emitted only with fresh sufficient whole-box proof and reviewed envelope/cost gates. No native CAD or PMI mutation, real manufacturing guarantee, automatic engineering release or claim of global optimality.";
    if original_review.proposal.is_none(){
        return Ok(Report{document_key:scene.document_key.clone(),reviewer:p.reviewer.clone(),source:p.source.clone(),
            status:"original_review_blocked_no_rebuild",basis,original_review,reanalysis:None,revised_model_draft:None,
            requires_engineering_confirmation:true,engineering_release_authorized:false,cad_or_pmi_modified:false})
    }
    let selected=a.allocation.options.iter().find(|o|o.id==original_review.selected_option_id).ok_or("reviewed allocation option missing")?;
    // Typed round-trip creates an independent model object. The original
    // scenario borrowed by original_review is never mutated.
    let mut revised:floating::Scenario=serde_json::from_value(serde_json::to_value(&a.scenario).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    for change in &revision.changes{
        let v=revised.variables.iter_mut().find(|v|v.id==change.variable_id).ok_or("unknown independently reviewed bound change")?;
        if v.lower!=change.expected_original.0||v.upper!=change.expected_original.1||v.unit!=change.unit||
            change.proposed.0<v.lower||change.proposed.1>v.upper||change.proposed.0>change.proposed.1{
            return Err("stale or expanding revised manufacturing domain".into())
        }
        v.lower=change.proposed.0;v.upper=change.proposed.1;
    }
    for (i,v) in revised.variables.iter().enumerate(){
        let x=p.revised_anchor.values[i];
        let selected_axis=a.allocation.axes.iter().any(|axis|axis.variable_id==v.id);
        if !x.is_finite()||x<v.lower||x>v.upper||(!selected_axis&&x!=a.qualification.cases[0].values[i]){
            return Err("reanalysis anchor outside revised bounds or changed unselected manufacturing value".into())
        }
    }
    // Reevaluate only the same selected option, preserving process and cost
    // evidence; no claim about the original multi-option Pareto front.
    let option:allocation::OptionInput=serde_json::from_value(serde_json::to_value(selected).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let piecewise_policy=a.allocation.piecewise_policy.as_ref().filter(|v|v.option_ids.contains(&selected.id)).map(|v|{let mut p=v.clone();p.option_ids=vec![selected.id.clone()];p});
    let policy=allocation::Policy{reviewer:p.reviewer.clone(),source:p.source.clone(),axes:a.allocation.axes.clone(),
        baseline_option_id:option.id.clone(),cost_unit:a.allocation.cost_unit.clone(),comparable_cost_scope:a.allocation.comparable_cost_scope.clone(),
        maximum_recurring_cost_per_started_unit:a.allocation.maximum_recurring_cost_per_started_unit,acknowledge_conditional_model_only:true,options:vec![option],piecewise_policy};
    let qualification=qual::CaseSet{reviewer:p.reviewer.clone(),source:p.source.clone(),variable_order:p.variable_order.clone(),
        cases:vec![p.revised_anchor.clone()],targets:a.qualification.targets.clone(),diagnose_unqualified_cases:a.qualification.diagnose_unqualified_cases,policy:a.qualification.policy};
    let fresh=floating::evaluate_with_joint_allocation(scene,planes,cylinders,&revised,&qualification,&policy)?;
    let proof=fresh.joint_allocation.as_ref().and_then(|v|v.options.first()).ok_or("missing independently rebuilt allocation result")?;
    let expected_kind=request.review.expected_proof_kind.as_deref().unwrap_or("fixed_adjustable");
    let fresh_kind_ok=proof.fixed_adjustable_full_box_proof||(expected_kind=="piecewise_adjustable"&&proof.piecewise_full_box_proof);
    let passed=proof.pareto_eligible&&fresh_kind_ok&&proof.capability_not_contained_axis_indices.is_empty()&&proof.within_cost_ceiling;
    let evidence=serde_json::to_value(&fresh).map_err(|e|e.to_string())?;
    drop(fresh);
    let draft=passed.then(||Draft{schema_version:1,document_key:scene.document_key.clone(),parent_revision_id:revision.parent_revision_id.clone(),
        proposed_revision_id:revision.proposed_revision_id.clone(),reviewer:p.reviewer.clone(),source:p.source.clone(),selected_option_id:selected.id.clone(),
        scenario:revised,variable_order:p.variable_order.clone(),revised_anchor:p.revised_anchor.clone(),targets:a.qualification.targets.clone(),
        engineering_release_authorized:false,cad_or_pmi_modified:false,requires_engineering_confirmation:true});
    Ok(Report{document_key:scene.document_key.clone(),reviewer:p.reviewer.clone(),source:p.source.clone(),
        status:if passed{"independent_reanalysis_completed_draft_requires_confirmation"}else{"reconstructed_model_not_proven_eligible_no_draft"},
        basis,original_review,reanalysis:Some(evidence),revised_model_draft:draft,
        requires_engineering_confirmation:true,engineering_release_authorized:false,cad_or_pmi_modified:false})
}
