//! Source-locked transitions between existing GD&T jobs. No second solver.
use super::{Job,Project,Report,Stamp,MAX_JSON,read_json,report_hash,stamp};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::{collections::BTreeMap,path::Path};
use tolerance_assembly::{parametric_propagation as prop,parametric_joint_gdt as joint,
    parametric_joint_gdt_policy as groups,parametric_joint_pattern as pattern,
    parametric_gdt_spec_options as specs,parametric_gdt_process_plan as plan,
    parametric_gdt_observation_intake as intake,parametric_gdt_process_options as routes,
    parametric_joint_sensitivity as sensitivity,parametric_contribution as contribution,
    parametric_allocation as allocation,parametric_continuous_allocation as continuous,
    parametric_allocation_compare as compare,parametric_allocation_review as allocation_review,parametric_route_allocation as route_allocation,
    parametric_quality as quality,parametric_risk as risk,parametric_process_uncertainty as uncertainty,parametric_replay as replay,parametric_review_round as round,parametric_knowledge as knowledge,parametric_scenario_edit as revision};

#[derive(Clone,Copy,Debug,PartialEq,Eq,Serialize,Deserialize)]
#[serde(rename_all="snake_case")]
pub enum Stage{Joint,CommonDatum,Pattern,Specification,RouteSpecification,IndividualProcess,PatternProcess,Intake,Evaluate,PropagationSensitivity,JointSensitivity,RouteSensitivity,SensitivityContribution,SensitivityFollowup,SensitivityAllocation,SensitivityContinuousAllocation,ContributionAllocation,ContributionContinuousAllocation,AllocationAdvice,AllocationCompare,ContinuousCompare,AllocationReview,AllocationGdtPlan,AllocationPatternPlan,RouteAllocation,WorkflowPropagation,WorkflowSensitivity,WorkflowQuality,PropagationQuality,QualityRisk,QualityUncertainty,QualityReplay,RiskReplay,UncertaintyReplay,WorkflowReviewPacket,SemanticCapture,WorkflowKnowledge,PropagationKnowledge,RiskKnowledge,RiskRevision,RevisionPropagation,RevisionQuality}
impl Stage{
    pub const ALL:[Self;42]=[Self::Joint,Self::CommonDatum,Self::Pattern,Self::Specification,Self::RouteSpecification,Self::IndividualProcess,Self::PatternProcess,Self::Intake,Self::Evaluate,Self::PropagationSensitivity,Self::JointSensitivity,Self::RouteSensitivity,Self::SensitivityContribution,Self::SensitivityFollowup,Self::SensitivityAllocation,Self::SensitivityContinuousAllocation,Self::ContributionAllocation,Self::ContributionContinuousAllocation,Self::AllocationAdvice,Self::AllocationCompare,Self::ContinuousCompare,Self::AllocationReview,Self::AllocationGdtPlan,Self::AllocationPatternPlan,Self::RouteAllocation,Self::WorkflowPropagation,Self::WorkflowSensitivity,Self::WorkflowQuality,Self::PropagationQuality,Self::QualityRisk,Self::QualityUncertainty,Self::QualityReplay,Self::RiskReplay,Self::UncertaintyReplay,Self::WorkflowReviewPacket,Self::SemanticCapture,Self::WorkflowKnowledge,Self::PropagationKnowledge,Self::RiskKnowledge,Self::RiskRevision,Self::RevisionPropagation,Self::RevisionQuality];
    pub fn source(self)->Job{match self{
        Self::Joint|Self::PropagationSensitivity|Self::PropagationQuality|Self::PropagationKnowledge=>Job::ParametricPropagation,
        Self::WorkflowPropagation|Self::WorkflowSensitivity|Self::WorkflowQuality|Self::WorkflowReviewPacket|Self::WorkflowKnowledge=>Job::ParametricWorkflow,
        Self::SemanticCapture=>Job::ParametricReviewPacket,
        Self::QualityRisk|Self::QualityUncertainty|Self::QualityReplay=>Job::ParametricQuality,
        Self::RiskReplay|Self::RiskKnowledge|Self::RiskRevision=>Job::ParametricRisk,Self::UncertaintyReplay=>Job::ParametricProcessUncertainty,
        Self::RevisionPropagation|Self::RevisionQuality=>Job::ParametricScenarioEdit,
        Self::CommonDatum|Self::Pattern|Self::Specification|Self::IndividualProcess|Self::JointSensitivity=>Job::ParametricJointGdt,
        Self::PatternProcess=>Job::ParametricJointPattern,
        Self::RouteSpecification|Self::RouteSensitivity=>Job::ParametricGdtProcessOptions,
        Self::SensitivityContribution|Self::SensitivityFollowup|Self::SensitivityAllocation|Self::SensitivityContinuousAllocation|Self::RouteAllocation=>Job::ParametricJointSensitivity,
        Self::ContributionAllocation|Self::ContributionContinuousAllocation=>Job::ParametricContribution,
        Self::AllocationAdvice|Self::AllocationCompare|Self::AllocationGdtPlan|Self::AllocationPatternPlan=>Job::ParametricAllocation,
        Self::ContinuousCompare=>Job::ParametricContinuousAllocation,
        Self::AllocationReview=>Job::ParametricAllocationCompare,
        Self::Intake=>Job::ParametricGdtProcessPlan,Self::Evaluate=>Job::ParametricGdtObservationIntake,
    }}
    pub fn destination(self)->Job{match self{
        Self::Joint=>Job::ParametricJointGdt,Self::CommonDatum=>Job::ParametricJointGdtPolicy,
        Self::Pattern=>Job::ParametricJointPattern,Self::Specification|Self::RouteSpecification=>Job::ParametricGdtSpecOptions,
        Self::IndividualProcess|Self::PatternProcess=>Job::ParametricGdtProcessPlan,
        Self::Intake=>Job::ParametricGdtObservationIntake,Self::Evaluate=>Job::ParametricGdtProcessOptions,
        Self::PropagationSensitivity|Self::JointSensitivity|Self::RouteSensitivity|Self::WorkflowSensitivity=>Job::ParametricJointSensitivity,
        Self::SensitivityContribution=>Job::ParametricContribution,
        Self::SensitivityFollowup|Self::WorkflowPropagation|Self::RevisionPropagation=>Job::ParametricPropagation,
        Self::SensitivityAllocation|Self::ContributionAllocation=>Job::ParametricAllocation,
        Self::SensitivityContinuousAllocation|Self::ContributionContinuousAllocation=>Job::ParametricContinuousAllocation,
        Self::AllocationAdvice=>Job::ParametricAllocationAdvice,
        Self::AllocationCompare|Self::ContinuousCompare=>Job::ParametricAllocationCompare,
        Self::AllocationReview=>Job::ParametricAllocationReview,
        Self::AllocationGdtPlan|Self::AllocationPatternPlan=>Job::ParametricGdtProcessPlan,
        Self::RouteAllocation=>Job::ParametricRouteAllocation,
        Self::WorkflowQuality|Self::PropagationQuality|Self::RevisionQuality=>Job::ParametricQuality,
        Self::WorkflowKnowledge|Self::PropagationKnowledge|Self::RiskKnowledge=>Job::ParametricKnowledge,
        Self::RiskRevision=>Job::ParametricScenarioEdit,
        Self::QualityRisk=>Job::ParametricRisk,Self::QualityUncertainty=>Job::ParametricProcessUncertainty,
        Self::QualityReplay|Self::RiskReplay|Self::UncertaintyReplay=>Job::ParametricReplay,
        Self::WorkflowReviewPacket=>Job::ParametricReviewPacket,Self::SemanticCapture=>Job::ParametricReviewRound,
    }}
    fn requires_same_semantic_model(self)->bool{matches!(self,Self::WorkflowReviewPacket|Self::SemanticCapture)}
    pub(crate) fn support_job(self)->Option<Job>{match self{
        Self::AllocationGdtPlan=>Some(Job::ParametricJointGdt),Self::AllocationPatternPlan=>Some(Job::ParametricJointPattern),_=>None,
    }}
    pub fn category(self)->&'static str{match self{
        Self::Joint|Self::CommonDatum|Self::Pattern|Self::WorkflowPropagation=> "Functional targets and GD&T",
        Self::WorkflowReviewPacket|Self::SemanticCapture=>"AI semantic review",
        Self::WorkflowKnowledge|Self::PropagationKnowledge|Self::RiskKnowledge|Self::RiskRevision|Self::RevisionPropagation|Self::RevisionQuality=>"Knowledge and engineering revision",
        Self::PropagationSensitivity|Self::JointSensitivity|Self::RouteSensitivity|Self::WorkflowSensitivity|Self::SensitivityContribution|Self::SensitivityFollowup=>"Sensitivity and follow-up",
        Self::SensitivityAllocation|Self::SensitivityContinuousAllocation|Self::ContributionAllocation|Self::ContributionContinuousAllocation|Self::AllocationAdvice|Self::AllocationCompare|Self::ContinuousCompare|Self::AllocationReview|Self::RouteAllocation=>"Dimensional process allocation",
        Self::WorkflowQuality|Self::PropagationQuality|Self::QualityRisk|Self::QualityUncertainty|Self::QualityReplay|Self::RiskReplay|Self::UncertaintyReplay=>"Quality, capability and replay",
        _=>"GD&T acquisition and route comparison",
    }}
    pub fn label(self)->&'static str{match self{
        Self::Joint=>"Define reviewed GD&T and same-case observations",Self::CommonDatum=>"Common datum qualification policy",
        Self::Pattern=>"Reviewed movable pattern policy",Self::Specification=>"Compare specification alternatives",Self::RouteSpecification=>"Compare specifications on observed route records",
        Self::IndividualProcess=>"Plan independent process records (individual zones)",Self::PatternProcess=>"Plan independent process records (with pattern)",
        Self::Intake=>"Join external route observations",Self::Evaluate=>"Evaluate observed process routes",
        Self::PropagationSensitivity|Self::JointSensitivity|Self::RouteSensitivity=>"Screen dimensional sensitivity (reviewed probe steps)",
        Self::SensitivityContribution=>"Compare dimensional contribution with external process records",
        Self::SensitivityFollowup=>"Re-solve explicitly reviewed dimensional offset cases (new propagation attachment)",
        Self::SensitivityAllocation|Self::ContributionAllocation=>"Allocate costed dimensional process levels",
        Self::SensitivityContinuousAllocation|Self::ContributionContinuousAllocation=>"Allocate processes within reviewed continuous cost curves",
        Self::AllocationAdvice=>"Explain baseline and recommended-context changes",
        Self::AllocationCompare|Self::ContinuousCompare=>"Compare selected evaluated process option against baseline",
        Self::AllocationReview=>"Review paired allocation and independent engineering bounds",
        Self::AllocationGdtPlan=>"Plan new GD&T acquisition from evaluated dimensional catalog",
        Self::AllocationPatternPlan=>"Plan new pattern acquisition from evaluated dimensional catalog",
        Self::RouteAllocation=>"Compare separately sourced dimensional process routes",
        Self::WorkflowPropagation=>"Propagate the reviewed AI-assisted manufacturing model",
        Self::WorkflowSensitivity=>"Screen reviewed AI-assisted dimensional model",
        Self::WorkflowQuality|Self::PropagationQuality=>"Evaluate supplied joint process records",
        Self::QualityRisk=>"Review model risk and separate measured capability",Self::QualityUncertainty=>"Compare independent process hypotheses",
        Self::QualityReplay|Self::RiskReplay|Self::UncertaintyReplay=>"Replay selected retained in-domain process trace",
        Self::WorkflowReviewPacket=>"Prepare another human semantic review queue (same model)",
        Self::SemanticCapture=>"Capture explicit human corrections or deferrals",
        Self::WorkflowKnowledge|Self::PropagationKnowledge|Self::RiskKnowledge=>"Query supplied rules on reviewed native faces",
        Self::RiskRevision=>"Prepare independently reviewed engineering model edits",
        Self::RevisionPropagation=>"Recalculate explicitly revised dimensional scenario",Self::RevisionQuality=>"Evaluate new process evidence on revised model",
    }}
}
#[derive(Clone,Debug,PartialEq,Eq,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Evidence{pub document_key:String,pub report_sha256:String,pub inputs:Vec<Stamp>,pub executable:Stamp}
#[derive(Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Handoff{
    pub schema_version:u32,pub stage:Stage,pub source:Evidence,
    /// Locked model/template is reproduced from the source report and request.
    pub locked:Value,
    /// Only fields here may be completed; no inferred limits or observations.
    pub editable:Value,
}
pub(crate) fn current(project:&Project,job:Job)->Result<&Report,String>{
    let r=project.report.iter().chain(project.report_history.iter()).find(|r|r.job==job)
        .ok_or("source calculation unavailable; rerun the preceding GD&T stage")?;
    if !project.report_is_current(r)?{return Err("source calculation is stale; rerun the preceding stage".into())}
    if r.payload["document_key"].as_str()!=Some(r.document_key.as_str()){return Err("source report revision mismatch".into())}
    Ok(r)
}
pub(crate) fn source_request(r:&Report)->Result<Value,String>{
    let input=r.inputs.get(3).ok_or("missing reviewed source request")?;
    if r.inputs.len()!=4||stamp(&input.path)?!=*input{return Err("source request changed".into())}
    let v=read_json(&input.path,MAX_JSON)?;
    if stamp(&input.path)?!=*input{return Err("source request changed while reading".into())}
    Ok(v)
}
fn required_payload(r:&Report,key:&str)->Result<Value,String>{
    r.payload.get(key).filter(|v|v.is_object()).cloned().ok_or_else(||format!("source report lacks {key}"))
}
fn parse<T:serde::de::DeserializeOwned>(v:&Value)->Result<T,String>{
    serde_json::from_value(v.clone()).map_err(|e|e.to_string())
}
pub fn available(project:&Project)->impl Iterator<Item=Stage>+'_{
    Stage::ALL.into_iter().filter(move |s|project.report.iter().chain(project.report_history.iter()).any(|r|r.job==s.source()&&(s!=&Stage::RouteSpecification||r.payload["analysis"]["kind"].as_str()==Some("individual")))&&s.support_job().map_or(true,|j|project.report.iter().chain(project.report_history.iter()).any(|r|r.job==j)))
}
fn specification_fields(analysis:Value)->Result<(Value,Value),String>{
    let a:joint::Request=parse(&analysis)?;
    let bounds:Vec<_>=a.checks.iter().map(|c|json!({"check_id":c.id,"allowed_base_mm":[null,null],"change_weight_per_mm":null,"source":""})).collect();
    let limits:Vec<_>=a.checks.iter().map(|c|json!({"check_id":c.id,"base_mm":null})).collect();
    Ok((json!({"analysis":analysis}),json!({"reviewer":"","policy_source":"","minimum_finite_pass_fraction":null,"maximum_unknown_fraction":null,
        "bounds":bounds,"candidates":[{"id":"","source":"","limits":limits}]})))
}
fn sensitivity_fields(model:Value)->Result<(Value,Value),String>{
    let m:prop::Scenario=parse(&model)?;
    let steps:Vec<_>=m.variables.iter().filter(|v|v.lower<0.0&&v.upper>0.0).map(|v|json!({"variable_id":v.id,"step":null})).collect();
    if steps.is_empty(){return Err("no variable has a symmetric nonzero in-domain probe; do not fabricate one-sided derivatives".into())}
    Ok((json!({"model":model}),json!({"steps":steps,"interactions":[],"slope_relative_tolerance":null,"slope_absolute_tolerance":null,"relative_screening_threshold":null})))
}
/// Exact model extraction; even a pattern route only supplies dimensional
/// witnesses, never an inferred derivative of an observed GD&T zone.
pub(crate) fn route_model(source:&Value)->Result<Value,String>{
    let _:routes::Request=parse(source)?;
    let a=&source["analysis"];
    let model=match a["kind"].as_str(){Some("individual")=>&a["request"]["model"],Some("pattern")=>&a["request"]["analysis"]["model"],_=>return Err("unsupported route analysis".into())};
    let _:prop::Scenario=parse(model)?;Ok(model.clone())
}
fn workflow_model(r:&Report)->Result<Value,String>{
    if r.inputs.len()!=5||r.payload["engineering_release_authorized"].as_bool()!=Some(false)||
        r.payload["review"]["document_key"].as_str()!=Some(r.document_key.as_str())||
        !r.payload["review"]["reviewer"].as_str().is_some_and(|s|!s.trim().is_empty())||
        !r.payload["review"]["model_id"].as_str().is_some_and(|s|!s.trim().is_empty())||
        !r.payload["review"]["training_data_id"].as_str().is_some_and(|s|!s.trim().is_empty()){
        return Err("source must be a current reviewed AI-assisted workflow with explicit model identity and engineering review".into())
    }
    let model=r.payload["review"]["propagation_scenario"].clone();
    let typed:prop::Scenario=parse(&model)?;
    if typed.assembly.document_key!=r.document_key{return Err("reviewed model document mismatch".into())}
    Ok(model)
}
pub fn prepare(project:&Project,stage:Stage)->Result<Handoff,String>{
    let r=current(project,stage.source())?;
    let (locked,editable)=match stage{
        Stage::Joint=>{
            let model=source_request(r)?;let typed:prop::Scenario=parse(&model)?;
            if typed.cases.is_empty(){return Err("joint analysis requires explicit manufacturing cases".into())}
            (json!({"model":model}),json!({"datum_systems":[],"checks":[],"observations":[]}))
        }
        Stage::PropagationSensitivity=>sensitivity_fields(source_request(r)?)?,
        Stage::WorkflowPropagation=>(workflow_model(r)?,json!({})),
        Stage::WorkflowReviewPacket=>super::semantic_handoff::packet_fields(project,r)?,
        Stage::WorkflowKnowledge=>super::knowledge_handoff::fields(workflow_model(r)?)?,
        Stage::PropagationKnowledge=>super::knowledge_handoff::fields(source_request(r)?)?,
        Stage::RiskKnowledge=>{let src=source_request(r)?;let _:risk::Request=parse(&src)?;super::knowledge_handoff::fields(src["quality"]["model"].clone())?},
        Stage::RiskRevision=>{
            let src=source_request(r)?;let _:risk::Request=parse(&src)?;
            (json!({"document_key":r.document_key,"model":src["quality"]["model"]}),json!({"parent_revision_id":"","revision_id":"","reviewer":"","source":"","edits":[]}))
        }
        Stage::RevisionPropagation|Stage::RevisionQuality=>{
            if r.payload["invalidate_old_solver_results"].as_bool()!=Some(true){return Err("source is not a completed engineering scenario revision".into())}
            let model=required_payload(r,"scenario")?;let typed:prop::Scenario=parse(&model)?;
            if typed.assembly.document_key!=r.document_key{return Err("revised model document mismatch".into())}
            if stage==Stage::RevisionPropagation{(model,json!({}))}else{super::quality_handoff::fields(model)?}
        }
        Stage::SemanticCapture=>super::semantic_handoff::capture_fields(project,r)?,
        Stage::WorkflowQuality=>super::quality_handoff::fields(workflow_model(r)?)?,
        Stage::PropagationQuality=>super::quality_handoff::fields(source_request(r)?)?,
        Stage::QualityRisk=>super::quality_handoff::risk_fields(source_request(r)?)?,
        Stage::QualityUncertainty=>super::quality_handoff::uncertainty_fields(source_request(r)?)?,
        Stage::QualityReplay=>super::quality_handoff::replay_fields(source_request(r)?,&r.payload,"quality")?,
        Stage::RiskReplay=>super::quality_handoff::replay_fields(source_request(r)?,&r.payload,"risk")?,
        Stage::UncertaintyReplay=>super::quality_handoff::replay_fields(source_request(r)?,&r.payload,"uncertainty")?,
        Stage::WorkflowSensitivity=>sensitivity_fields(workflow_model(r)?)?,
        Stage::JointSensitivity=>{let source=source_request(r)?;let _:joint::Request=parse(&source)?;sensitivity_fields(source["model"].clone())?},
        Stage::RouteSensitivity=>sensitivity_fields(route_model(&source_request(r)?)?)?,
        Stage::SensitivityAllocation|Stage::SensitivityContinuousAllocation=>{
            let source=source_request(r)?;let _:sensitivity::Request=parse(&source)?;
            super::allocation_handoff::fields(source["sensitivity"]["model"].clone(),None,stage==Stage::SensitivityContinuousAllocation)?
        }
        Stage::ContributionAllocation|Stage::ContributionContinuousAllocation=>{
            let source=source_request(r)?;let _:contribution::Request=parse(&source)?;
            super::allocation_handoff::fields(source["sensitivity"]["model"].clone(),Some(source["process"].clone()),stage==Stage::ContributionContinuousAllocation)?
        }
        Stage::RouteAllocation=>{
            let source=source_request(r)?;let _:sensitivity::Request=parse(&source)?;
            super::allocation_handoff::route_fields(source["sensitivity"]["model"].clone())?
        }
        Stage::AllocationAdvice=>(source_request(r)?,json!({})),
        Stage::AllocationCompare|Stage::ContinuousCompare=>super::allocation_handoff::comparison_fields(source_request(r)?,r,stage==Stage::ContinuousCompare)?,
        Stage::AllocationReview=>super::allocation_handoff::review_fields(source_request(r)?)?,
        Stage::AllocationGdtPlan|Stage::AllocationPatternPlan=>super::allocation_handoff::gdt_plan_fields(project,r,source_request(r)?,stage.support_job().ok_or("missing GD&T support job")?)?,
        Stage::SensitivityFollowup=>{
            let source=source_request(r)?;let a:sensitivity::Request=parse(&source)?;
            let variables:Vec<_>=a.sensitivity.model.variables.iter().map(|_|Value::Null).collect();
            // Old cases are locked into the source model, never silently
            // reclassified as independent validation or measured observations.
            (json!({"model":source["sensitivity"]["model"]}),json!({"cases":[{"id":"","values":variables}]}))
        }
        Stage::SensitivityContribution=>{
            let source=source_request(r)?;let _:sensitivity::Request=parse(&source)?;
            (json!({"sensitivity":source["sensitivity"]}),json!({"process":null,"minimum_in_box_records":null,"maximum_outside_fraction":null,"local_linearization_evidence":""}))
        }
        Stage::RouteSpecification=>{
            let source=source_request(r)?;
            let typed:routes::Request=parse(&source)?;
            if !matches!(typed.analysis,routes::Analysis::Individual{..}){return Err("route specification comparison supports individual zones only, not mutable pattern groups".into())}
            specification_fields(source["analysis"]["request"].clone())?
        }
        Stage::CommonDatum|Stage::Pattern|Stage::Specification|Stage::IndividualProcess|Stage::PatternProcess=>{
            let mut analysis=source_request(r)?;
            if stage==Stage::PatternProcess{let _:pattern::Request=parse(&analysis)?;}else{let _:joint::Request=parse(&analysis)?;}
            match stage{
                Stage::CommonDatum=>{
                    let mut by_datum:BTreeMap<String,Vec<String>>=BTreeMap::new();
                    let a:joint::Request=parse(&analysis)?;
                    for c in a.checks{by_datum.entry(c.datum_system_id).or_default().push(c.id);}
                    let candidates:Vec<_>=by_datum.into_iter().map(|(id,ids)|json!({"id":format!("group-{id}"),"check_ids":ids,"common_datum_system_id":id,
                        "include_dimensional_limits":null,"minimum_pass_fraction":null,"maximum_unknown_fraction":null,"source":""})).collect();
                    (json!({"analysis":analysis}),json!({"reviewer":"","groups":candidates}))
                }
                Stage::Pattern=>(json!({"analysis":analysis}),json!({"patterns":[]})),
                Stage::Specification=>specification_fields(analysis)?,
                Stage::IndividualProcess|Stage::PatternProcess=>{
                    // Explicitly new independent process records; never reuse or rescale old observations.
                    let j=if stage==Stage::PatternProcess{&mut analysis["analysis"]}else{&mut analysis};
                    j["model"]["cases"]=json!([]);j["model"]["continuation"]=json!(false);j["observations"]=json!([]);
                    let kind=if stage==Stage::PatternProcess{"pattern"}else{"individual"};
                    (json!({"analysis":{"kind":kind,"request":analysis}}),json!({"process":null,"catalogs":[],"candidates":[],"baseline_route_id":"",
                        "planner":"","planning_evidence":"","cost_unit":"","lot_size":null,"objective":null,
                        "minimum_joint_pass_fraction":null,"maximum_unknown_fraction":null,"targets":[],"maximum_records_per_candidate":null}))
                }
                _=>return Err("unsupported GD&T transition".into()),
            }
        }
        Stage::Intake=>(json!({"template":required_payload(r,"evaluation_template")?}),json!({"reviewer":"","comparability_evidence":"","batches":[]})),
        Stage::Evaluate=>(required_payload(r,"evaluation_request")?,json!({})),
    };
    let source=Evidence{document_key:r.document_key.clone(),report_sha256:report_hash(r)?,inputs:r.inputs.clone(),executable:r.executable.clone()};
    if !project.report_is_current(r)?{return Err("source changed while preparing handoff".into())}
    Ok(Handoff{schema_version:1,stage,source,locked,editable})
}
/// Reload authoritative inputs. An edited locked model, template or report
/// identity is rejected even if the edited envelope is otherwise valid JSON.
pub fn compile(project:&Project,draft:&Handoff)->Result<Value,String>{
    let expected=prepare(project,draft.stage)?;
    if draft.schema_version!=1||draft.source!=expected.source||draft.locked!=expected.locked{
        return Err("stale or modified locked GD&T handoff; export again".into())
    }
    let mut request=expected.locked.as_object().cloned().ok_or("invalid locked request")?;
    let editable=draft.editable.as_object().ok_or("editable fields must be an object")?;
    let keys=expected.editable.as_object().ok_or("invalid editable contract")?;
    if editable.len()!=keys.len()||editable.keys().any(|k|!keys.contains_key(k)||request.contains_key(k)){
        return Err("editable request fields do not match the handoff contract".into())
    }
    for (k,v) in editable{request.insert(k.clone(),v.clone());}
    let request=if matches!(draft.stage,Stage::PropagationSensitivity|Stage::JointSensitivity|Stage::RouteSensitivity|Stage::WorkflowSensitivity){
        let threshold=request.remove("relative_screening_threshold").ok_or("missing sensitivity screening threshold")?;
        json!({"sensitivity":Value::Object(request),"relative_screening_threshold":threshold})
    }else if draft.stage==Stage::SensitivityFollowup{
        let mut model=request.remove("model").ok_or("missing fixed propagation model")?;
        let original:prop::Scenario=parse(&model)?;
        let cases=request.remove("cases").ok_or("missing new offset cases")?;
        let typed:Vec<prop::Case>=parse(&cases)?;
        let mut ids=std::collections::BTreeSet::new();
        if !(1..=128).contains(&typed.len()){return Err("provide 1–128 explicit independently reviewed offset vectors".into())}
        for c in &typed{
            if c.id.trim().is_empty()||c.id=="nominal"||!ids.insert(c.id.as_str())||
                original.cases.iter().any(|old|old.id==c.id)||c.values.len()!=original.variables.len()||
                c.values.iter().zip(&original.variables).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){
                return Err("new cases require fresh unique IDs and finite signed vectors in the locked variable order and bounds".into())
            }
        }
        model["cases"]=cases;model["continuation"]=json!(false);model
    }else if matches!(draft.stage,Stage::AllocationCompare|Stage::ContinuousCompare){super::allocation_handoff::compile_comparison(Value::Object(request))?}
    else if matches!(draft.stage,Stage::AllocationGdtPlan|Stage::AllocationPatternPlan){super::allocation_handoff::compile_gdt_plan(Value::Object(request))?}
    else if draft.stage==Stage::QualityUncertainty{super::quality_handoff::compile_uncertainty(Value::Object(request))?}
    else if matches!(draft.stage,Stage::QualityReplay|Stage::RiskReplay|Stage::UncertaintyReplay){super::quality_handoff::compile_replay(Value::Object(request))?}
    else if draft.stage==Stage::SemanticCapture{super::semantic_handoff::compile_capture(Value::Object(request))?}
    else if matches!(draft.stage,Stage::WorkflowKnowledge|Stage::PropagationKnowledge|Stage::RiskKnowledge){super::knowledge_handoff::compile(Value::Object(request))?}
    else{Value::Object(request)};
    // Only schema validation here; the original CLI remains the numerical and
    // engineering validation authority, including case and face identities.
    match draft.stage{
        Stage::Joint=>{let _:joint::Request=parse(&request)?;}
        Stage::CommonDatum=>{let _:groups::Request=parse(&request)?;}
        Stage::Pattern=>{let _:pattern::Request=parse(&request)?;}
        Stage::Specification|Stage::RouteSpecification=>{let _:specs::Request=parse(&request)?;}
        Stage::IndividualProcess|Stage::PatternProcess=>{let _:plan::Request=parse(&request)?;}
        Stage::Intake=>{let _:intake::Request=parse(&request)?;}
        Stage::Evaluate=>{let _:routes::Request=parse(&request)?;}
        Stage::PropagationSensitivity|Stage::JointSensitivity|Stage::RouteSensitivity|Stage::WorkflowSensitivity=>{let _:sensitivity::Request=parse(&request)?;}
        Stage::SensitivityContribution=>{let _:contribution::Request=parse(&request)?;}
        Stage::SensitivityFollowup|Stage::WorkflowPropagation|Stage::RevisionPropagation=>{let _:prop::Scenario=parse(&request)?;}
        Stage::SensitivityAllocation|Stage::ContributionAllocation|Stage::AllocationAdvice=>{let _:allocation::Request=parse(&request)?;}
        Stage::SensitivityContinuousAllocation|Stage::ContributionContinuousAllocation=>{let _:continuous::Request=parse(&request)?;}
        Stage::AllocationCompare|Stage::ContinuousCompare=>{let _:compare::Request=parse(&request)?;}
        Stage::AllocationReview=>{let _:allocation_review::Request=parse(&request)?;}
        Stage::AllocationGdtPlan|Stage::AllocationPatternPlan=>{let _:plan::Request=parse(&request)?;}
        Stage::RouteAllocation=>{let _:route_allocation::Request=parse(&request)?;}
        Stage::WorkflowQuality|Stage::PropagationQuality|Stage::RevisionQuality=>{let _:quality::Scenario=parse(&request)?;}
        Stage::QualityRisk=>{let _:risk::Request=parse(&request)?;}
        Stage::QualityUncertainty=>{let _:uncertainty::Request=parse(&request)?;}
        Stage::QualityReplay|Stage::RiskReplay|Stage::UncertaintyReplay=>{let _:replay::Request=parse(&request)?;}
        Stage::WorkflowReviewPacket=>{let _:round::Prepare=parse(&request)?;}
        Stage::SemanticCapture=>{let _:round::Capture=parse(&request)?;}
        Stage::WorkflowKnowledge|Stage::PropagationKnowledge|Stage::RiskKnowledge=>{let _:knowledge::Request=parse(&request)?;}
        Stage::RiskRevision=>{let _:revision::Request=parse(&request)?;}
    }
    Ok(request)
}
pub fn read(path:&Path)->Result<(Handoff,Stamp),String>{
    let before=stamp(path)?;let draft=read_json(path,MAX_JSON)?;
    if stamp(path)?!=before{return Err("handoff changed while reading".into())}
    Ok((draft,before))
}

#[derive(Debug)]
pub struct Completed{pub job:Job,pub paths:Vec<std::path::PathBuf>,pub directory:std::path::PathBuf,pub report:Report}
/// Explicitly invoked by the operator. Archives the exact completed handoff,
/// canonical solver request and calculation evidence without replacing any
/// prior request. No decision, specification or manufacturing route is released.
pub fn calculate(project:&Project,path:&Path,parent:&Path)->Result<Completed,String>{
    let (draft,external)=read(path)?;
    let request=compile(project,&draft)?;
    let source_report=current(project,draft.stage.source())?;
    let source_input=source_report.inputs.get(3).ok_or("missing source request")?;
    if source_input.bytes>MAX_JSON{return Err("source request exceeds handoff archive budget".into())}
    let directory=parent.join(format!("gdt-handoff-{}",super::nonce()));
    std::fs::create_dir(&directory).map_err(|e|format!("create handoff archive: {e}"))?;
    let request_path=directory.join("request.json");
    let support_archive=if let Some(job)=draft.stage.support_job(){
        let support=current(project,job)?;let original=support.inputs.get(3).ok_or("missing support request")?;
        if original.bytes>MAX_JSON{return Err("support request exceeds archive budget".into())}
        let report_path=directory.join("support-report.json");let input_path=directory.join("support-request.json");
        super::write_json(&report_path,support)?;std::fs::copy(&original.path,&input_path).map_err(|e|e.to_string())?;
        let copied=stamp(&input_path)?;let report_file=stamp(&report_path)?;
        if copied.sha256!=original.sha256||copied.bytes!=original.bytes||stamp(&original.path)?!=*original{
            return Err("GD&T support source changed while archiving".into())
        }
        Some(json!({"job":job,"report":report_file,"request":copied,"evidence":draft.locked["support_evidence"]}))
    }else{None};
    let source_report_path=directory.join("source-report.json");
    let source_request_path=directory.join("source-request.json");
    super::write_json(&source_report_path,source_report)?;
    std::fs::copy(&source_input.path,&source_request_path).map_err(|e|format!("archive source request: {e}"))?;
    let source_copy=stamp(&source_request_path)?;
    let source_report_copy=stamp(&source_report_path)?;
    if source_copy.sha256!=source_input.sha256||source_copy.bytes!=source_input.bytes||stamp(&source_input.path)?!=*source_input{
        return Err("source request changed while archiving".into())
    }
    // Archive every additional stamped source input (e.g. a trained semantic
    // model). This is content provenance, not a new AI prediction or release.
    let mut auxiliary=Vec::new();
    for (i,original) in source_report.inputs.iter().enumerate().skip(4){
        if original.bytes>MAX_JSON{return Err("auxiliary source input exceeds archive budget".into())}
        let name=format!("source-input-{i}.json");let path=directory.join(&name);
        std::fs::copy(&original.path,&path).map_err(|e|e.to_string())?;
        let copied=stamp(&path)?;
        if copied.sha256!=original.sha256||copied.bytes!=original.bytes||stamp(&original.path)?!=*original{
            return Err("auxiliary input changed while archiving".into())
        }
        auxiliary.push(json!({"index":i,"original":original,"archived":copied}));
    }
    super::write_json(&directory.join("reviewed-handoff.json"),&draft)?;
    super::write_json(&request_path,&request)?;
    let request_stamp=stamp(&request_path)?;
    let archive_stamp=stamp(&directory.join("reviewed-handoff.json"))?;
    let job=draft.stage.destination();
    let mut next=project.clone();
    let mut paths=vec![request_path.clone()];
    if draft.stage.requires_same_semantic_model(){
        if auxiliary.len()!=1{return Err("semantic review requires exactly one locked semantic model input".into())}
        paths.push(directory.join("source-input-4.json"));
    }
    if paths.len()!=job.roles().len(){return Err("handoff destination input role mismatch".into())}
    next.jobs.insert(job,paths.clone());
    next.casebook.active=None;
    let report=super::run(&next,job)?;
    if stamp(path)?!=external||compile(project,&draft)?!=request||report.inputs.get(3)!=Some(&request_stamp)||
        read_json::<Value>(&request_path,MAX_JSON)?!=request||stamp(&directory.join("reviewed-handoff.json"))?!=archive_stamp{
        return Err("reviewed handoff or source inputs changed during calculation; result not attached".into())
    }
    if draft.stage.requires_same_semantic_model(){
        let expected:Stamp=parse(&auxiliary[0]["archived"])?;
        if report.inputs.get(4)!=Some(&expected){return Err("destination semantic model bytes changed".into())}
    }
    let audit=json!({"schema_version":1,"stage":draft.stage,"source":draft.source,
        "external_handoff_input":external,"archived_handoff":archive_stamp,
        "archived_source_report":source_report_copy,"archived_source_request":source_copy,
        "support_archive":support_archive,"auxiliary_source_inputs":auxiliary,
        "request":request_stamp,"output_report_sha256":report_hash(&report)?,
        "decision_status":"calculation_only_not_engineering_release"});
    super::write_json(&directory.join("report.json"),&report)?;
    super::write_json(&directory.join("provenance.json"),&audit)?;
    if !next.report_is_current(&report)?||stamp(&source_report_path)?!=source_report_copy||stamp(&source_request_path)?!=source_copy{return Err("calculation inputs changed before attachment".into())}
    if let Some(a)=&support_archive{
        let rf:Stamp=parse(&a["report"])?;let rq:Stamp=parse(&a["request"])?;
        if stamp(&rf.path)?!=rf||stamp(&rq.path)?!=rq{return Err("support archive changed before attachment".into())}
    }
    for a in &auxiliary{let rf:Stamp=parse(&a["archived"])?;if stamp(&rf.path)?!=rf{return Err("auxiliary source archive changed before attachment".into())}}
    Ok(Completed{job,paths,directory,report})
}
/// Export acquisition instructions, not fabricated observations. The receiving
/// metrology/simulation adapter must provide its own evidence and observations.
pub fn acquisition_packet(project:&Project)->Result<Value,String>{
    let r=current(project,Job::ParametricGdtProcessPlan)?;
    let template=required_payload(r,"evaluation_template")?;
    let routes=template["routes"].as_array().ok_or("missing planned routes")?;
    let records=r.payload["observation_requests"].as_array().ok_or("missing acquisition requests")?;
    let order=r.payload["variable_order"].as_array().ok_or("missing solver variable order")?;
    let analysis=&template["analysis"];
    let joint=match analysis["kind"].as_str(){Some("individual")=>&analysis["request"],Some("pattern")=>&analysis["request"]["analysis"],_=>return Err("unsupported acquisition analysis".into())};
    let variables=joint["model"]["variables"].as_array().ok_or("missing variable definitions and units")?;
    if variables.len()!=order.len()||variables.iter().zip(order).any(|(v,id)|v.get("id")!=Some(id)){return Err("acquisition variable order mismatch".into())}
    let mut by_case=BTreeMap::new();
    for record in records{
        let id=record["case_id"].as_str().ok_or("missing planned case identity")?;
        if by_case.insert(id,record).is_some(){return Err("duplicate acquisition case".into())}
    }
    let mut packets=Vec::new();
    for route in routes{
        let id=route["id"].as_str().ok_or("missing planned route identity")?;
        let ids=route["case_ids"].as_array().ok_or("missing route membership")?;
        let mut cases=Vec::new();
        for case in ids{
            let case_id=case.as_str().ok_or("invalid planned case identity")?;
            cases.push(by_case.remove(case_id).ok_or("missing or repeated route acquisition case")?);
        }
        packets.push(json!({"route_id":id,"acquisition_source_required":true,"cases":cases}));
    }
    if !by_case.is_empty()||!project.report_is_current(r)?{return Err("unassigned planned cases or stale plan".into())}
    Ok(json!({"schema_version":1,"document_key":r.document_key,"plan_report_sha256":report_hash(r)?,
        "variable_order":order,"variable_definitions":variables,"observation_length_unit":"mm","routes":packets,
        "scope":"acquisition_instructions_only_no_measurements_or_predictions",
        "return_contract":"Complete the source-locked intake handoff editable.batches using exact route and case IDs, signed variable vectors and external evidence."}))
}

fn archived_stamp(directory:&Path,manifest:&Value,key:&str,name:&str)->Result<Stamp,String>{
    let expected:Stamp=parse(manifest.get(key).ok_or_else(||format!("missing {key}"))?)?;
    let actual=stamp(&directory.join(name))?;
    // Allow relocation of the evidence folder, but never mismatched content.
    if actual.sha256!=expected.sha256||actual.bytes!=expected.bytes{return Err(format!("{name} digest mismatch"))}
    Ok(actual)
}
/// Verify content identity of archived evidence; not a signature, third-party
/// attestation, or approval. A standalone expert request is not a handoff.
pub fn archive_evidence(report:&Report)->Value{
    let outcome=(||->Result<Option<Value>,String>{
        let Some(input)=report.inputs.get(3)else{return Ok(None)};
        if input.path.file_name().and_then(|x|x.to_str())!=Some("request.json"){return Ok(None)}
        let Some(directory)=input.path.parent()else{return Ok(None)};
        let manifest_path=directory.join("provenance.json");
        if !manifest_path.is_file(){return Ok(None)}
        let manifest:Value=read_json(&manifest_path,MAX_JSON)?;
        if manifest["schema_version"].as_u64()!=Some(1)||manifest["output_report_sha256"].as_str()!=Some(report_hash(report)?.as_str()){
            return Err("archive manifest does not identify this report".into())
        }
        let stage:Stage=parse(&manifest["stage"])?;
        if stage.destination()!=report.job{return Err("archive destination mismatch".into())}
        let request=archived_stamp(directory,&manifest,"request","request.json")?;
        if request.sha256!=input.sha256||request.bytes!=input.bytes{return Err("archive request does not match calculation input".into())}
        let handoff=archived_stamp(directory,&manifest,"archived_handoff","reviewed-handoff.json")?;
        let draft:Handoff=read_json(&handoff.path,MAX_JSON)?;
        let saved_source:Evidence=parse(&manifest["source"])?;
        if draft.schema_version!=1||draft.stage!=stage||draft.source!=saved_source||saved_source.document_key!=report.document_key{
            return Err("archived handoff source identity mismatch".into())
        }
        let stored:Report=read_json(&directory.join("report.json"),MAX_JSON)?;
        if report_hash(&stored)?!=report_hash(report)?{return Err("archived calculation report mismatch".into())}
        // Older archives retain the source digest but not the full source
        // snapshots. Distinguish that explicitly in exported evidence.
        let complete=manifest.get("archived_source_report").is_some()&&manifest.get("archived_source_request").is_some();
        if complete{
            let source_file=archived_stamp(directory,&manifest,"archived_source_report","source-report.json")?;
            let source_request=archived_stamp(directory,&manifest,"archived_source_request","source-request.json")?;
            let source:Report=read_json(&source_file.path,MAX_JSON)?;
            let origin=source.inputs.get(3).ok_or("archived source report lacks request")?;
            if source.job!=stage.source()||report_hash(&source)?!=saved_source.report_sha256||
                source.document_key!=saved_source.document_key||source.inputs!=saved_source.inputs||source.executable!=saved_source.executable||
                origin.sha256!=source_request.sha256||origin.bytes!=source_request.bytes{
                return Err("archived original source calculation or request mismatch".into())
            }
            if stamp(&source_file.path)?!=source_file||stamp(&source_request.path)?!=source_request{return Err("source snapshot changed while reading".into())}
        }
        // Multiple original inputs are part of the source report hash. Ensure
        // each auxiliary snapshot is present and content-identical.
        let mut auxiliary_count=0usize;
        if saved_source.inputs.len()>4{
            let list=manifest["auxiliary_source_inputs"].as_array().ok_or("missing auxiliary source input archive")?;
            if list.len()!=saved_source.inputs.len()-4{return Err("auxiliary archive inventory mismatch".into())}
            for (i,(a,original)) in list.iter().zip(saved_source.inputs.iter().skip(4)).enumerate(){
                let index=i+4;let expected:Stamp=parse(&a["original"])?;
                let copied=archived_stamp(directory,a,"archived",&format!("source-input-{index}.json"))?;
                if a["index"].as_u64()!=Some(index as u64)||&expected!=original||copied.sha256!=original.sha256||copied.bytes!=original.bytes{
                    return Err("auxiliary source input content mismatch".into())
                }
                if stage.requires_same_semantic_model(){let used=report.inputs.get(index).ok_or("missing destination model input")?;
                    if used.sha256!=copied.sha256||used.bytes!=copied.bytes{return Err("destination semantic model identity mismatch".into())}}
                auxiliary_count+=1;
            }
        }
        if stage.requires_same_semantic_model()&&auxiliary_count!=1{return Err("missing exact semantic model snapshot".into())}
        let supporting=if let Some(job)=stage.support_job(){
            let a=&manifest["support_archive"];
            let expected:Evidence=parse(&draft.locked["support_evidence"])?;
            let stated:Evidence=parse(&a["evidence"])?;
            let stated_job:Job=parse(&a["job"])?;
            let rf=archived_stamp(directory,a,"report","support-report.json")?;
            let rq=archived_stamp(directory,a,"request","support-request.json")?;
            let r:Report=read_json(&rf.path,MAX_JSON)?;
            let original=r.inputs.get(3).ok_or("support report lacks request")?;
            if stated_job!=job||r.job!=job||expected!=stated||r.document_key!=expected.document_key||
                r.inputs!=expected.inputs||r.executable!=expected.executable||report_hash(&r)?!=expected.report_sha256||
                rq.sha256!=original.sha256||rq.bytes!=original.bytes||expected.document_key!=saved_source.document_key||
                expected.inputs.get(..3)!=saved_source.inputs.get(..3)||expected.executable!=saved_source.executable||
                stamp(&rf.path)?!=rf||stamp(&rq.path)?!=rq{return Err("archived support calculation does not match locked evidence".into())}
            Some(expected)
        }else{None};
        if stamp(&request.path)?!=request||stamp(&handoff.path)?!=handoff{return Err("archive inputs changed while reading".into())}
        Ok(Some(json!({"job":report.job,"stage":stage,"directory":directory,
            "status":if complete{"source_and_result_content_matched"}else{"result_matched_source_digest_only"},
            "source":saved_source,"support_source":supporting,"verified_auxiliary_source_inputs":auxiliary_count,"output_report_sha256":report_hash(report)?,"engineering_approval":false})))
    })();
    match outcome{
        Ok(Some(v))=>v,Ok(None)=>json!({"job":report.job,"status":"no_handoff_archive"}),
        Err(e)=>json!({"job":report.job,"status":"handoff_archive_unverified","diagnostic":e}),
    }
}
