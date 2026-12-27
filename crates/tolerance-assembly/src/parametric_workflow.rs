//! Explicit no-PMI workflow: generated draft, engineering review, native
//! functional target assembly and one selected existing numeric stage.
//! No implicit tolerances, process law, manufacturing release or CAD writeback.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_model_draft as draft,parametric_model_review as review,parametric_semantic as ai,
    parametric_measurement as measure,parametric_propagation as prop,parametric_chain_graph as graph,
    parametric_pose as pose,parametric_quality as quality};
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Stage{
    Prepare,
    Nominal,
    ExplicitCases,
    ProcessQuality{process:quality::ProcessInput,nominal_warm_start:bool,max_trace_records:usize},
}
impl Stage{
    fn name(&self)->&'static str{match self{
        Self::Prepare=>"prepare",Self::Nominal=>"nominal",Self::ExplicitCases=>"explicit_cases",
        Self::ProcessQuality{..}=>"process_quality",
    }}
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub workflow_id:String,pub draft:draft::Request,pub review:review::Review,
    /// Optional additional exact functional witnesses; all must carry
    /// independent engineering evidence and limits to enter the scenario.
    pub additional_targets:Vec<measure::Target>,
    pub include_structural_graph:bool,pub stage:Stage,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub workflow_id:String,pub basis:&'static str,pub status:&'static str,
    pub added_measurement_ids:Vec<String>,pub native_targets:Option<measure::Report>,
    pub review:review::Report,pub structural_graph:Option<graph::Report>,
    pub nominal_pose:Option<pose::Report>,pub nominal_manufacturing_case:Option<prop::CaseReport>,
    pub explicit_cases:Option<prop::Report>,pub process_quality:Option<quality::Report>,
    pub cad_or_pmi_modified:bool,pub engineering_release_authorized:bool,
    pub requested_stage:&'static str,pub executed_stage:Option<&'static str>,
    pub analysis_blocked_reason:Option<&'static str>,pub structural_graph_location:&'static str,
}
pub fn evaluate(exchange:&Exchange,mut r:Request,m:&ai::Model)->Result<Report,String>{
    if r.workflow_id.trim().is_empty()||r.review.document_key!=exchange.document_key||
        r.review.model_id!=m.model_id||r.review.training_data_id!=m.training_data_id||r.review.reviewer.trim().is_empty()||
        r.additional_targets.len()>32{return Err("invalid workflow identity or native target budget".into())}
    let mut added_measurement_ids=Vec::new();
    let native_targets=if !r.additional_targets.is_empty(){
        let manufacturing=r.review.manufacturing.as_mut().ok_or("additional targets require explicitly reviewed manufacturing model")?;
        let request=measure::Request{document_key:exchange.document_key.clone(),reviewer:Some(r.review.reviewer.clone()),
            targets:r.additional_targets,reviewed_assembly:None,max_paths_per_target:1,max_path_length:1,max_graph_visits_per_target:1};
        let report=measure::build(exchange,&request)?;
        let mut ids:BTreeSet<_>=manufacturing.measurements.iter().map(|m|m.id.clone()).collect();
        for t in &report.targets{
            let m=t.measurement.as_ref().ok_or("additional target requires explicit reviewed limits, functional source and native evidence")?;
            if !ids.insert(m.id.clone()){return Err("duplicate additional functional measurement".into())}
            manufacturing.measurements.push(m.clone());
            added_measurement_ids.push(m.id.clone());
        }
        Some(report)
    }else{None};
    // Regenerate AI draft and revalidate engineering selections with the
    // existing approval boundary. This function never auto-promotes a role.
    let mut approved=review::approve(exchange,&r.draft,m,&r.review)?;
    // Review already generated the validated structural audit. Keep one
    // authoritative copy, preserving the workflow-level output when requested.
    let structural_graph=if r.include_structural_graph{approved.structural_audit.take()}else{None};
    let structural_graph_location=if structural_graph.is_some(){"workflow.structural_graph"}
        else if approved.structural_audit.is_some(){"review.structural_audit"}else{"unavailable_pose_only"};
    let model=approved.propagation_scenario.as_ref();
    let requested_stage=r.stage.name();
    let blocked=approved.requires_scalar_conflict_resolution_before_use&&requested_stage!="prepare";
    let analysis_blocked_reason=blocked.then_some("reviewed_scalar_conflicts_require_resolution");
    let executed_stage=if blocked{None}else{Some(requested_stage)};
    let mut nominal_pose=None;let mut nominal_manufacturing_case=None;
    let mut explicit_cases=None;let mut process_quality=None;
    let status=if blocked{"numeric_stage_blocked_scalar_conflicts_require_resolution"}else{match r.stage{
        Stage::Prepare=>if approved.requires_scalar_conflict_resolution_before_use{"reviewed_inputs_prepared_scalar_conflicts_require_resolution"}else{"reviewed_inputs_prepared_not_solved"},
        Stage::Nominal=>{
            if let Some(s)=model{
                let prepared=prop::Model::new(exchange,s,1)?;
                let q=prepared.solve("nominal".into(),vec![0.0;s.variables.len()],None,None)?;
                let ok=q.measurements.is_some();nominal_manufacturing_case=Some(q);
                if ok{"nominal_local_measurements_observed"}else{"nominal_local_measurement_unresolved"}
            }else{
                let q=pose::evaluate(exchange,&approved.pose_scenario)?;
                let ok=q.locally_satisfied;nominal_pose=Some(q);
                if ok{"nominal_local_correspondences_satisfied"}else{"nominal_local_pose_unresolved"}
            }
        }
        Stage::ExplicitCases=>{
            let s=model.ok_or("case propagation requires reviewed manufacturing scenario")?;
            let q=prop::evaluate(exchange,s)?;
            let status=if s.cases.is_empty(){"explicit_cases_empty_nominal_only"}else if q.unresolved_cases>0{"explicit_cases_evaluated_with_unknowns"}else{"explicit_cases_locally_evaluated"};
            explicit_cases=Some(q);status
        }
        Stage::ProcessQuality{process,nominal_warm_start,max_trace_records}=>{
            let s=model.ok_or("quality stage requires reviewed manufacturing scenario")?;
            if !s.cases.is_empty(){return Err("quality workflow requires empty explicit case inventory; use explicit case stage separately".into())}
            let q=quality::evaluate_parts(exchange,s,&process,nominal_warm_start,max_trace_records)?;
            let status=if q.out_of_box+q.unresolved_in_box>0{"process_records_evaluated_with_unknowns"}else{"process_records_locally_evaluated"};
            process_quality=Some(q);status
        }
    }};
    Ok(Report{document_key:exchange.document_key.clone(),workflow_id:r.workflow_id,basis:"One explicit reviewed workflow. AI candidate search is regenerated at review, additional functional dimensions use exact native witnesses and independent engineering limits, and selected analysis delegates to existing numerical kernels. Structural connectivity is not numerical influence; local solve or sample success is not production release. Reviewed scalar conflicts block this workflow's numerical stage while preserving review and correction evidence; absence of detected conflicts is not feasibility certification.",
        status,added_measurement_ids,native_targets,review:approved,structural_graph,nominal_pose,nominal_manufacturing_case,explicit_cases,process_quality,
        cad_or_pmi_modified:false,engineering_release_authorized:false,requested_stage,executed_stage,analysis_blocked_reason,structural_graph_location})
}
