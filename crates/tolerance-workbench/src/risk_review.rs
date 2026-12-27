//! Engineering review context, not a new risk or knowledge engine. Exact
//! native witness identities connect existing evidence without implying that
//! a standard's feature size is a functional dimension's allowable limit.
use super::{gdt_handoff,report_hash,Job,Project,Report};
use serde_json::{json,Value};
use std::collections::BTreeSet;
use tolerance_assembly::parametric_risk as risk;
use tolerance_drafton_bridge::exchange::FaceKey;
fn identity(r:&Report)->Result<Value,String>{
    Ok(json!({"job":r.job,"document_key":r.document_key,"report_sha256":report_hash(r)?,"inputs":r.inputs,"executable":r.executable}))
}
fn compatible(a:&Report,b:&Report)->bool{
    a.document_key==b.document_key&&a.executable==b.executable&&a.inputs.get(..3)==b.inputs.get(..3)
}
fn optional_report(project:&Project,source:&Report,job:Job)->Result<Option<Report>,String>{
    if let Ok(r)=gdt_handoff::current(project,job){
        if compatible(source,r){return Ok(Some(r.clone()))}
    }
    Ok(None)
}
#[derive(serde::Deserialize)]
struct Suggestion{face:FaceKey,occt_tshape_id:u64,id:String}
fn normalized(mut model:Value)->Value{
    if model.is_object(){model["cases"]=json!([]);model["continuation"]=json!(false);}
    model
}
pub fn available(project:&Project)->bool{
    project.report.iter().chain(project.report_history.iter()).any(|r|r.job==Job::ParametricRisk)
}
pub fn build(project:&Project)->Result<Value,String>{
    let source=gdt_handoff::current(project,Job::ParametricRisk)?;
    let request=gdt_handoff::source_request(source)?;
    let typed:risk::Request=serde_json::from_value(request.clone()).map_err(|e|e.to_string())?;
    let model=&typed.quality.model;
    let rows=source.payload["targets"].as_array().ok_or("missing risk target inventory")?;
    if rows.len()!=model.measurements.len(){return Err("risk target inventory mismatch".into())}
    let knowledge=optional_report(project,source,Job::ParametricKnowledge)?;
    let workflow=optional_report(project,source,Job::ParametricWorkflow)?;
    let feedback=optional_report(project,source,Job::ParametricReviewRound)?;
    let mut suggestions=Vec::new();
    if let Some(k)=&knowledge{
        let values=k.payload["suggestions"].as_array().ok_or("missing knowledge suggestions")?;
        let mut seen=BTreeSet::new();
        for v in values{
            let s:Suggestion=serde_json::from_value(v.clone()).map_err(|e|e.to_string())?;
            if !seen.insert(s.id.clone())||v["requires_engineering_confirmation"].as_bool()!=Some(true){
                return Err("invalid unreviewed knowledge suggestion".into())
            }
            suggestions.push((s,v));
        }
    }
    let mut targets=Vec::new();let mut all=BTreeSet::new();
    for row in rows{
        let id=row["measurement_id"].as_str().ok_or("missing risk target identity")?;
        if !all.insert(id){return Err("duplicate risk target".into())}
        let m=model.measurements.iter().find(|m|m.id==id).ok_or("risk target outside reviewed model")?;
        if row["limits_mm"]!=json!(m.limits_mm){return Err("risk target limits mismatch".into())}
        let witnesses=[(&m.a.face,m.a.occt_tshape_id),(&m.b.face,m.b.occt_tshape_id)];
        let matched:Vec<_>=suggestions.iter().filter(|(s,_)|witnesses.iter().any(|(f,id)|**f==s.face&&*id==s.occt_tshape_id))
            .map(|(_,v)|(*v).clone()).collect();
        let bindings:Vec<_>=model.bindings.iter().filter(|b|witnesses.iter().any(|(f,id)|**f==b.face&&*id==b.occt_tshape_id))
            .map(|b|json!({"variable_id":b.variable_id,"face":b.face,"occt_tshape_id":b.occt_tshape_id,"source":b.source,"effect":b.effect})).collect();
        targets.push(json!({"measurement_id":id,"functional_limits_mm":m.limits_mm,"functional_source":m.source,
            "witnesses":[m.a,m.b],"risk":row,"direct_witness_face_knowledge":matched,"direct_witness_face_bindings":bindings,
            "relationship":"same native witness face and TShape only, not numerical sensitivity or equivalence of characteristic and functional limits",
            "review_decision":null,"engineering_evidence":""}));
    }
    let matches_workflow=workflow.as_ref().is_some_and(|r|{
        let q=&r.payload["review"]["propagation_scenario"];
        q.is_object()&&normalized(q.clone())==normalized(request["quality"]["model"].clone())
    });
    let semantic_context=if matches_workflow{
        let r=workflow.as_ref().ok_or("missing workflow source")?;let q=&r.payload["review"];
        let feedback_context=if let Some(f)=&feedback{
            if f.payload["model_id"]==q["model_id"]&&f.payload["training_data_id"]==q["training_data_id"]&&
                f.inputs.get(4).zip(r.inputs.get(4)).is_some_and(|(a,b)|a.sha256==b.sha256&&a.bytes==b.bytes){
                json!({"status":"same_model_bytes_reviewed_roles_separate","source":identity(f)?,
                    "confirmations":f.payload["reviewed_confirmations"],"corrections":f.payload["reviewed_corrections"],
                    "abstention_resolutions":f.payload["reviewed_abstention_resolutions"],"deferred":f.payload["deferred"],
                    "limitations":"Selected feedback rows are not held-out accuracy, do not authorize mates, and do not become risk-derived labels."})
            }else{json!({"status":"different_semantic_model_not_joined"})}
        }else{json!({"status":"no_compatible_current_feedback"})};
        json!({"status":"same_reviewed_dimensional_model_except_case_population","source":identity(r)?,
            "model_id":q["model_id"],"training_data_id":q["training_data_id"],"reviewer":q["reviewer"],"scope_evidence":q["scope_evidence"],
            "candidate_search_incomplete":q["candidate_search_incomplete"],"omitted_search_pairs":q["omitted_search_pairs"],
            "unselected_ranked_pairs":q["unselected_ranked_pairs"],"unselected_occurrences":q["unselected_occurrences"],
            "reviewed_role_traces":q["traces"],"feedback_context":feedback_context})
    }else{json!({"status":"no_matching_current_reviewed_AI_model"})};
    if !project.report_is_current(source)?{return Err("risk report changed during review".into())}
    for r in knowledge.iter().chain(workflow.iter()).chain(feedback.iter()){
        if !project.report_is_current(r)?{return Err("optional evidence source changed during review".into())}
    }
    Ok(json!({"schema_version":1,"document_key":source.document_key,"risk_source":identity(source)?,
        "knowledge_source":knowledge.as_ref().map(identity).transpose()?,
        "semantic_context":semantic_context,"targets":targets,"joint_risk":{"meets_reviewed_risk_policy":source.payload["meets_reviewed_risk_policy"],
            "joint_pass_shortfall":source.payload["joint_pass_shortfall"],"unknown_fraction_excess":source.payload["unknown_fraction_excess"],
            "failure_pairs":source.payload["failure_pairs"]},
        "scope":"Finite-record model risk, separately measured capability and supplied rule evidence remain distinct. Matched native witnesses are not causal or tolerance-equivalent. AI review context is not training authorization. Blank decisions are not approvals. Use independently sourced scenario edits and recompute before any engineering release."}))
}
