//! Lock native snapshots and model identity while allowing only explicit
//! engineer labels/evidence. Existing feedback engine regenerates features.
use super::{Project,Report};
use serde::Deserialize;
use serde_json::{json,Value};
use tolerance_assembly::{parametric_workflow as workflow,parametric_review_round as round,parametric_semantic as semantic};

pub(crate) fn packet_fields(project:&Project,r:&Report)->Result<(Value,Value),String>{
    let original=super::stamped_job_input(project,r,0)?;
    let _:workflow::Request=serde_json::from_value(original.clone()).map_err(|e|e.to_string())?;
    let model=super::stamped_job_input(project,r,1)?;
    if model["model_id"]!=r.payload["review"]["model_id"]||model["training_data_id"]!=r.payload["review"]["training_data_id"]{
        return Err("workflow semantic model identity changed".into())
    }
    Ok((json!({"draft":original["draft"]}),json!({"max_review_rows":null,"include_not_functional":null})))
}
pub(crate) fn capture_fields(project:&Project,r:&Report)->Result<(Value,Value),String>{
    // Reuse the existing native reviewed-packet preparation, including model
    // identity validation. The snapshot is locked, not an editable label.
    let original=super::prepare_semantic_round(project,r)?;
    let rows=original["feedback"]["decisions"].as_array().ok_or("missing review queue snapshots")?;
    if !(1..=256).contains(&rows.len()){return Err("no bounded review queue to capture".into())}
    let edits:Vec<_>=rows.iter().enumerate().map(|(i,_)|json!({"row_index":i,"confirmed_role":null,
        "engineering_evidence":"","incomplete_geometry_review_evidence":null})).collect();
    Ok((json!({"semantic":original["semantic"],"expected_model_id":original["expected_model_id"],
        "expected_training_data_id":original["expected_training_data_id"],"feedback_snapshot":original["feedback"]}),
        json!({"family_id":"","family_assignment_evidence":"","reviewer":"","source":"","decisions":edits})))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Edit{
    row_index:usize,confirmed_role:Option<semantic::Role>,engineering_evidence:String,
    incomplete_geometry_review_evidence:Option<String>,
}
pub(crate) fn compile_capture(mut v:Value)->Result<Value,String>{
    let edits:Vec<Edit>=serde_json::from_value(v["decisions"].clone()).map_err(|e|e.to_string())?;
    let mut feedback=v["feedback_snapshot"].clone();
    let rows=feedback["decisions"].as_array_mut().ok_or("missing locked feedback snapshots")?;
    if rows.len()!=edits.len(){return Err("each retained review row must be explicitly confirmed/corrected or deferred".into())}
    let mut seen=std::collections::BTreeSet::new();
    for e in edits{
        if !seen.insert(e.row_index){return Err("duplicate review row".into())}
        if e.confirmed_role.is_some()&&e.engineering_evidence.trim().is_empty(){return Err("confirmed semantic role requires explicit evidence".into())}
        let row=rows.get_mut(e.row_index).ok_or("unknown review row")?;
        row["confirmed_role"]=json!(e.confirmed_role);row["engineering_evidence"]=json!(e.engineering_evidence);
        row["incomplete_geometry_review_evidence"]=json!(e.incomplete_geometry_review_evidence);
    }
    for key in ["family_id","family_assignment_evidence","reviewer","source"]{feedback[key]=v[key].clone();}
    let m=v.as_object_mut().ok_or("invalid feedback contract")?;
    for key in ["feedback_snapshot","family_id","family_assignment_evidence","reviewer","source","decisions"]{m.remove(key);}
    m.insert("feedback".into(),feedback);
    let _:round::Capture=serde_json::from_value(v.clone()).map_err(|e|e.to_string())?;
    Ok(v)
}
