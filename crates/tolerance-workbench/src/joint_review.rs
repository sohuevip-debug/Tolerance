//! Review handoff for the existing ideal-mate mixed axial/radial solver.
//! No mobility, geometry or manufacturing solver is implemented here.
use crate::{Job,Project,Report,Stamp,casebook,read_json,stamp,report_hash,write_json,MAX_JSON};
use serde::Serialize;
use serde_json::{json,Value};
use std::{collections::{BTreeMap,BTreeSet},path::{Path,PathBuf},fs};
use tolerance_assembly::{approval::Approval,proposal::Target,mobility::MobilityScenario,radial_draft};
use tolerance_drafton_bridge::exchange::FaceKey;
#[derive(Clone,Debug,PartialEq,Eq,Serialize)]
pub struct Snapshot{pub job:Job,pub inputs:Vec<Stamp>,pub executable:Stamp,pub report_sha256:String}
fn snapshot(r:&Report)->Result<Snapshot,String>{Ok(Snapshot{job:r.job,inputs:r.inputs.clone(),executable:r.executable.clone(),report_sha256:report_hash(r)?})}
fn latest(project:&Project,job:Job)->Result<&Report,String>{
    let r=project.report.iter().chain(project.report_history.iter()).find(|r|r.job==job).ok_or_else(||format!("run {} first",job.label()))?;
    if !project.report_is_current(r)?{return Err(format!("{} source changed",job.label()))}Ok(r)
}
#[derive(Clone,Debug,PartialEq,Eq,Serialize)]
pub struct CaseSource{pub directory:PathBuf,pub report:Stamp,pub manifest:Stamp,pub snapshot:Snapshot}
fn case_source(c:&casebook::Case,r:&Report)->Result<CaseSource,String>{
    Ok(CaseSource{directory:c.directory.clone(),report:c.result.clone().ok_or("missing calculated case stamp")?,manifest:c.source.clone(),snapshot:snapshot(r)?})
}
#[derive(Clone,Debug)]
pub struct SpatialDraft{pub source:Snapshot,pub cases:Vec<CaseSource>,pub request:Value}
/// Adopt the confirmed audited mobility, not an AI guess at contact or fixation.
/// The reviewed axial limits are carried as candidate spatial targets only.
pub fn spatial_draft(project:&Project,ids:&[PathBuf],rotation:f64)->Result<SpatialDraft,String>{
    if ids.is_empty()||ids.len()>64||ids.iter().collect::<BTreeSet<_>>().len()!=ids.len()||
        !rotation.is_finite()||rotation<=0.||rotation>0.05{return Err("select 1–64 axial cases and explicit rotation bound in (0, 0.05] rad".into())}
    let audit=latest(project,Job::ConstraintAudit)?;
    let key=project.document_key.as_ref().ok_or("load geometry")?;
    let mobility=audit.payload["floating_envelope_template"]["mobility"].clone();
    let _:MobilityScenario=serde_json::from_value(mobility.clone()).map_err(|e|format!("invalid audited mobility: {e}"))?;
    let input=audit.inputs.get(3).ok_or("missing audited mobility source")?;
    let original:MobilityScenario=read_json(&input.path,MAX_JSON)?;
    let normalized=serde_json::to_value(&original).map_err(|e|e.to_string())?;
    if normalized!=mobility||stamp(&input.path)?!=*input||mobility["document_key"].as_str()!=Some(key.as_str()){
        return Err("audited mobility template differs from stamped input".into())
    }
    let mut cases=Vec::new();let mut targets=Vec::new();
    for (i,id) in ids.iter().enumerate(){
        let activated=casebook::activate(project,id)?;let c=activated.case;
        if c.job!=Job::ApprovedAxial{return Err("spatial planar drafts require reviewed axial cases".into())}
        let r=activated.report.ok_or("calculate selected axial case first")?;
        let t=c.inputs.get(3).ok_or("missing axial target")?;let a=c.inputs.get(6).ok_or("missing axial approval")?;
        let target:Value=read_json(&t.path,MAX_JSON)?;let _:Target=serde_json::from_value(target.clone()).map_err(|e|e.to_string())?;
        let approval:Approval=read_json(&a.path,MAX_JSON)?;
        if stamp(&t.path)?!=*t||stamp(&a.path)?!=*a||approval.document_key!=*key||
            r.payload["acceptance_limits_mm"]!=json!(approval.acceptance_limits_mm){return Err("axial case changed during review".into())}
        cases.push(case_source(&c,&r)?);
        targets.push(json!({"id":format!("spatial-{:02}",i+1),"source":format!("reviewed axial case: {}",c.label),
            "target":target,"limits_mm":approval.acceptance_limits_mm}));
    }
    Ok(SpatialDraft{source:snapshot(audit)?,cases,request:json!({"mobility":mobility,"targets":targets,"max_linear_rotation_rad":rotation})})
}
#[derive(Clone,Debug)]
pub struct Attachment{pub paths:Vec<PathBuf>,pub directory:PathBuf}
pub fn attach_spatial(project:&Project,draft:&SpatialDraft,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed{return Err("confirm transfer of planar target limits into a spatial draft".into())}
    let ids=draft.cases.iter().map(|c|c.directory.clone()).collect::<Vec<_>>();
    let rotation=draft.request["max_linear_rotation_rad"].as_f64().ok_or("missing rotation bound")?;
    let current=spatial_draft(project,&ids,rotation)?;
    if current.source!=draft.source||current.cases!=draft.cases||current.request!=draft.request{return Err("spatial source changed; rebuild draft".into())}
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;
        let path=root.join("spatial-request.json");write_json(&path,&current.request)?;
        let request_stamp=stamp(&path)?;
        write_json(&root.join("spatial-source.json"),&json!({"status":"unapproved_spatial_request","constraint_audit":current.source,"source_cases":current.cases,"request":request_stamp}))?;
        let again=spatial_draft(project,&ids,rotation)?;
        if again.source!=draft.source||again.cases!=draft.cases||again.request!=draft.request||stamp(&path)?!=request_stamp{return Err("spatial source changed during export".into())}
        Ok(Attachment{paths:vec![path],directory:root})
    })();
    if result.is_err(){for name in ["spatial-request.json","spatial-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}
