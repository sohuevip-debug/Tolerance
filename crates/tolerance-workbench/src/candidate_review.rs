//! Workbench candidate inventory. Consumes existing exact/AI draft outputs;
//! does not rerank geometry, infer tolerance, or promote any draft to approval.
use crate::{Job,Project,Report};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::FaceKey;
use tolerance_assembly::proposal::Target;
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Kind { Axial, Radial }
impl Kind {
    pub fn label(self)->&'static str{match self{Self::Axial=>"Axial chain",Self::Radial=>"Radial fit"}}
    pub fn destination(self)->Job{match self{Self::Axial=>Job::ApprovedAxial,Self::Radial=>Job::ApprovedRadial}}
}
#[derive(Clone,Debug)]
pub struct Candidate {
    pub kind:Kind,pub id:String,pub status:String,pub nominal_mm:Option<f64>,
    pub faces:[FaceKey;2],pub target:Option<Value>,pub approval:Option<Value>,
    pub missing_deviations:Option<u64>,pub semantic_blocked:Option<u64>,
}
fn section(report:&Report,kind:Kind)->Option<&Value>{
    match (report.job,kind){
        (Job::AutoModel,Kind::Axial)=>report.payload.get("axial"),
        (Job::AutoModel,Kind::Radial)=>report.payload.get("radial"),
        (Job::DraftAxial,Kind::Axial)|(Job::DraftRadial,Kind::Radial)=>Some(&report.payload),
        _=>None,
    }
}
pub fn candidates(report:&Report)->Result<Vec<Candidate>,String>{
    let mut out=Vec::new();
    for kind in [Kind::Axial,Kind::Radial]{
        let Some(s)=section(report,kind).filter(|s|!s.is_null())else{continue};
        if s["document_key"].as_str()!=Some(report.document_key.as_str()){return Err("candidate section revision mismatch".into())}
        let rows=s["targets"].as_array().ok_or("missing candidate targets")?;
        if rows.len()>100{return Err("candidate inventory budget exceeded".into())}
        let mut ids=std::collections::BTreeSet::new();
        for row in rows{
            let id=row["id"].as_str().filter(|s|!s.trim().is_empty()).ok_or("missing candidate ID")?;
            if !ids.insert(id){return Err("duplicate candidate ID".into())}
            let (faces,target,nominal)=match kind{
                Kind::Axial=>{
                    let target:Target=serde_json::from_value(row["target"].clone()).map_err(|e|e.to_string())?;
                    ([target.start,target.end],Some(row["target"].clone()),row["nominal_mm"].as_f64())
                }
                Kind::Radial=>{
                    let face=|key:&str|serde_json::from_value::<FaceKey>(row["fit"][key].clone()).map_err(|e|e.to_string());
                    ([face("hole")?,face("shaft")?],None,row["nominal_radial_clearance_mm"].as_f64())
                }
            };
            if faces[0]==faces[1]{return Err("candidate references one face twice".into())}
            let approval=row.get("approval_template").filter(|v|v.is_object()).cloned();
            if approval.as_ref().is_some_and(|v|v["document_key"].as_str()!=Some(report.document_key.as_str())){return Err("candidate approval revision mismatch".into())}
            out.push(Candidate{kind,id:id.into(),status:row["status"].as_str().unwrap_or("unspecified").into(),
                nominal_mm:nominal.filter(|v|v.is_finite()),faces,target,approval,
                missing_deviations:row["missing_deviation_edges"].as_u64(),semantic_blocked:row["semantic_blocked_edges"].as_u64()});
        }
    }
    Ok(out)
}
/// Retained reports are candidates for inspection; caller must verify freshness
/// before exporting or attaching any of their data.
pub fn retained(project:&Project)->impl Iterator<Item=&Report>{
    project.report.iter().chain(project.report_history.iter()).filter(|r|matches!(r.job,Job::AutoModel|Job::DraftAxial|Job::DraftRadial))
}

use crate::{Stamp,stamp,write_json};
use std::{path::{Path,PathBuf},fs};
#[derive(Clone,Debug)]
pub struct ReviewSession{
    pub source_job:Job,pub document_key:String,pub inputs:Vec<Stamp>,pub executable:Stamp,
    pub candidate:Candidate,pub edited:Value,
}
#[derive(Debug)]
pub struct Attachment{pub kind:Kind,pub paths:Vec<PathBuf>,pub directory:PathBuf}
pub fn prepare(project:&Project,job:Job,kind:Kind,id:&str)->Result<ReviewSession,String>{
    let r=retained(project).find(|r|r.job==job).ok_or("candidate source no longer retained")?;
    if !project.report_is_current(r)?{return Err("candidate evidence stale; rerun draft".into())}
    let candidate=candidates(r)?.into_iter().find(|c|c.kind==kind&&c.id==id).ok_or("candidate no longer present")?;
    let edited=candidate.approval.clone().ok_or("candidate has no solvable draft path")?;
    Ok(ReviewSession{source_job:job,document_key:r.document_key.clone(),inputs:r.inputs.clone(),executable:r.executable.clone(),candidate,edited})
}
/// Only explicit review fields are mutable. Geometry identity, nominal values,
/// catalog IDs and edge order stay locked to the source candidate.
fn locked(value:&Value,kind:Kind)->Value{
    let mut v=value.clone();
    if let Some(o)=v.as_object_mut(){
        o.remove("reviewer");
        match kind{
            Kind::Axial=>{o.remove("acceptance_limits_mm");}
            Kind::Radial=>{o.remove("radial_limits_mm");o.remove("fit_source");o.remove("confirmed_fit");}
        }
    }
    let strip=|row:&mut Value|{if let Some(o)=row.as_object_mut(){
        for name in ["confirmed","lower_deviation_mm","upper_deviation_mm","origin"]{o.remove(name);}
    }};
    match kind{
        Kind::Axial=>{if let Some(rows)=v["edges"].as_array_mut(){for row in rows{strip(row);}}}
        Kind::Radial=>{strip(&mut v["hole"]);strip(&mut v["shaft"]);}
    }
    v
}
fn valid_pair(lo:f64,hi:f64)->bool{lo.is_finite()&&hi.is_finite()&&lo<=hi}
fn origin_present(origin:&tolerance_assembly::approval::Origin)->bool{
    use tolerance_assembly::approval::Origin;
    match origin{
        Origin::Manual{source}=>!source.trim().is_empty(),
        Origin::Catalog{rule_id,source}=>!rule_id.trim().is_empty()&&!source.trim().is_empty(),
    }
}
/// UI readiness only. Exact geometry, rules and approval semantics still run
/// through the original approved solver. No calculated pass is implied.
pub fn readiness(session:&ReviewSession)->Result<(),String>{
    let original=session.candidate.approval.as_ref().ok_or("no approval template")?;
    if locked(original,session.candidate.kind)!=locked(&session.edited,session.candidate.kind){return Err("geometry or catalog identity edited; regenerate candidate".into())}
    match session.candidate.kind{
        Kind::Axial=>{
            let a:tolerance_assembly::approval::Approval=serde_json::from_value(session.edited.clone()).map_err(|e|format!("Incomplete approval: {e}"))?;
            if a.reviewer.trim().is_empty()||a.edges.is_empty(){return Err("Enter reviewer and retain at least one edge".into())}
            if !valid_pair(a.acceptance_limits_mm[0],a.acceptance_limits_mm[1]){return Err("Functional limits must be finite and ordered".into())}
            for (i,e) in a.edges.iter().enumerate(){
                if !valid_pair(e.lower_deviation_mm,e.upper_deviation_mm)||!origin_present(&e.origin)||!e.confirmed{
                    return Err(format!("Edge {}: enter ordered deviations, evidence and confirmation",i+1))
                }
            }
        }
        Kind::Radial=>{
            let a:tolerance_assembly::radial_draft::Approval=serde_json::from_value(session.edited.clone()).map_err(|e|format!("Incomplete approval: {e}"))?;
            if a.reviewer.trim().is_empty()||a.fit_source.trim().is_empty()||!a.confirmed_fit{return Err("Enter reviewer and fit source; explicitly confirm fit".into())}
            if !valid_pair(a.radial_limits_mm[0],a.radial_limits_mm[1]){return Err("Radial limits must be finite and ordered".into())}
            for (name,e) in [("Hole",&a.hole),("Shaft",&a.shaft)]{
                if !valid_pair(e.lower_deviation_mm,e.upper_deviation_mm)||!origin_present(&e.origin)||!e.confirmed{
                    return Err(format!("{name}: enter ordered deviations, evidence and confirmation"))
                }
            }
        }
    }
    Ok(())
}
/// Save in a new directory; no source file can be overwritten. Copies only
/// original stamped catalog/context paths. Never execute the approved job.
pub fn save_review(project:&Project,session:&ReviewSession,dir:&Path)->Result<Attachment,String>{
    readiness(session)?;
    let r=retained(project).find(|r|r.job==session.source_job).ok_or("candidate source no longer retained")?;
    if r.document_key!=session.document_key||r.inputs!=session.inputs||r.executable!=session.executable||!project.report_is_current(r)?{
        return Err("candidate source changed; recreate review".into())
    }
    let current=candidates(r)?.into_iter().find(|c|c.kind==session.candidate.kind&&c.id==session.candidate.id).ok_or("candidate no longer present")?;
    if current.approval!=session.candidate.approval||current.target!=session.candidate.target{return Err("candidate content changed; recreate review".into())}
    let input=|index:usize|r.inputs.get(3+index).map(|s|s.path.clone()).ok_or("missing stamped source input".to_string());
    let (catalog,context)=match (r.job,current.kind){
        (Job::AutoModel,Kind::Axial)=>(input(2)?,input(4)?),
        (Job::AutoModel,Kind::Radial)=>(input(3)?,input(4)?),
        (Job::DraftAxial,Kind::Axial)|(Job::DraftRadial,Kind::Radial)=>(input(2)?,input(3)?),
        _=>return Err("unsupported source route".into()),
    };
    if stamp(&catalog)?.path!=catalog||stamp(&context)?.path!=context{return Err("source path identity changed".into())}
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;
        let approval=root.join("approval.json");
        write_json(&approval,&session.edited)?;
        let paths=match current.kind{
            Kind::Axial=>{
                let target=root.join("target.json");
                write_json(&target,current.target.as_ref().ok_or("missing axial target")?)?;
                vec![target,catalog,context,approval]
            }
            Kind::Radial=>vec![catalog,context,approval],
        };
        write_json(&root.join("candidate-source.json"),&serde_json::json!({
            "document_key":r.document_key,"source_job":r.job,"candidate_id":current.id,
            "inputs":r.inputs,"executable":r.executable,"status":"explicit_review_request_not_calculated"
        }))?;
        if !project.report_is_current(r)?{return Err("source changed during review export".into())}
        Ok(Attachment{kind:current.kind,paths,directory:root})
    })();
    if result.is_err(){for name in ["approval.json","target.json","candidate-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}
