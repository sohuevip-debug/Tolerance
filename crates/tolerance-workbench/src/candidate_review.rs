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
