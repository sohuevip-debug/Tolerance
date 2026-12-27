//! Independent reviewed-target cases. Each case binds the exact input files and
//! stores a separate result on disk; no cross-target probability or joint model.
use crate::{Job,Project,Report,Stamp,stamp,read_json,write_json,run,MAX_JSON};
use crate::candidate_review::{Attachment,ReviewSession};
use serde::{Serialize,Deserialize};
use std::{collections::BTreeSet,path::{Path,PathBuf},fs,time::{SystemTime,UNIX_EPOCH}};
pub const MAX_CASES:usize=128;
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Case{
    pub directory:PathBuf,pub label:String,pub source_job:Job,pub job:Job,pub document_key:String,
    pub inputs:Vec<Stamp>,pub executable:Stamp,pub source:Stamp,pub result:Option<Stamp>,
}
#[derive(Clone,Debug,Default,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaseBook{
    pub cases:Vec<Case>,pub active:Option<PathBuf>,
}
impl Case {
    pub fn paths(&self)->Vec<PathBuf>{self.inputs.iter().skip(3).map(|s|s.path.clone()).collect()}
    fn validate(&self)->Result<(),String>{
        if self.label.trim().is_empty()||self.document_key.trim().is_empty()||!self.directory.is_absolute()||
            !matches!(self.job,Job::ApprovedAxial|Job::ApprovedRadial)||self.inputs.len()!=3+self.job.roles().len()||
            self.source.path!=self.directory.join("candidate-source.json")||
            self.inputs.last().map(|s|&s.path)!=Some(&self.directory.join("approval.json")){
            return Err("invalid reviewed target case".into())
        }
        if self.job==Job::ApprovedAxial&&self.inputs[3].path!=self.directory.join("target.json"){return Err("invalid axial case target path".into())}
        if let Some(r)=&self.result{
            let parent=r.path.parent().ok_or("missing result directory")?;
            if parent.parent()!=Some(self.directory.as_path())||r.path.file_name().and_then(|s|s.to_str())!=Some("report.json"){
                return Err("invalid case report path".into())
            }
        }
        Ok(())
    }
}
impl CaseBook{
    pub fn validate(&self)->Result<(),String>{
        if self.cases.len()>MAX_CASES{return Err("case book exceeds budget".into())}
        let mut ids=BTreeSet::new();
        for c in &self.cases{c.validate()?;if !ids.insert(c.directory.clone()){return Err("duplicate reviewed case directory".into())}}
        if self.active.as_ref().is_some_and(|p|!ids.contains(p)){return Err("active case missing".into())}
        Ok(())
    }
    pub fn get(&self,id:&Path)->Option<&Case>{self.cases.iter().find(|c|c.directory==id)}
    pub fn add(&mut self,c:Case)->Result<(),String>{
        c.validate()?;
        if self.cases.len()>=MAX_CASES||self.get(&c.directory).is_some(){return Err("case limit or duplicate case".into())}
        self.cases.push(c);Ok(())
    }
}
pub fn from_review(project:&Project,session:&ReviewSession,a:&Attachment)->Result<Case,String>{
    if project.casebook.cases.len()>=MAX_CASES{return Err("reviewed case limit reached".into())}
    let job=a.kind.destination();
    let mut inputs=project.geometry.paths().into_iter().map(stamp).collect::<Result<Vec<_>,_>>()?;
    if inputs!=project.geometry_stamps||inputs.as_slice()!=session.inputs.get(..3).ok_or("missing source geometry stamps")?{
        return Err("geometry changed before registering case".into())
    }
    for p in &a.paths{inputs.push(stamp(p)?);}
    let (catalog_pos,context_pos,source_catalog,source_context)=match (session.source_job,job){
        (Job::AutoModel,Job::ApprovedAxial)=>(4,5,5,7),
        (Job::AutoModel,Job::ApprovedRadial)=>(3,4,6,7),
        (Job::DraftAxial,Job::ApprovedAxial)=>(4,5,5,6),
        (Job::DraftRadial,Job::ApprovedRadial)=>(3,4,5,6),
        _=>return Err("invalid review source route".into()),
    };
    if inputs.get(catalog_pos)!=session.inputs.get(source_catalog)||inputs.get(context_pos)!=session.inputs.get(source_context){return Err("original catalog or process context changed during handoff".into())}
    let executable=stamp(&project.cli)?;
    if executable!=session.executable{return Err("CLI changed before registering case".into())}
    let c=Case{directory:a.directory.clone(),label:format!("{} / {}",a.kind.label(),session.candidate.id),
        source_job:session.source_job,job,document_key:session.document_key.clone(),
        inputs,executable,source:stamp(&a.directory.join("candidate-source.json"))?,result:None};
    c.validate()?;Ok(c)
}
fn configured(project:&Project,c:&Case)->Result<Project,String>{
    c.validate()?;
    if project.document_key.as_ref()!=Some(&c.document_key)||c.inputs.get(..3)!=Some(project.geometry_stamps.as_slice()){
        return Err("case belongs to another model revision".into())
    }
    if stamp(&c.source.path)?!=c.source||stamp(&project.cli)?!=c.executable{return Err("case source manifest or CLI changed".into())}
    let mut p=Project{geometry:project.geometry.clone(),document_key:project.document_key.clone(),geometry_stamps:project.geometry_stamps.clone(),cli:project.cli.clone(),..Project::default()};p.jobs.insert(c.job,c.paths());
    if p.input_stamps(c.job)?!=c.inputs{return Err("case input bytes changed; create a new review".into())}
    Ok(p)
}
pub struct Activation{pub case:Case,pub report:Option<Report>,pub notice:Option<String>}
pub fn activate(project:&Project,id:&Path)->Result<Activation,String>{
    let c=project.casebook.get(id).ok_or("case not found")?;
    let p=configured(project,c)?;
    let (report,notice)=match &c.result{
        None=>(None,None),
        Some(s)=>{
            let result=(||{
                if stamp(&s.path)?!=*s{return Err("stored case report changed".to_string())}
                let r:Report=read_json(&s.path,MAX_JSON)?;
                if r.job!=c.job||r.inputs!=c.inputs||r.executable!=c.executable||!p.report_is_current(&r)?||stamp(&s.path)?!=*s{
                    return Err("stored case report is stale".into())
                }
                Ok(r)
            })();
            match result{Ok(r)=>(Some(r),None),Err(e)=>(None,Some(e))}
        }
    };
    Ok(Activation{case:c.clone(),report,notice})
}
pub fn active_for(project:&Project,job:Job)->Option<&Case>{
    let c=project.casebook.active.as_deref().and_then(|id|project.casebook.get(id))?;
    if c.job==job&&project.jobs.get(&job).is_some_and(|a|a==&c.paths())&&project.document_key.as_ref()==Some(&c.document_key){Some(c)}else{None}
}
pub struct Completed{pub id:PathBuf,pub result:Stamp,pub report:Report}
pub fn calculate(project:&Project,id:&Path,acknowledged:bool)->Result<Completed,String>{
    if !acknowledged{return Err("explicit calculation confirmation required".into())}
    let c=project.casebook.get(id).ok_or("case not found")?;
    if active_for(project,c.job).map(|a|&a.directory)!=Some(&c.directory){return Err("activate the reviewed case before calculation".into())}
    let p=configured(project,c)?;
    let report=run(&p,c.job)?;
    if report.inputs!=c.inputs||report.executable!=c.executable{return Err("case calculation snapshot changed".into())}
    configured(project,c)?;
    let clock=SystemTime::now().duration_since(UNIX_EPOCH).map_err(|e|e.to_string())?.as_nanos();
    let dir=c.directory.join(format!("result-{clock}"));
    fs::create_dir(&dir).map_err(|e|e.to_string())?;
    let path=dir.join("report.json");
    let result=(||{
        write_json(&path,&report)?;
        let result=stamp(&path)?;
        // Report envelope may be larger than raw CLI output, but cannot exceed project JSON bound.
        if result.bytes>MAX_JSON{return Err("case report exceeds storage budget".into())}
        configured(project,c)?;
        Ok(Completed{id:c.directory.clone(),result,report})
    })();
    if result.is_err(){let _=fs::remove_file(&path);let _=fs::remove_dir(&dir);}
    result
}

/// Individual limits inventory; no shared process model or joint pass claim.
#[derive(Clone,Copy,Debug,Serialize)]
#[serde(rename_all="snake_case")]
pub enum ResultState{NoResult,Current,Unavailable}
#[derive(Clone,Debug,Serialize)]
pub struct Limits{
    pub nominal_mm:f64,pub worst_interval_mm:[f64;2],pub acceptance_limits_mm:[f64;2],
    pub worst_case_pass:bool,pub lower_margin_mm:f64,pub upper_margin_mm:f64,
    pub interpretation:&'static str,
}
#[derive(Clone,Debug,Serialize)]
pub struct Row{
    pub directory:PathBuf,pub label:String,pub job:Job,pub document_key:String,
    pub state:ResultState,pub reason:Option<String>,pub limits:Option<Limits>,pub stored_report:Option<Stamp>,
}
#[derive(Clone,Debug,Serialize)]
pub struct Summary{
    pub document_key:Option<String>,pub cases:Vec<Row>,
    pub current_count:usize,pub no_result_count:usize,pub unavailable_count:usize,
    pub individual_within_limits:usize,pub individual_outside_limits:usize,
    pub limitations:&'static str,
}
fn limits(r:&Report)->Result<Limits,String>{
    let v=&r.payload;
    let f=|key:&str|v[key].as_f64().filter(|x|x.is_finite()).ok_or_else(||format!("missing finite {key}"));
    let pair=|key:&str|->Result<[f64;2],String>{
        let a=v[key].as_array().filter(|a|a.len()==2).ok_or_else(||format!("missing {key}"))?;
        let lo=a[0].as_f64().filter(|x|x.is_finite()).ok_or("invalid lower bound")?;
        let hi=a[1].as_f64().filter(|x|x.is_finite()).ok_or("invalid upper bound")?;
        if lo>hi{return Err("reversed report interval".into())}Ok([lo,hi])
    };
    let (nominal,worst,accepted,interpretation)=match r.job{
        Job::ApprovedAxial=>(f("nominal_mm")?,[f("worst_min_mm")?,f("worst_max_mm")?],pair("acceptance_limits_mm")?,"reviewed axial dimension chain"),
        Job::ApprovedRadial=>(f("nominal_radial_clearance_mm")?,pair("worst_radial_interval_mm")?,pair("radial_limits_mm")?,"coaxial size-only radial clearance, not physical minimum clearance"),
        _=>return Err("unsupported reviewed case metrics".into()),
    };
    let lower=worst[0]-accepted[0];let upper=accepted[1]-worst[1];
    if worst[0]>worst[1]||!lower.is_finite()||!upper.is_finite(){return Err("invalid interval margin".into())}
    let pass=v["worst_case_pass"].as_bool().ok_or("missing reported worst-case decision")?;
    Ok(Limits{nominal_mm:nominal,worst_interval_mm:worst,acceptance_limits_mm:accepted,worst_case_pass:pass,
        lower_margin_mm:lower,upper_margin_mm:upper,interpretation})
}
/// Recheck each case in its own input context. Never reinterpret an active
/// report's input mapping as the archived mapping for another case.
pub fn summarize(project:&Project)->Summary{
    let mut out=Summary{document_key:project.document_key.clone(),cases:Vec::new(),
        current_count:0,no_result_count:0,unavailable_count:0,individual_within_limits:0,individual_outside_limits:0,
        limitations:"Independent reviewed axial or coaxial radial size results only; no joint pass probability, release approval, physical clearance or cross-case compatibility inferred."};
    for c in &project.casebook.cases{
        let (state,reason,metrics)=match activate(project,&c.directory){
            Err(e)=>(ResultState::Unavailable,Some(e),None),
            Ok(a)=>match (a.report,a.notice){
                (Some(r),_)=>match limits(&r){
                    Ok(m)=>(ResultState::Current,None,Some(m)),
                    Err(e)=>(ResultState::Unavailable,Some(e),None),
                },
                (None,Some(e))=>(ResultState::Unavailable,Some(e),None),
                (None,None)=>(ResultState::NoResult,None,None),
            }
        };
        match state{
            ResultState::Current=>out.current_count+=1,
            ResultState::NoResult=>out.no_result_count+=1,
            ResultState::Unavailable=>out.unavailable_count+=1,
        }
        if let Some(m)=&metrics{
            if m.worst_case_pass{out.individual_within_limits+=1}else{out.individual_outside_limits+=1}
        }
        out.cases.push(Row{directory:c.directory.clone(),label:c.label.clone(),job:c.job,document_key:c.document_key.clone(),
            state,reason,limits:metrics,stored_report:c.result.clone()});
    }
    out
}
