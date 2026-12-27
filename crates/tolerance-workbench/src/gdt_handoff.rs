//! Source-locked transitions between existing GD&T jobs. No second solver.
use super::{Job,Project,Report,Stamp,MAX_JSON,read_json,report_hash,stamp};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::{collections::BTreeMap,path::Path};
use tolerance_assembly::{parametric_propagation as prop,parametric_joint_gdt as joint,
    parametric_joint_gdt_policy as groups,parametric_joint_pattern as pattern,
    parametric_gdt_spec_options as specs,parametric_gdt_process_plan as plan,
    parametric_gdt_observation_intake as intake,parametric_gdt_process_options as routes};

#[derive(Clone,Copy,Debug,PartialEq,Eq,Serialize,Deserialize)]
#[serde(rename_all="snake_case")]
pub enum Stage{Joint,CommonDatum,Pattern,Specification,IndividualProcess,PatternProcess,Intake,Evaluate}
impl Stage{
    pub const ALL:[Self;8]=[Self::Joint,Self::CommonDatum,Self::Pattern,Self::Specification,Self::IndividualProcess,Self::PatternProcess,Self::Intake,Self::Evaluate];
    pub fn source(self)->Job{match self{
        Self::Joint=>Job::ParametricPropagation,
        Self::CommonDatum|Self::Pattern|Self::Specification|Self::IndividualProcess=>Job::ParametricJointGdt,
        Self::PatternProcess=>Job::ParametricJointPattern,
        Self::Intake=>Job::ParametricGdtProcessPlan,Self::Evaluate=>Job::ParametricGdtObservationIntake,
    }}
    pub fn destination(self)->Job{match self{
        Self::Joint=>Job::ParametricJointGdt,Self::CommonDatum=>Job::ParametricJointGdtPolicy,
        Self::Pattern=>Job::ParametricJointPattern,Self::Specification=>Job::ParametricGdtSpecOptions,
        Self::IndividualProcess|Self::PatternProcess=>Job::ParametricGdtProcessPlan,
        Self::Intake=>Job::ParametricGdtObservationIntake,Self::Evaluate=>Job::ParametricGdtProcessOptions,
    }}
    pub fn label(self)->&'static str{match self{
        Self::Joint=>"Define reviewed GD&T and same-case observations",Self::CommonDatum=>"Common datum qualification policy",
        Self::Pattern=>"Reviewed movable pattern policy",Self::Specification=>"Compare specification alternatives",
        Self::IndividualProcess=>"Plan independent process records (individual zones)",Self::PatternProcess=>"Plan independent process records (with pattern)",
        Self::Intake=>"Join external route observations",Self::Evaluate=>"Evaluate observed process routes",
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
fn current(project:&Project,job:Job)->Result<&Report,String>{
    let r=project.report.iter().chain(project.report_history.iter()).find(|r|r.job==job)
        .ok_or("source calculation unavailable; rerun the preceding GD&T stage")?;
    if !project.report_is_current(r)?{return Err("source calculation is stale; rerun the preceding stage".into())}
    if r.payload["document_key"].as_str()!=Some(r.document_key.as_str()){return Err("source report revision mismatch".into())}
    Ok(r)
}
fn source_request(r:&Report)->Result<Value,String>{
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
    Stage::ALL.into_iter().filter(move |s|project.report.iter().chain(project.report_history.iter()).any(|r|r.job==s.source()))
}
pub fn prepare(project:&Project,stage:Stage)->Result<Handoff,String>{
    let r=current(project,stage.source())?;
    let (locked,editable)=match stage{
        Stage::Joint=>{
            let model=source_request(r)?;let typed:prop::Scenario=parse(&model)?;
            if typed.cases.is_empty(){return Err("joint analysis requires explicit manufacturing cases".into())}
            (json!({"model":model}),json!({"datum_systems":[],"checks":[],"observations":[]}))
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
                Stage::Specification=>{
                    let a:joint::Request=parse(&analysis)?;
                    let bounds:Vec<_>=a.checks.iter().map(|c|json!({"check_id":c.id,"allowed_base_mm":[null,null],"change_weight_per_mm":null,"source":""})).collect();
                    let limits:Vec<_>=a.checks.iter().map(|c|json!({"check_id":c.id,"base_mm":null})).collect();
                    (json!({"analysis":analysis}),json!({"reviewer":"","policy_source":"","minimum_finite_pass_fraction":null,"maximum_unknown_fraction":null,
                        "bounds":bounds,"candidates":[{"id":"","source":"","limits":limits}]}))
                }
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
    let request=Value::Object(request);
    // Only schema validation here; the original CLI remains the numerical and
    // engineering validation authority, including case and face identities.
    match draft.stage{
        Stage::Joint=>{let _:joint::Request=parse(&request)?;}
        Stage::CommonDatum=>{let _:groups::Request=parse(&request)?;}
        Stage::Pattern=>{let _:pattern::Request=parse(&request)?;}
        Stage::Specification=>{let _:specs::Request=parse(&request)?;}
        Stage::IndividualProcess|Stage::PatternProcess=>{let _:plan::Request=parse(&request)?;}
        Stage::Intake=>{let _:intake::Request=parse(&request)?;}
        Stage::Evaluate=>{let _:routes::Request=parse(&request)?;}
    }
    Ok(request)
}
pub fn read(path:&Path)->Result<(Handoff,Stamp),String>{
    let before=stamp(path)?;let draft=read_json(path,MAX_JSON)?;
    if stamp(path)?!=before{return Err("handoff changed while reading".into())}
    Ok((draft,before))
}
