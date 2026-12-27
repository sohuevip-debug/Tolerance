//! Plan external observation acquisition for selected explicit process levels.
//! Uses existing joint record generators and signed scale semantics. Does not
//! solve an assembly, synthesize measured geometry, or approve a route.
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use tolerance_core::process_records::Metadata;
use crate::{parametric_allocation as allocation,parametric_quality as quality,parametric_propagation as prop,
    parametric_pose,parametric_gdt_process_options as options,parametric_route_allocation as cost,parametric_joint_gdt as joint};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Candidate{
    pub id:String,pub process_evidence:String,pub cost_evidence:String,pub level_ids:Vec<String>,
    /// Explicit recurring cost excluding catalog costs and lot setup.
    pub base_recurring_cost_per_started_unit:f64,pub setup_cost_per_lot:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    /// Fixed shared model, empty cases and observations; no previous-case continuation.
    pub analysis:options::Analysis,pub process:quality::ProcessInput,pub catalogs:Vec<allocation::Catalog>,
    pub candidates:Vec<Candidate>,pub baseline_route_id:String,pub planner:String,pub planning_evidence:String,
    pub cost_unit:String,pub lot_size:usize,pub objective:cost::Objective,
    pub minimum_joint_pass_fraction:f64,pub maximum_unknown_fraction:f64,pub targets:Vec<options::TargetPolicy>,
    pub maximum_records_per_candidate:usize,
}
#[derive(Debug,Serialize)]
pub struct PlannedRecord{
    pub case_id:String,pub source_record_index:usize,pub base_offsets:Vec<f64>,
    /// None for numerical overflow; these records remain outside the analysis domain.
    pub scaled_offsets:Option<Vec<f64>>,pub outside_variable_ids:Vec<String>,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct CandidatePlan{
    pub id:String,pub choices:Vec<allocation::Choice>,pub records:Vec<PlannedRecord>,pub in_domain_records:usize,pub unrepresented_records:usize,
    pub recurring_cost_per_started_unit:f64,
}
#[derive(Debug,Serialize)]
pub struct ObservationRequest{
    pub case_id:String,pub expected_variable_values:Vec<f64>,pub same_case_evidence:String,
    pub locators:Vec<Value>,pub checks:Vec<Value>,
    pub required_locator_datum_ids:Vec<String>,pub required_check_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub planner:String,pub planning_evidence:String,
    pub variable_order:Vec<String>,pub process:Metadata,pub candidates:Vec<CandidatePlan>,
    pub observation_requests:Vec<ObservationRequest>,pub evaluation_template:Value,
    pub requires_external_observations:bool,pub requires_engineering_confirmation:bool,
}
fn present(v:&str)->bool{!v.trim().is_empty()}
fn fraction(v:f64)->bool{v.is_finite()&&(0.0..=1.0).contains(&v)}
pub fn plan(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let j=r.analysis.joint();let model=&j.model;
    if !model.cases.is_empty()||!j.observations.is_empty()||model.continuation||
        !(2..=16).contains(&r.candidates.len())||r.catalogs.len()!=model.variables.len()||
        !(1..=128).contains(&r.maximum_records_per_candidate)||!present(&r.planner)||!present(&r.planning_evidence)||
        !present(&r.cost_unit)||!(1..=100_000_000).contains(&r.lot_size)||!fraction(r.minimum_joint_pass_fraction)||!fraction(r.maximum_unknown_fraction){
        return Err("invalid process observation plan; require an empty reviewed case model and independent starts".into())
    }
    if !(1..=16).contains(&j.datum_systems.len())||!(1..=32).contains(&j.checks.len()){return Err("invalid GD&T planning inventory".into())}
    parametric_pose::validate_scenario(exchange,&model.assembly)?;
    // Structural validation only; do not call Model::solve.
    let _checked=prop::Model::new(exchange,model,1)?;
    for (c,v) in r.catalogs.iter().zip(&model.variables){allocation::validate_catalog(c,&v.id)?}
    let ids:Vec<_>=model.variables.iter().map(|v|v.id.clone()).collect();
    let meta=r.process.metadata()?;
    if meta.records==0||meta.records>r.maximum_records_per_candidate||meta.records.saturating_mul(r.candidates.len())>128{
        return Err("selected configurations exceed the explicit 128-case acquisition budget".into())
    }
    let mut names=BTreeSet::new();
    for c in &r.candidates{
        if !present(&c.id)||!names.insert(c.id.as_str())||!present(&c.process_evidence)||!present(&c.cost_evidence)||c.level_ids.len()!=ids.len()||
            !cost::cost(c.base_recurring_cost_per_started_unit)||!cost::cost(c.setup_cost_per_lot){return Err("invalid planned process option".into())}
        for (id,cat) in c.level_ids.iter().zip(&r.catalogs){
            if !cat.levels.iter().any(|l|l.id==*id){return Err("planned option references unknown catalog level".into())}
        }
    }
    let base=r.candidates.iter().find(|c|c.id==r.baseline_route_id).ok_or("missing baseline process option")?;
    if base.level_ids.iter().zip(&r.catalogs).any(|(id,cat)|!cat.levels.iter().any(|l|l.id==*id&&l.offset_scale==1.0)){
        return Err("baseline process plan must use the explicit scale-one level of every catalog".into())
    }
    let mut raw=Vec::new();
    let process=r.process.visit(&ids,r.maximum_records_per_candidate,|x|{
        if x.len()!=ids.len()||x.iter().any(|v|!v.is_finite()){return Err("invalid joint source record".into())}
        raw.push(x.to_vec());Ok(())
    })?;
    if raw.len()!=meta.records||raw.len()!=process.records{return Err("process record accounting mismatch".into())}
    let mut cases=Vec::<prop::Case>::new();let mut routes=Vec::new();let mut candidates=Vec::new();let mut requests=Vec::new();
    for (i,c) in r.candidates.iter().enumerate(){
        let mut choices=Vec::new();
        for ((id,cat),v) in c.level_ids.iter().zip(&r.catalogs).zip(&model.variables){
            let level=cat.levels.iter().find(|l|l.id==*id).ok_or("missing selected level")?.clone();
            choices.push(allocation::Choice{variable_id:v.id.clone(),level,reviewed_domain:[v.lower,v.upper]});
        }
        let recurring=c.base_recurring_cost_per_started_unit+choices.iter().map(|c|c.level.cost_per_unit).sum::<f64>();
        if !cost::cost(recurring){return Err("combined recurring cost exceeds reviewed numeric domain".into())}
        let mut records=Vec::new();let mut case_ids=Vec::new();let mut unknown=0usize;
        for (k,x) in raw.iter().enumerate(){
            let values=allocation::scaled_values(x,&choices);
            let outside:Vec<_>=values.iter().zip(&model.variables).filter(|(x,v)|!x.is_finite()||**x<v.lower||**x>v.upper).map(|(_,v)|v.id.clone()).collect();
            let case_id=format!("process/{i}/{k}");
            let status=if outside.is_empty(){
                case_ids.push(case_id.clone());cases.push(prop::Case{id:case_id.clone(),values:values.clone()});
                requests.push(ObservationRequest{case_id:case_id.clone(),expected_variable_values:values.clone(),same_case_evidence:String::new(),
                    locators:Vec::new(),checks:Vec::new(),required_locator_datum_ids:j.datum_systems.iter().filter(|d|matches!(&d.mode,joint::DatumMode::Observed321{..})).map(|d|d.id.clone()).collect(),
                    required_check_ids:j.checks.iter().map(|c|c.id.clone()).collect()});
                "awaiting_external_observations"
            }else{unknown+=1;"outside_reviewed_domain"};
            records.push(PlannedRecord{case_id,source_record_index:k,base_offsets:x.clone(),scaled_offsets:values.iter().all(|x|x.is_finite()).then_some(values),
                outside_variable_ids:outside,status});
        }
        if case_ids.is_empty(){return Err(format!("candidate {} has no in-domain records; revise reviewed planning inputs",c.id))}
        routes.push(json!({"id":c.id,"process_evidence":c.process_evidence,"cost_evidence":c.cost_evidence,"case_ids":case_ids,
            "unrepresented_records":unknown,"unrepresented_evidence":if unknown>0{Some("Generated signed offsets outside the reviewed model domain; not classified as failures.")}else{None},
            "recurring_cost_per_started_unit":recurring,"setup_cost_per_lot":c.setup_cost_per_lot}));
        candidates.push(CandidatePlan{id:c.id.clone(),choices,records,in_domain_records:raw.len()-unknown,unrepresented_records:unknown,recurring_cost_per_started_unit:recurring});
    }
    let mut analysis=serde_json::to_value(&r.analysis).map_err(|e|e.to_string())?;
    let request=analysis.get_mut("request").ok_or("missing serialized analysis request")?;
    let j=if analysis_kind_pattern(&r.analysis){request.get_mut("analysis").ok_or("missing serialized joint request")?}else{request};
    j["model"]["cases"]=serde_json::to_value(&cases).map_err(|e|e.to_string())?;
    // Keep observations empty, not placeholder measured points. Engineering
    // reviewer and comparability evidence must be explicitly supplied later.
    let template=json!({"analysis":analysis,"routes":routes,"baseline_route_id":r.baseline_route_id,"reviewer":"",
        "comparability_evidence":"","cost_unit":r.cost_unit,"lot_size":r.lot_size,"objective":r.objective,
        "minimum_joint_pass_fraction":r.minimum_joint_pass_fraction,"maximum_unknown_fraction":r.maximum_unknown_fraction,"targets":r.targets});
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Existing joint process generator and signed nominal-zero scale semantics; selected finite catalog configurations only. Each in-domain offset vector requests independently acquired observations; no synthetic geometry or route qualification. Outside-domain records remain explicit unknowns. The evaluation template intentionally requires reviewer, comparability evidence and external observations.",
        planner:r.planner.clone(),planning_evidence:r.planning_evidence.clone(),variable_order:ids,process,candidates,
        observation_requests:requests,evaluation_template:template,requires_external_observations:true,requires_engineering_confirmation:true})
}
fn analysis_kind_pattern(a:&options::Analysis)->bool{matches!(a,options::Analysis::Pattern{..})}
