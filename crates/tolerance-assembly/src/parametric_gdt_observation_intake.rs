//! Join separately submitted route observation batches into the reviewed case
//! plan by exact case ID and signed offset vector. No solving or auto-approval.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_gdt_process_options as options,parametric_joint_gdt as joint};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Batch{pub route_id:String,pub acquisition_source:String,pub records:Vec<joint::Observations>}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub template:options::Request,pub reviewer:String,pub comparability_evidence:String,
    pub batches:Vec<Batch>,
}
#[derive(Debug,Serialize)]
pub struct Coverage{
    pub case_id:String,pub route_id:String,pub acquisition_source:Option<String>,
    pub missing_check_ids:Vec<String>,pub missing_locator_ids:Vec<String>,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub reviewer:String,pub routes:Vec<String>,
    pub coverage:Vec<Coverage>,pub complete_records:usize,pub incomplete_records:usize,pub unrepresented_records:usize,
    pub evaluation_request:options::Request,pub requires_engineering_confirmation:bool,
}
pub fn prepare(exchange:&Exchange,mut r:Request)->Result<Report,String>{
    if r.reviewer.trim().is_empty()||r.comparability_evidence.trim().is_empty()||r.batches.len()>16||
        !r.template.analysis.joint().observations.is_empty()||
        !r.template.reviewer.trim().is_empty()||!r.template.comparability_evidence.trim().is_empty(){
        return Err("intake requires the blank evaluation template and explicit new reviewer/comparability evidence".into())
    }
    if r.template.analysis.joint().model.assembly.document_key!=exchange.document_key{return Err("stale process observation plan document".into())}
    r.template.reviewer=r.reviewer.clone();r.template.comparability_evidence=r.comparability_evidence;
    options::validate_route_membership(&r.template)?;
    let mut route_ids=BTreeSet::new();let mut sources=BTreeMap::new();let mut records=Vec::new();
    for b in r.batches{
        let route=r.template.routes.iter().find(|a|a.id==b.route_id).ok_or("unknown observation batch route")?;
        if !route_ids.insert(b.route_id)||b.acquisition_source.trim().is_empty()||b.records.len()>route.case_ids.len(){
            return Err("invalid or duplicate route observation batch".into())
        }
        for mut o in b.records{
            if !route.case_ids.contains(&o.case_id)||sources.insert(o.case_id.clone(),b.acquisition_source.clone()).is_some()||o.same_case_evidence.trim().is_empty(){
                return Err("observation belongs to another route, repeats a case or lacks evidence".into())
            }
            o.same_case_evidence=format!("{} | acquisition batch: {}",o.same_case_evidence,b.acquisition_source);
            records.push(o);
        }
    }
    r.template.analysis.joint_mut().observations=records;
    let j=r.template.analysis.joint();
    let idx=joint::observation_index(j)?;
    let mut complete=0;let mut coverage=Vec::new();
    for route in &r.template.routes{
        for id in &route.case_ids{
            let o=idx.get(id.as_str()).copied();
            let missing_check_ids:Vec<_>=j.checks.iter().filter(|k|!o.is_some_and(|o|o.checks.iter().any(|v|v.check_id==k.id))).map(|k|k.id.clone()).collect();
            let missing_locator_ids:Vec<_>=j.datum_systems.iter().filter(|d|matches!(&d.mode,joint::DatumMode::Observed321{..})&&
                !o.is_some_and(|o|o.locators.iter().any(|l|l.datum_system_id==d.id))).map(|d|d.id.clone()).collect();
            let status=if o.is_some()&&missing_check_ids.is_empty()&&missing_locator_ids.is_empty(){complete+=1;"acquisition_fields_present"}else{"missing_acquisition_evidence"};
            coverage.push(Coverage{case_id:id.clone(),route_id:route.id.clone(),acquisition_source:sources.get(id).cloned(),missing_check_ids,missing_locator_ids,status});
        }
    }
    let incomplete=coverage.len()-complete;
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Identity and field-coverage intake only. Case vector, route membership, finite observation shape and explicit sources validated; no physical verification, solver, standards qualification or authorization. Missing records remain unknown in later evaluation.",
        reviewer:r.reviewer,routes:r.template.routes.iter().map(|q|q.id.clone()).collect(),coverage,complete_records:complete,incomplete_records:incomplete,
        unrepresented_records:r.template.routes.iter().map(|r|r.unrepresented_records).sum(),evaluation_request:r.template,requires_engineering_confirmation:true})
}
