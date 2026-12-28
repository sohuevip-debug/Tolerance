//! Native solid-common result contract. Counts and pose echoes are checked
//! independently; a revision label alone is not source-file provenance.
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Summary{
    pub status:String,pub eligible_occurrences:usize,pub posed_occurrences:usize,
    pub eligible_pairs:u64,pub evaluated_pairs:u64,pub unexamined_pairs:u64,
    pub failed_pairs:u64,pub above_threshold_pairs:u64,pub same_owner_pairs_excluded:u64,
    pub skipped_occurrences:usize,pub uncovered_viewport_models:u64,
    pub max_common_volume_mm3:Option<f64>,pub complete_eligible_pair_coverage:bool,
}
fn name(v:&Value)->Result<&str,String>{v.as_str().filter(|x|!x.trim().is_empty()).ok_or_else(||"missing nonempty string".into())}
fn count(v:&Value)->Result<u64,String>{v.as_u64().ok_or_else(||"missing nonnegative integer count".into())}
fn flag(v:&Value)->Result<bool,String>{v.as_bool().ok_or_else(||"missing boolean flag".into())}
fn vector(v:&Value)->Result<[f64;3],String>{
    let a=v.as_array().ok_or("missing pose vector")?;
    if a.len()!=3{return Err("invalid pose vector length".into())}
    let mut out=[0.0_f64;3];for i in 0..3{
        out[i]=a[i].as_f64().ok_or("nonnumeric pose vector")?;
        if !out[i].is_finite()||out[i].abs()>1e12{return Err("pose vector outside numeric domain".into())}
    }Ok(out)
}
pub fn validate_request(r:&Value)->Result<&str,String>{
    let key=name(&r["document_key"])?;let threshold=r["volume_threshold_mm3"].as_f64().ok_or("missing volume threshold")?;
    let budget=count(&r["max_pairs"])?;
    if !threshold.is_finite()||threshold<=0.||budget==0||budget>10_000{return Err("invalid native interference policy".into())}
    if let Some(id)=r.get("request_id"){if name(id)?.len()>256{return Err("request identity too long".into())}}
    let mut keys=BTreeSet::new();let entries=r["parts"].as_array().ok_or("missing parts array")?;
    if entries.len()>64{return Err("native pose budget exceeded".into())}
    for p in entries{
        let k=name(&p["occurrence_key"])?;if !keys.insert(k){return Err("duplicate native pose occurrence".into())}
        vector(&p["pose"]["pivot_mm"])?;vector(&p["pose"]["translation_mm"])?;
        let v=vector(&p["pose"]["rotation_vector_rad"])?;
        if v[0].hypot(v[1]).hypot(v[2])>std::f64::consts::PI{return Err("rotation magnitude exceeds pi".into())}
    }Ok(key)
}
pub fn request(document_key:&str,id:&str,parts:Value,threshold:f64,budget:u64)->Result<Value,String>{
    let r=json!({"document_key":document_key,"request_id":id,"parts":parts,"volume_threshold_mm3":threshold,"max_pairs":budget});
    validate_request(&r)?;Ok(r)
}
/// Strict v2 extension to the original schema v1 native envelope. Legacy
/// reports may be readable by stand-alone tools, but cannot become traced
/// desktop interference evidence.
pub fn validate_report(request:&Value,report:&Value)->Result<Summary,String>{
    let revision=validate_request(request)?;
    if report["schema_version"].as_u64()!=Some(1)||report["contract_revision"].as_u64()!=Some(2)||
        report["document_key"].as_str()!=Some(revision)||report["request_id"]!=request["request_id"]||
        request["request_id"].as_str().is_none()||report["requested_parts"]!=request["parts"]||
        report["requested_pair_budget"].as_u64()!=request["max_pairs"].as_u64()||
        report["volume_threshold_mm3"].as_f64()!=request["volume_threshold_mm3"].as_f64(){
        return Err("native interference request echo or contract mismatch; rebuild Drafton adapter".into())
    }
    name(&report["source"])?;
    let threshold=request["volume_threshold_mm3"].as_f64().ok_or("missing volume threshold")?;
    let budget=count(&request["max_pairs"])?;
    let mut poses=BTreeSet::new();for p in request["parts"].as_array().ok_or("missing parts")?{poses.insert(name(&p["occurrence_key"])?);}
    let eligible=report["eligible_occurrences"].as_array().ok_or("missing eligible occurrence list")?;
    if eligible.len()>100_000||count(&report["usable_occurrences"])?!=eligible.len() as u64{return Err("eligible occurrence count mismatch".into())}
    let mut owners=BTreeMap::<&str,u64>::new();let mut occurrences=BTreeMap::<&str,&str>::new();
    let mut applied=0;
    for e in eligible{
        let key=name(&e["occurrence_key"])?;let owner=name(&e["owner_key"])?;
        let (parent,id)=key.rsplit_once("/geometry/").ok_or("invalid canonical occurrence identity")?;
        if parent!=owner||id.parse::<u64>().is_err()||occurrences.insert(key,owner).is_some(){return Err("duplicate or ambiguous eligible occurrence identity".into())}
        let has_pose=flag(&e["pose_applied"])?;
        if has_pose!=poses.contains(key){return Err("native pose application coverage mismatch".into())}
        applied+=usize::from(has_pose);*owners.entry(owner).or_default()+=1;
    }
    if applied!=poses.len(){return Err("one or more requested poses not applied".into())}
    let(mut previous,mut expected,mut same)=(0u64,0u64,0u64);
    for n in owners.values(){expected+=previous* *n;same+=*n* n.saturating_sub(1)/2;previous+=*n;}
    if count(&report["eligible_pairs_expected"])?!=expected||count(&report["same_owner_pairs_excluded"])?!=same{
        return Err("native cross-owner pair accounting mismatch".into())
    }
    let pairs=report["pairs"].as_array().ok_or("missing native pair records")?;
    if pairs.len() as u64!=expected.min(budget){return Err("native pair coverage disagrees with budget".into())}
    let(mut failed,mut hits)=(0u64,0u64);let mut max=None::<f64>;let mut seen=BTreeSet::new();
    for row in pairs{
        let a=name(&row["a"])?;let b=name(&row["b"])?;
        let oa=occurrences.get(a).ok_or("unknown pair endpoint")?;let ob=occurrences.get(b).ok_or("unknown pair endpoint")?;
        if oa==ob||!seen.insert((a.min(b),a.max(b))){return Err("duplicate or same-owner native pair".into())}
        let status=name(&row["status"])?;
        if status=="not_evaluated"{
            name(&row["error"])?;
            if row.get("common_volume_mm3").is_some()||row.get("common_solid_count").is_some(){return Err("failed native pair claims volume".into())}
            failed+=1;continue
        }
        let v=row["common_volume_mm3"].as_f64().ok_or("missing common volume")?;
        let solids=count(&row["common_solid_count"])?;
        if !v.is_finite()||v<0.||solids==0&&v!=0.{return Err("invalid native common-solid result".into())}
        let expected_status=if v>threshold{hits+=1;"interference_above_threshold"}else if solids==0{"no_common_solid"}else{"common_volume_at_or_below_threshold"};
        if status!=expected_status{return Err("native pair status disagrees with volume threshold".into())}
        max=Some(max.map_or(v,|x|x.max(v)));
    }
    let skipped=report["skipped_occurrences"].as_array().ok_or("missing skipped records")?;
    let mut skipped_keys=BTreeSet::new();
    for e in skipped{let k=name(&e["occurrence_key"])?;name(&e["reason"])?;
        if occurrences.contains_key(k)||!skipped_keys.insert(k){return Err("invalid skipped occurrence accounting".into())}
    }
    let uncovered=count(&report["uncovered_viewport_models"])?;
    let examined=pairs.len() as u64;let truncated=examined<expected;
    if count(&report["failed_pairs"])?!=failed||count(&report["interference_pairs"])?!=hits||flag(&report["pair_budget_truncated"])?!=truncated{
        return Err("native pair totals inconsistent".into())
    }
    let complete=!truncated&&failed==0&&skipped.is_empty()&&uncovered==0&&examined>0;
    let status=if hits>0&&!complete{"interference_detected_incomplete_coverage"}else if !complete{"incomplete_interference_evaluation"}else if hits>0{"interference_detected"}else{"no_common_volume_above_threshold_for_eligible_pairs"};
    if flag(&report["complete_eligible_pair_coverage"])?!=complete||report["status"].as_str()!=Some(status){
        return Err("native summary disagrees with recomputed coverage".into())
    }
    Ok(Summary{status:status.into(),eligible_occurrences:eligible.len(),posed_occurrences:applied,eligible_pairs:expected,
        evaluated_pairs:examined-failed,unexamined_pairs:expected-examined,failed_pairs:failed,above_threshold_pairs:hits,
        same_owner_pairs_excluded:same,skipped_occurrences:skipped.len(),uncovered_viewport_models:uncovered,
        max_common_volume_mm3:max,complete_eligible_pair_coverage:complete})
}
