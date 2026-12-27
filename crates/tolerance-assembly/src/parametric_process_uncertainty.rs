//! Scenario-wise manufacturing model uncertainty over one reviewed B-Rep.
//! No fitted correlation, mixture probability, or physical yield prediction.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_quality as quality,parametric_pose,parametric_propagation::{Scenario,Model}};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProcessScenario{
    pub id:String,pub engineering_evidence:String,pub process:quality::ProcessInput,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TargetPolicy{pub measurement_id:String,pub minimum_pass_fraction:f64}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Scenario,pub alternatives:Vec<ProcessScenario>,pub targets:Vec<TargetPolicy>,
    pub minimum_joint_pass_fraction:f64,pub max_unknown_fraction:f64,
    pub nominal_warm_start:bool,pub max_trace_records_per_model:usize,pub max_total_records:usize,
}
#[derive(Debug,Serialize)]
pub struct CaseTarget{pub measurement_id:String,pub pass_fraction_bounds:[f64;2],pub meets_policy:bool}
#[derive(Debug,Serialize)]
pub struct Alternative{
    pub id:String,pub engineering_evidence:String,pub unknown_fraction:f64,pub meets_sample_policy:bool,
    pub targets:Vec<CaseTarget>,pub quality:quality::Report,
}
#[derive(Debug,Serialize)]
pub struct Target{
    pub measurement_id:String,pub required_pass_fraction:f64,pub envelope_pass_fraction_bounds:[f64;2],
    pub lowest_lower_bound_model_id:String,pub highest_upper_bound_model_id:String,
    pub all_models_meet_target_policy:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub total_records:usize,
    pub joint_pass_fraction_envelope:[f64;2],pub joint_lowest_model_id:String,pub joint_highest_model_id:String,
    pub maximum_observed_unknown_fraction:f64,pub maximum_unknown_model_id:String,
    pub all_models_meet_sample_policy:bool,pub targets:Vec<Target>,pub alternatives:Vec<Alternative>,
}
fn fraction(v:f64)->bool{v.is_finite()&&(0.0..=1.0).contains(&v)}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let s=&r.model;let n=s.variables.len();let m=s.measurements.len();
    if !(2..=16).contains(&r.alternatives.len())||!(1..=48).contains(&n)||!(1..=32).contains(&m)||
        !s.cases.is_empty()||r.targets.len()!=m||!fraction(r.minimum_joint_pass_fraction)||!fraction(r.max_unknown_fraction)||
        !(1..=8192).contains(&r.max_total_records)||r.max_trace_records_per_model>128{
        return Err("invalid process uncertainty policy; scenario cases must be empty".into())
    }
    for (p,t) in r.targets.iter().zip(&s.measurements){if p.measurement_id!=t.id||!fraction(p.minimum_pass_fraction){
        return Err("invalid process uncertainty target policy".into())
    }}
    let mut ids=BTreeSet::new();let mut total=0usize;
    for a in &r.alternatives{
        if a.id.trim().is_empty()||!ids.insert(a.id.as_str())||a.engineering_evidence.trim().is_empty(){
            return Err("duplicate or undocumented alternative process model".into())
        }
        let meta=a.process.metadata()?;
        if !(1..=4096).contains(&meta.records){return Err("invalid alternative record count".into())}
        total=total.checked_add(meta.records).ok_or("alternative sample count overflow")?;
    }
    if total>r.max_total_records||total.saturating_mul(n).saturating_mul(m)>10_000_000{
        return Err("combined process uncertainty record budget exceeded".into())
    }
    // Apply the existing nonlinear budget to the combined search, not merely
    // to each individual process evaluation.
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let planned=r.alternatives.len().saturating_add(total.saturating_mul(if r.nominal_warm_start{2}else{1}));
    Model::new(exchange,s,planned)?;
    let mut alternatives=Vec::new();let mut actual=0usize;
    for a in &r.alternatives{
        let q=quality::evaluate_parts(exchange,s,&a.process,r.nominal_warm_start,r.max_trace_records_per_model)?;
        let count=q.process.records;actual+=count;
        let unknown=q.out_of_box+q.unresolved_in_box;
        let unknown_fraction=unknown as f64/count as f64;
        if q.measurements.len()!=m{return Err("process uncertainty target inventory mismatch".into())}
        let mut targets=Vec::new();
        for (t,p) in q.measurements.iter().zip(&r.targets){
            if t.id!=p.measurement_id||t.observed_out_of_limits>q.locally_resolved{return Err("invalid alternative target result".into())}
            let pass=q.locally_resolved-t.observed_out_of_limits;
            let bounds=[pass as f64/count as f64,(pass+unknown) as f64/count as f64];
            targets.push(CaseTarget{measurement_id:t.id.clone(),pass_fraction_bounds:bounds,meets_policy:bounds[0]>=p.minimum_pass_fraction});
        }
        let nominal_ok=q.nominal.measurements.as_ref().is_some_and(|v|v.len()==m&&v.iter().all(|v|v.within_limits));
        let meets=nominal_ok&&q.all_records_pass_fraction_bounds[0]>=r.minimum_joint_pass_fraction&&unknown_fraction<=r.max_unknown_fraction&&targets.iter().all(|t|t.meets_policy);
        alternatives.push(Alternative{id:a.id.clone(),engineering_evidence:a.engineering_evidence.clone(),unknown_fraction,meets_sample_policy:meets,targets,quality:q});
    }
    if actual!=total{return Err("process uncertainty record count changed".into())}
    let low=alternatives.iter().min_by(|a,b|a.quality.all_records_pass_fraction_bounds[0].total_cmp(&b.quality.all_records_pass_fraction_bounds[0])).ok_or("missing alternative")?;
    let high=alternatives.iter().max_by(|a,b|a.quality.all_records_pass_fraction_bounds[1].total_cmp(&b.quality.all_records_pass_fraction_bounds[1])).ok_or("missing alternative")?;
    let unk=alternatives.iter().max_by(|a,b|a.unknown_fraction.total_cmp(&b.unknown_fraction)).ok_or("missing alternative")?;
    let mut targets=Vec::new();
    for (i,p) in r.targets.iter().enumerate(){
        let a=alternatives.iter().min_by(|a,b|a.targets[i].pass_fraction_bounds[0].total_cmp(&b.targets[i].pass_fraction_bounds[0])).ok_or("missing target alternative")?;
        let b=alternatives.iter().max_by(|a,b|a.targets[i].pass_fraction_bounds[1].total_cmp(&b.targets[i].pass_fraction_bounds[1])).ok_or("missing target alternative")?;
        targets.push(Target{measurement_id:p.measurement_id.clone(),required_pass_fraction:p.minimum_pass_fraction,
            envelope_pass_fraction_bounds:[a.targets[i].pass_fraction_bounds[0],b.targets[i].pass_fraction_bounds[1]],
            lowest_lower_bound_model_id:a.id.clone(),highest_upper_bound_model_id:b.id.clone(),
            all_models_meet_target_policy:alternatives.iter().all(|q|q.targets[i].meets_policy)});
    }
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Independent scenario evaluations on the same reviewed geometry, manufacturing domain and functional limits. Process distributions, correlations and records are explicitly supplied. Envelope spans finite scenario pass bounds; no weights, pooled probability, inferred correlation or certified production yield. All-model qualification refers only to these supplied alternatives.",
        total_records:total,joint_pass_fraction_envelope:[low.quality.all_records_pass_fraction_bounds[0],high.quality.all_records_pass_fraction_bounds[1]],
        joint_lowest_model_id:low.id.clone(),joint_highest_model_id:high.id.clone(),maximum_observed_unknown_fraction:unk.unknown_fraction,maximum_unknown_model_id:unk.id.clone(),
        all_models_meet_sample_policy:alternatives.iter().all(|a|a.meets_sample_policy),targets,alternatives})
}
