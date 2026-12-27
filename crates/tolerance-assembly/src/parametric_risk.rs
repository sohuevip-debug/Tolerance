//! Separate descriptive model risk from process capability based on actual
//! reviewed measurement subgroups. Never infer stability or normality from
//! simulated assembly samples.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::process_records::Moments;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::parametric_quality as quality;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Subgroup{
    pub id:String,pub values_mm:Vec<f64>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CapabilityInput{
    pub measurement_id:String,pub source:String,
    /// Explicit engineering mapping to the exact reviewed functional target.
    pub target_equivalence_evidence:String,
    /// These are supplied evidence, not verified by this module.
    pub stability_evidence:Option<String>,pub distribution_evidence:Option<String>,
    pub subgroups:Vec<Subgroup>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TargetPolicy{
    pub measurement_id:String,pub minimum_pass_fraction:f64,
    pub minimum_measured_cpk:Option<f64>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub quality:quality::Scenario,pub targets:Vec<TargetPolicy>,
    pub minimum_joint_pass_fraction:f64,pub maximum_unknown_fraction:f64,
    pub capability_data:Vec<CapabilityInput>,
}
#[derive(Debug,Serialize)]
pub struct Indices{pub spread:f64,pub centered:f64}
fn indices(limits:[f64;2],mean:f64,sigma:f64)->Option<Indices>{
    if !sigma.is_finite()||sigma<=0.0||limits[1]<=limits[0]{return None}
    let spread=(limits[1]-limits[0])/(6.0*sigma);
    let centered=((limits[1]-mean).min(mean-limits[0]))/(3.0*sigma);
    (spread.is_finite()&&centered.is_finite()).then_some(Indices{spread,centered})
}
#[derive(Debug,Serialize)]
pub struct MeasuredCapability{
    pub source:String,pub target_equivalence_evidence:String,
    pub stability_evidence:Option<String>,pub distribution_evidence:Option<String>,
    pub sample_count:usize,pub subgroup_count:usize,pub pooled_degrees_of_freedom:usize,
    pub mean_mm:f64,pub overall_sigma_mm:Option<f64>,pub pooled_within_sigma_mm:Option<f64>,
    pub pp_ppk:Option<Indices>,pub cp_cpk:Option<Indices>,
    pub observed_below:usize,pub observed_above:usize,pub status:&'static str,
}
fn present(s:&str)->bool{!s.trim().is_empty()}
fn fraction(v:f64)->bool{v.is_finite()&&(0.0..=1.0).contains(&v)}
fn measured(data:&CapabilityInput,limits:[f64;2])->Result<MeasuredCapability,String>{
    if !present(&data.source)||!present(&data.target_equivalence_evidence)||!(2..=512).contains(&data.subgroups.len()){
        return Err("capability requires reviewed source, target mapping and at least two subgroups".into())
    }
    let mut ids=BTreeSet::new();let mut total=Moments::default();let mut df=0usize;let mut ss=0.0;
    let mut below=0usize;let mut above=0usize;
    for g in &data.subgroups{
        if !present(&g.id)||!ids.insert(&g.id)||!(2..=100).contains(&g.values_mm.len())||total.count()+g.values_mm.len()>20_000{
            return Err("invalid or oversized measurement subgroup".into())
        }
        let mut group=Moments::default();
        for &x in &g.values_mm{
            group.add(x)?;total.add(x)?;
            if x<limits[0]{below+=1;}else if x>limits[1]{above+=1;}
        }
        let d=group.count()-1;
        let sd=group.sigma().ok_or("missing subgroup variation")?;
        ss+=sd*sd*d as f64;df+=d;
    }
    if !ss.is_finite(){return Err("pooled within-subgroup variation overflow".into())}
    let within=(ss/df as f64).sqrt();let mean=total.mean().ok_or("missing subgroup mean")?;
    let overall=total.sigma();
    let pp=overall.and_then(|s|indices(limits,mean,s));
    let assumptions=data.stability_evidence.as_deref().is_some_and(present)&&data.distribution_evidence.as_deref().is_some_and(present);
    let cp=if assumptions{indices(limits,mean,within)}else{None};
    let status=if !assumptions{"cp_cpk_withheld_missing_stability_or_distribution_evidence"}
        else if cp.is_none(){"cp_cpk_undefined_zero_variation_or_width"}
        else{"cp_cpk_computed_using_supplied_assumptions_not_independently_validated"};
    Ok(MeasuredCapability{source:data.source.clone(),target_equivalence_evidence:data.target_equivalence_evidence.clone(),
        stability_evidence:data.stability_evidence.clone(),distribution_evidence:data.distribution_evidence.clone(),
        sample_count:total.count(),subgroup_count:data.subgroups.len(),pooled_degrees_of_freedom:df,mean_mm:mean,
        overall_sigma_mm:overall,pooled_within_sigma_mm:Some(within),pp_ppk:pp,cp_cpk:cp,
        observed_below:below,observed_above:above,status})
}
#[derive(Debug,Serialize)]
pub struct TargetRisk{
    pub measurement_id:String,pub limits_mm:[f64;2],
    pub resolved_below:usize,pub resolved_above:usize,pub exclusive_failure_records:usize,
    pub pass_fraction_bounds:[f64;2],pub required_pass_fraction:f64,
    pub pass_policy_shortfall:f64,pub nominal_within_limits:Option<bool>,
    /// Spread/center summary using model output's overall standard deviation;
    /// not Cp/Cpk or independently measured process capability.
    pub descriptive_model_spread_indices:Option<Indices>,
    pub model_statistics_conditional_on_resolution:bool,
    pub measured_capability:Option<MeasuredCapability>,
    pub minimum_measured_cpk:Option<f64>,pub measured_cpk_requirement_met:Option<bool>,
    pub risk_flags:Vec<&'static str>,
}
#[derive(Debug,Serialize)]
pub struct FailurePair{
    pub a:String,pub b:String,pub cofailed_records:usize,
    pub fraction_of_failed_union:f64,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub quality:quality::Report,pub targets:Vec<TargetRisk>,
    pub failure_pairs:Vec<FailurePair>,pub unknown_fraction:f64,
    pub minimum_joint_pass_fraction:f64,pub maximum_unknown_fraction:f64,
    pub joint_pass_shortfall:f64,pub unknown_fraction_excess:f64,
    pub meets_reviewed_risk_policy:bool,
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let model=&r.quality.model;
    if r.targets.len()!=model.measurements.len()||r.capability_data.len()>model.measurements.len()||
        !fraction(r.minimum_joint_pass_fraction)||!fraction(r.maximum_unknown_fraction){
        return Err("invalid parametric risk policy".into())
    }
    for (p,m) in r.targets.iter().zip(&model.measurements){
        if p.measurement_id!=m.id||!fraction(p.minimum_pass_fraction)||
            p.minimum_measured_cpk.is_some_and(|v|!v.is_finite()||v<0.0){
            return Err("target risk policy order or threshold invalid".into())
        }
    }
    let mut capability_ids=BTreeSet::new();
    for d in &r.capability_data{
        if !capability_ids.insert(&d.measurement_id)||!model.measurements.iter().any(|m|m.id==d.measurement_id){
            return Err("duplicate or unknown measured capability target".into())
        }
    }
    let q=quality::evaluate(exchange,&r.quality)?;
    let total=q.process.records as f64;let unknown=q.out_of_box+q.unresolved_in_box;
    let unknown_fraction=unknown as f64/total;
    let mut targets=Vec::new();
    for (i,(m,p)) in q.measurements.iter().zip(&r.targets).enumerate(){
        let passed=q.locally_resolved-m.observed_out_of_limits;
        let bounds=[passed as f64/total,(passed+unknown) as f64/total];
        let shortfall=(p.minimum_pass_fraction-bounds[0]).max(0.0);
        let measured=r.capability_data.iter().find(|d|d.measurement_id==m.id).map(|d|measured(d,m.limits_mm)).transpose()?;
        let cpk_met=p.minimum_measured_cpk.map(|v|measured.as_ref().and_then(|d|d.cp_cpk.as_ref()).is_some_and(|i|i.centered>=v));
        let nominal=q.nominal.measurements.as_ref().and_then(|v|v.get(i)).map(|v|v.within_limits);
        let mut flags=Vec::new();
        if nominal!=Some(true){flags.push("nominal_out_of_limits_or_unresolved")}
        if shortfall>0.0{flags.push("conservative_pass_shortfall")}
        if unknown>0{flags.push("unknown_records_present")}
        if m.observed_below_limit>0{flags.push("observed_lower_limit_violation")}
        if m.observed_above_limit>0{flags.push("observed_upper_limit_violation")}
        if cpk_met==Some(false){flags.push("measured_cpk_missing_or_below_requirement")}
        targets.push(TargetRisk{measurement_id:m.id.clone(),limits_mm:m.limits_mm,resolved_below:m.observed_below_limit,
            resolved_above:m.observed_above_limit,exclusive_failure_records:m.exclusive_failure_records,
            pass_fraction_bounds:bounds,required_pass_fraction:p.minimum_pass_fraction,pass_policy_shortfall:shortfall,
            nominal_within_limits:nominal,descriptive_model_spread_indices:m.observed_mean_mm.zip(m.observed_sample_sigma_mm)
                .and_then(|(mean,sigma)|indices(m.limits_mm,mean,sigma)),
            model_statistics_conditional_on_resolution:unknown>0,measured_capability:measured,
            minimum_measured_cpk:p.minimum_measured_cpk,measured_cpk_requirement_met:cpk_met,risk_flags:flags});
    }
    let mut pairs=Vec::new();
    for i in 0..q.measurements.len(){for j in i+1..q.measurements.len(){
        let n=q.resolved_failure_cooccurrence[i][j];if n==0{continue}
        let union=q.measurements[i].observed_out_of_limits+q.measurements[j].observed_out_of_limits-n;
        pairs.push(FailurePair{a:q.measurements[i].id.clone(),b:q.measurements[j].id.clone(),
            cofailed_records:n,fraction_of_failed_union:n as f64/union as f64});
    }}
    pairs.sort_by(|a,b|b.cofailed_records.cmp(&a.cofailed_records).then(a.a.cmp(&b.a)).then(a.b.cmp(&b.b)));
    targets.sort_by(|a,b|b.pass_policy_shortfall.total_cmp(&a.pass_policy_shortfall)
        .then((b.resolved_below+b.resolved_above).cmp(&(a.resolved_below+a.resolved_above))).then(a.measurement_id.cmp(&b.measurement_id)));
    let shortfall=(r.minimum_joint_pass_fraction-q.all_records_pass_fraction_bounds[0]).max(0.0);
    let excess=(unknown_fraction-r.maximum_unknown_fraction).max(0.0);
    let meets=shortfall==0.0&&excess==0.0&&targets.iter().all(|t|t.pass_policy_shortfall==0.0&&
        t.nominal_within_limits==Some(true)&&t.measured_cpk_requirement_met!=Some(false));
    Ok(Report{document_key:q.document_key.clone(),basis:"Local model sample risk and separately supplied actual measurement subgroup capability. Cp/Cpk use pooled within-subgroup sample variance and explicit stability/distribution evidence; evidence is not independently verified. Unknown simulations are not scrap; overlaps are not causal attribution.",
        quality:q,targets,failure_pairs:pairs,unknown_fraction,minimum_joint_pass_fraction:r.minimum_joint_pass_fraction,
        maximum_unknown_fraction:r.maximum_unknown_fraction,joint_pass_shortfall:shortfall,unknown_fraction_excess:excess,
        meets_reviewed_risk_policy:meets})
}
