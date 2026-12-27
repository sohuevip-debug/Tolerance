//! Counterfactual specification comparison on unchanged reviewed observations.
//! Never reallocates manufacturing variation, revises PMI or predicts yield.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::parametric_joint_gdt as joint;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bound{
    pub check_id:String,pub allowed_base_mm:[f64;2],
    /// Explicit engineering preference per mm of absolute specification change.
    pub change_weight_per_mm:f64,pub source:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limit{pub check_id:String,pub base_mm:f64}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Candidate{pub id:String,pub source:String,pub limits:Vec<Limit>}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub analysis:joint::Request,pub reviewer:String,pub policy_source:String,
    pub minimum_finite_pass_fraction:f64,pub maximum_unknown_fraction:f64,
    pub bounds:Vec<Bound>,pub candidates:Vec<Candidate>,
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,Serialize)]
#[serde(rename_all="snake_case")]
pub enum Outcome{Pass,Fail,Unknown}
#[derive(Debug,Serialize)]
pub struct Case{pub case_id:String,pub outcome:Outcome,pub dimensional_result:Option<bool>,pub failed_check_ids:Vec<String>,pub unknown_check_ids:Vec<String>}
#[derive(Debug,Serialize)]
pub struct Target{
    pub check_id:String,pub feature:FaceKey,pub base_mm:f64,pub baseline_base_mm:f64,pub bound_mm:[f64;2],pub bound_source:String,
    pub observed_pass:usize,pub observed_fail:usize,pub unknown:usize,pub out_of_size:usize,
    pub largest_required_base_mm_where_size_valid:Option<f64>,pub controlling_case_id:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct OptionReport{
    pub id:String,pub source:String,pub targets:Vec<Target>,pub cases:Vec<Case>,
    pub passed:usize,pub failed:usize,pub unknown:usize,pub finite_pass_fraction_bounds:[f64;2],pub unknown_fraction:f64,
    pub weighted_absolute_change:f64,pub maximum_widening_mm:f64,pub policy_status:&'static str,
    pub observed_recoveries:usize,pub observed_regressions:usize,pub paired_unknown_cases:usize,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub policy_source:String,pub basis:&'static str,
    pub minimum_finite_pass_fraction:f64,pub maximum_unknown_fraction:f64,
    pub analysis:joint::Report,pub baseline:OptionReport,pub options:Vec<OptionReport>,
    pub lowest_change_qualified_id:Option<String>,pub requires_engineering_confirmation:bool,
}
fn finite_width(x:f64)->bool{x.is_finite()&&(0.0..=1e9).contains(&x)}
fn fraction(x:f64)->bool{x.is_finite()&&(0.0..=1.0).contains(&x)}
fn summarize(id:&str,source:&str,a:&joint::Request,report:&joint::Report,bounds:&BTreeMap<&str,&Bound>,limits:&BTreeMap<&str,f64>,r:&Request)->Result<OptionReport,String>{
    let mut targets=Vec::new();let mut weighted=0.0;let mut max_widening=0.0_f64;
    for k in &a.checks{
        let b=bounds[k.id.as_str()];let base=limits[k.id.as_str()];
        weighted+=(base-k.tolerance_mm).abs()*b.change_weight_per_mm;
        max_widening=max_widening.max(base-k.tolerance_mm);
        targets.push(Target{check_id:k.id.clone(),feature:k.feature.clone(),base_mm:base,baseline_base_mm:k.tolerance_mm,
            bound_mm:b.allowed_base_mm,bound_source:b.source.clone(),observed_pass:0,observed_fail:0,unknown:0,out_of_size:0,
            largest_required_base_mm_where_size_valid:None,controlling_case_id:None});
    }
    if !weighted.is_finite(){return Err("weighted specification change overflow".into())}
    let mut cases=Vec::new();let (mut passed,mut failed,mut unknown)=(0,0,0);
    for c in &report.cases{
        let mut failed_ids=Vec::new();let mut unknown_ids=Vec::new();
        for t in &mut targets{
            let v=c.checks.iter().find(|v|v.check_id==t.check_id).ok_or("missing case-linked check record")?;
            if let Some(q)=&v.result{
                let effective=t.base_mm+q.bonus_mm;
                if !effective.is_finite(){return Err("counterfactual tolerance overflow".into())}
                if q.size_in_limits==Some(false){t.out_of_size+=1}
                else{
                    let required=(q.deviation_mm-q.bonus_mm).max(0.0);
                    if t.largest_required_base_mm_where_size_valid.map_or(true,|x|required>x){
                        t.largest_required_base_mm_where_size_valid=Some(required);t.controlling_case_id=Some(c.case_id.clone());
                    }
                }
                if q.size_in_limits!=Some(false)&&q.deviation_mm<=effective{t.observed_pass+=1}
                else{t.observed_fail+=1;failed_ids.push(t.check_id.clone())}
            }else{t.unknown+=1;unknown_ids.push(t.check_id.clone())}
        }
        let outcome=if c.dimensional_pass==Some(false)||!failed_ids.is_empty(){failed+=1;Outcome::Fail}
            else if c.dimensional_pass==Some(true)&&unknown_ids.is_empty(){passed+=1;Outcome::Pass}
            else{unknown+=1;Outcome::Unknown};
        cases.push(Case{case_id:c.case_id.clone(),outcome,dimensional_result:c.dimensional_pass,failed_check_ids:failed_ids,unknown_check_ids:unknown_ids});
    }
    let n=cases.len() as f64;
    if n==0.0{return Err("no explicit qualification cases".into())}
    let lower=passed as f64/n;let upper=(passed+unknown) as f64/n;let u=unknown as f64/n;
    let within_bounds=targets.iter().all(|t|t.base_mm>=t.bound_mm[0]&&t.base_mm<=t.bound_mm[1]);
    let status=if !within_bounds{"outside_reviewed_specification_bounds"}else if upper<r.minimum_finite_pass_fraction{"fails_finite_case_policy"}
        else if u>r.maximum_unknown_fraction{"insufficient_coverage"}else if lower>=r.minimum_finite_pass_fraction{"meets_finite_case_policy"}else{"indeterminate"};
    Ok(OptionReport{id:id.to_owned(),source:source.to_owned(),targets,cases,passed,failed,unknown,
        finite_pass_fraction_bounds:[lower,upper],unknown_fraction:u,weighted_absolute_change:weighted,maximum_widening_mm:max_widening,
        policy_status:status,observed_recoveries:0,observed_regressions:0,paired_unknown_cases:0})
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let a=&r.analysis;
    if r.reviewer.trim().is_empty()||r.policy_source.trim().is_empty()||!fraction(r.minimum_finite_pass_fraction)||!fraction(r.maximum_unknown_fraction)||
        !(1..=32).contains(&r.bounds.len())||r.bounds.len()!=a.checks.len()||!(1..=32).contains(&r.candidates.len()){
        return Err("invalid specification option inventory or policy".into())
    }
    let mut bounds=BTreeMap::new();
    let check_ids:BTreeSet<_>=a.checks.iter().map(|k|k.id.as_str()).collect();
    for b in &r.bounds{
        if !check_ids.contains(b.check_id.as_str())||bounds.insert(b.check_id.as_str(),b).is_some()||
            !b.allowed_base_mm.iter().copied().all(finite_width)||b.allowed_base_mm[0]>b.allowed_base_mm[1]||
            !b.change_weight_per_mm.is_finite()||b.change_weight_per_mm<=0.0||b.change_weight_per_mm>1e9||b.source.trim().is_empty(){
            return Err("invalid reviewed specification bounds or preference weight".into())
        }
    }
    let baseline_limits:BTreeMap<_,_>=a.checks.iter().map(|k|(k.id.as_str(),k.tolerance_mm)).collect();
    let mut ids=BTreeSet::new();ids.insert("baseline");
    let mut candidate_limits=Vec::new();
    for c in &r.candidates{
        if c.id.trim().is_empty()||!ids.insert(c.id.as_str())||c.source.trim().is_empty()||c.limits.len()!=bounds.len(){
            return Err("invalid specification option identity or limit inventory".into())
        }
        let mut limits=BTreeMap::new();
        for l in &c.limits{
            let b=bounds.get(l.check_id.as_str()).ok_or("unknown option check")?;
            if limits.insert(l.check_id.as_str(),l.base_mm).is_some()||!finite_width(l.base_mm)||
                l.base_mm<b.allowed_base_mm[0]||l.base_mm>b.allowed_base_mm[1]{return Err("candidate limits must be explicit and within reviewed bounds".into())}
        }
        candidate_limits.push(limits);
    }
    let analysis=joint::evaluate(exchange,a)?;
    let baseline=summarize("baseline","Original reviewed specifications",a,&analysis,&bounds,&baseline_limits,r)?;
    let mut options=Vec::new();
    for (c,limits) in r.candidates.iter().zip(&candidate_limits){
        let mut q=summarize(&c.id,&c.source,a,&analysis,&bounds,limits,r)?;
        for (b,v) in baseline.cases.iter().zip(&q.cases){
            match (b.outcome,v.outcome){
                (Outcome::Fail,Outcome::Pass)=>q.observed_recoveries+=1,
                (Outcome::Pass,Outcome::Fail)=>q.observed_regressions+=1,
                (Outcome::Unknown,_)|(_,Outcome::Unknown)=>q.paired_unknown_cases+=1,
                _=>{},
            }
        }
        options.push(q);
    }
    let best=std::iter::once(&baseline).chain(options.iter()).filter(|q|q.policy_status=="meets_finite_case_policy")
        .min_by(|a,b|a.weighted_absolute_change.total_cmp(&b.weighted_absolute_change)
            .then_with(||b.passed.cmp(&a.passed)).then_with(||a.id.cmp(&b.id))).map(|q|q.id.clone());
    Ok(Report{document_key:analysis.document_key.clone(),reviewer:r.reviewer.clone(),policy_source:r.policy_source.clone(),
        basis:"Counterfactual individual GD&T base-zone limits on unchanged explicit case observations, datum frames, sizes, bonuses and dimensional limits. Weights express reviewed specification-change preference, not manufacturing costs. No composite pattern reoptimization, probability, fabrication improvement, CAD/PMI writeback or release.",
        minimum_finite_pass_fraction:r.minimum_finite_pass_fraction,maximum_unknown_fraction:r.maximum_unknown_fraction,
        analysis,baseline,options,lowest_change_qualified_id:best,requires_engineering_confirmation:true})
}
