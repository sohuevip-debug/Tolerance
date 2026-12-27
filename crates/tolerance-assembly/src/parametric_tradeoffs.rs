//! Multi-policy cost/quality trade-offs over the existing allocation engines.
//! Discrete catalogs are fully evaluated by the existing kernel; continuous
//! results cover only its sampled candidates. Never reruns per-policy records.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_allocation as disc,parametric_continuous_allocation as cont};
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Input{Discrete{request:disc::Request},Continuous{request:cont::Request}}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub id:String,pub engineering_evidence:String,pub maximum_cost_per_unit:Option<f64>,
    pub minimum_joint_pass_fraction:f64,pub maximum_unknown_fraction:f64,
    pub targets:Vec<disc::Target>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub allocation:Input,pub policies:Vec<Policy>}
#[derive(Debug,Serialize)]
#[serde(tag="kind",rename_all="snake_case")]
pub enum Evaluation{Discrete{report:disc::Report},Continuous{report:cont::Report}}
impl Evaluation{
    fn parts(&self)->(&[disc::Alternative],usize,bool,&str,&str,bool){
        match self{
            Self::Discrete{report:r}=>(&r.alternatives,r.baseline_index,r.nominal_within_all_limits,&r.document_key,&r.cost_unit,true),
            Self::Continuous{report:r}=>(&r.evaluations,r.baseline_index,r.nominal_within_all_limits,&r.document_key,&r.cost_unit,false),
        }
    }
}
#[derive(Debug,Serialize)]
pub struct FrontierPoint{
    pub alternative_index:usize,pub cost_per_unit:f64,pub joint_pass_bounds:[f64;2],
    pub unknown_fraction:f64,pub minimum_target_pass_lower_bound:f64,
    pub target_pass_lower_bounds:Vec<(String,f64)>,
}
#[derive(Debug,Serialize)]
pub struct Shortfall{
    pub alternative_index:usize,pub nominal_within_limits:bool,
    pub cost_excess_per_unit:f64,pub joint_pass_shortfall:f64,pub unknown_excess:f64,
    pub target_shortfalls:Vec<(String,f64)>,
}
#[derive(Debug,Serialize)]
pub struct Selection{
    pub policy_id:String,pub engineering_evidence:String,pub minimum_joint_pass_fraction:f64,
    pub maximum_unknown_fraction:f64,pub maximum_cost_per_unit:Option<f64>,
    pub feasible_alternative_indices:Vec<usize>,pub lowest_cost_alternative_index:Option<usize>,
    pub highest_joint_pass_alternative_index:Option<usize>,pub minimum_cost_delta_from_baseline:Option<f64>,
    pub baseline_qualification:Shortfall,pub diagnostic_closest:Option<Shortfall>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub cost_unit:String,
    pub exhaustive_finite_catalog:bool,pub evaluated_candidates:usize,pub baseline_index:usize,
    pub frontier:Vec<FrontierPoint>,pub selections:Vec<Selection>,pub evaluation:Evaluation,
}
fn fraction(x:f64)->bool{x.is_finite()&&(0.0..=1.0).contains(&x)}
fn assess(a:&disc::Alternative,p:&Policy,nominal:bool)->Shortfall{
    Shortfall{alternative_index:a.index,nominal_within_limits:nominal,
        cost_excess_per_unit:p.maximum_cost_per_unit.map_or(0.0,|cap|(a.total_cost_per_unit-cap).max(0.0)),
        joint_pass_shortfall:(p.minimum_joint_pass_fraction-a.joint_pass_fraction_bounds[0]).max(0.0),
        unknown_excess:(a.unknown_fraction-p.maximum_unknown_fraction).max(0.0),
        target_shortfalls:p.targets.iter().zip(&a.targets).map(|(p,q)|(q.measurement_id.clone(),(p.minimum_pass_fraction-q.pass_fraction_bounds[0]).max(0.0))).collect()}
}
fn qualified(s:&Shortfall)->bool{
    s.nominal_within_limits&&s.cost_excess_per_unit==0.0&&s.joint_pass_shortfall==0.0&&
        s.unknown_excess==0.0&&s.target_shortfalls.iter().all(|(_,x)|*x==0.0)
}
fn score(s:&Shortfall,p:&Policy)->(usize,f64){
    // Compare missed gates first, then dimensionless aggregate shortfall.
    let c=s.cost_excess_per_unit/p.maximum_cost_per_unit.unwrap_or(1.0).max(1.0);
    let mut values=vec![c,s.joint_pass_shortfall,s.unknown_excess];values.extend(s.target_shortfalls.iter().map(|(_,x)|*x));
    ((!s.nominal_within_limits) as usize+values.iter().filter(|x|**x>0.0).count(),
        (!s.nominal_within_limits) as usize as f64+values.iter().sum::<f64>())
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    if r.policies.is_empty()||r.policies.len()>32{return Err("invalid multi-policy inventory".into())}
    let model=match &r.allocation{Input::Discrete{request}=>&request.model,Input::Continuous{request}=>&request.model};
    let mut ids=BTreeSet::new();
    for p in &r.policies{
        if p.id.trim().is_empty()||!ids.insert(p.id.as_str())||p.engineering_evidence.trim().is_empty()||
            p.maximum_cost_per_unit.is_some_and(|x|!x.is_finite()||x<0.0)||
            !fraction(p.minimum_joint_pass_fraction)||!fraction(p.maximum_unknown_fraction)||
            p.targets.len()!=model.measurements.len()||p.targets.iter().zip(&model.measurements).any(|(p,m)|p.measurement_id!=m.id||!fraction(p.minimum_pass_fraction)){
            return Err("invalid trade-off policy or measurement identity".into())
        }
    }
    let evaluation=match &r.allocation{
        Input::Discrete{request}=>Evaluation::Discrete{report:disc::optimize(exchange,request)?},
        Input::Continuous{request}=>Evaluation::Continuous{report:cont::optimize(exchange,request)?},
    };
    let (all,baseline,nominal,key,cost_unit,exhaustive)=evaluation.parts();
    let base=all.get(baseline).ok_or("missing allocation baseline")?;
    if all.iter().enumerate().any(|(i,a)|a.index!=i||a.targets.len()!=model.measurements.len()||
        a.targets.iter().zip(&model.measurements).any(|(a,m)|a.measurement_id!=m.id)){
        return Err("allocation result identity mismatch".into())
    }
    let mut frontier:Vec<_>=all.iter().filter(|a|!all.iter().any(|b|a.index!=b.index&&disc::dominates(b,a))).map(|a|FrontierPoint{
        alternative_index:a.index,cost_per_unit:a.total_cost_per_unit,joint_pass_bounds:a.joint_pass_fraction_bounds,unknown_fraction:a.unknown_fraction,
        minimum_target_pass_lower_bound:a.targets.iter().map(|q|q.pass_fraction_bounds[0]).fold(1.0_f64,f64::min),
        target_pass_lower_bounds:a.targets.iter().map(|q|(q.measurement_id.clone(),q.pass_fraction_bounds[0])).collect()
    }).collect();
    frontier.sort_by(|a,b|a.cost_per_unit.total_cmp(&b.cost_per_unit).then(a.alternative_index.cmp(&b.alternative_index)));
    let mut selections=Vec::new();
    for p in &r.policies{
        let assessments:Vec<_>=all.iter().map(|a|assess(a,p,nominal)).collect();
        let mut feasible:Vec<_>=assessments.iter().filter(|s|qualified(s)).map(|s|s.alternative_index).collect();
        feasible.sort_by(|&a,&b|all[a].total_cost_per_unit.total_cmp(&all[b].total_cost_per_unit)
            .then(all[b].joint_pass_fraction_bounds[0].total_cmp(&all[a].joint_pass_fraction_bounds[0])).then(a.cmp(&b)));
        let cheapest=feasible.first().copied();
        let highest=feasible.iter().copied().min_by(|&a,&b|all[b].joint_pass_fraction_bounds[0].total_cmp(&all[a].joint_pass_fraction_bounds[0])
            .then(all[a].unknown_fraction.total_cmp(&all[b].unknown_fraction)).then(all[a].total_cost_per_unit.total_cmp(&all[b].total_cost_per_unit)).then(a.cmp(&b)));
        let closest=if feasible.is_empty(){
            assessments.into_iter().min_by(|a,b|{let x=score(a,p);let y=score(b,p);x.0.cmp(&y.0).then(x.1.total_cmp(&y.1)).then(a.alternative_index.cmp(&b.alternative_index))})
        }else{None};
        selections.push(Selection{policy_id:p.id.clone(),engineering_evidence:p.engineering_evidence.clone(),minimum_joint_pass_fraction:p.minimum_joint_pass_fraction,
            maximum_unknown_fraction:p.maximum_unknown_fraction,maximum_cost_per_unit:p.maximum_cost_per_unit,
            feasible_alternative_indices:feasible,lowest_cost_alternative_index:cheapest,highest_joint_pass_alternative_index:highest,
            minimum_cost_delta_from_baseline:cheapest.map(|i|all[i].total_cost_per_unit-base.total_cost_per_unit),
            baseline_qualification:assess(base,p,nominal),diagnostic_closest:closest});
    }
    Ok(Report{document_key:key.to_owned(),basis:"Reuses one existing joint-record allocation run. Non-dominated candidates minimize cost and unknown fraction while maximizing conservative joint and all target pass fractions. Each separately reviewed epsilon-constraint policy filters identical candidates; no qualifying candidate means no recommendation. Continuous frontier is sampled under the original search policy, not exhaustive. Offset scaling is not drawing tolerance or capability approval.",
        cost_unit:cost_unit.to_owned(),exhaustive_finite_catalog:exhaustive,evaluated_candidates:all.len(),baseline_index:baseline,frontier,selections,evaluation})
}
