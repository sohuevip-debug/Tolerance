//! Compare explicitly supplied manufacturing case sets under one fixed
//! first-order floating assembly and selected joint acceptance scope.
//! No process rescaling, GD&T observations, predicted yield or physical seating.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_case_qualification as qualification,
    parametric_gdt_process_options as routes,parametric_route_allocation as cost,contact::TrimInput,fit::CylinderTrimInput};
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum Objective{StartedUnitCost,ConservativeCostPerWitnessedModelRecord}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qualification::CaseSet,pub routes:Vec<routes::Route>,
    pub baseline_route_id:String,pub reviewer:String,pub comparability_evidence:String,pub cost_unit:String,pub lot_size:usize,
    pub minimum_witness_fraction:f64,pub maximum_unknown_fraction:f64,pub objective:Objective,
}
#[derive(Debug,Serialize)]
pub struct RouteResult{
    pub id:String,pub process_evidence:String,pub cost_evidence:String,pub case_ids:Vec<String>,pub records:usize,
    pub witnessed:usize,pub infeasible_in_model:usize,pub unresolved:usize,pub outside_domain:usize,pub unrepresented_records:usize,
    pub unrepresented_evidence:Option<String>,pub finite_existence_bounds:[f64;2],pub unknown_fraction:f64,
    pub total_cost_per_started_unit:f64,pub modeled_cost_per_witnessed_record_lower:Option<f64>,
    pub modeled_cost_per_witnessed_record_upper:Option<f64>,pub objective_value:Option<f64>,pub meets_finite_policy:bool,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub basis:&'static str,pub reviewer:String,pub comparability_evidence:String,pub cost_unit:String,pub lot_size:usize,
    pub objective:Objective,pub minimum_witness_fraction:f64,pub maximum_unknown_fraction:f64,pub baseline_route_id:String,
    pub preferred_route_id:Option<String>,pub pareto_route_ids:Vec<String>,pub routes:Vec<RouteResult>,pub analysis:floating::Report<'a>,
    pub requires_engineering_confirmation:bool,
}
fn fraction(v:f64)->bool{v.is_finite()&&(0.0..=1.0).contains(&v)}
fn dominates(a:&RouteResult,b:&RouteResult)->bool{
    a.total_cost_per_started_unit<=b.total_cost_per_started_unit&&a.finite_existence_bounds[0]>=b.finite_existence_bounds[0]&&a.unknown_fraction<=b.unknown_fraction&&
        (a.total_cost_per_started_unit<b.total_cost_per_started_unit||a.finite_existence_bounds[0]>b.finite_existence_bounds[0]||a.unknown_fraction<b.unknown_fraction)
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    if r.reviewer.trim().is_empty()||r.comparability_evidence.trim().is_empty()||r.cost_unit.trim().is_empty()||
        !(1..=100_000_000).contains(&r.lot_size)||!fraction(r.minimum_witness_fraction)||!fraction(r.maximum_unknown_fraction){
        return Err("invalid floating route comparison policy".into())
    }
    let ids:BTreeSet<_>=r.qualification.cases.iter().map(|v|v.id.as_str()).collect();
    if ids.len()!=r.qualification.cases.len(){return Err("duplicate fixed-case route record".into())}
    routes::validate_case_partition(&r.routes,&r.baseline_route_id,&ids)?;
    let analysis=floating::evaluate_with_cases(scene,planes,cylinders,&r.scenario,Some(&r.qualification))?;
    let cases=&analysis.case_qualification.as_ref().ok_or("missing fixed-case qualification")?.cases;
    let mut results=Vec::new();
    for route in &r.routes{
        let (mut witnessed,mut infeasible,mut unresolved,mut outside)=(0,0,0,0);
        for id in &route.case_ids{
            let c=cases.iter().find(|v|v.id==*id).ok_or("missing route case qualification")?;
            match c.status{
                "common_configuration_witness_in_linear_model"=>witnessed+=1,
                "no_common_configuration_in_linear_model"=>infeasible+=1,
                "common_configuration_unresolved"=>unresolved+=1,
                "outside_reviewed_model_domain"=>outside+=1,
                _=>return Err("unexpected fixed-case classification".into()),
            }
        }
        let n=route.case_ids.len()+route.unrepresented_records;
        let uncertain=unresolved+outside+route.unrepresented_records;
        let bounds=[witnessed as f64/n as f64,(witnessed+uncertain) as f64/n as f64];let unknown=uncertain as f64/n as f64;
        let started=route.recurring_cost_per_started_unit+route.setup_cost_per_lot/r.lot_size as f64;
        if !started.is_finite(){return Err("floating route cost overflow".into())}
        let lo=cost::divide(started,bounds[1]);let hi=cost::divide(started,bounds[0]);
        let objective=match r.objective{Objective::StartedUnitCost=>Some(started),Objective::ConservativeCostPerWitnessedModelRecord=>hi};
        let meets=bounds[0]>=r.minimum_witness_fraction&&unknown<=r.maximum_unknown_fraction&&objective.is_some();
        results.push(RouteResult{id:route.id.clone(),process_evidence:route.process_evidence.clone(),cost_evidence:route.cost_evidence.clone(),case_ids:route.case_ids.clone(),records:n,
            witnessed,infeasible_in_model:infeasible,unresolved,outside_domain:outside,unrepresented_records:route.unrepresented_records,
            unrepresented_evidence:route.unrepresented_evidence.clone(),finite_existence_bounds:bounds,unknown_fraction:unknown,total_cost_per_started_unit:started,
            modeled_cost_per_witnessed_record_lower:lo,modeled_cost_per_witnessed_record_upper:hi,objective_value:objective,meets_finite_policy:meets});
    }
    let preferred=results.iter().filter(|q|q.meets_finite_policy).min_by(|a,b|a.objective_value.unwrap_or(f64::INFINITY).total_cmp(&b.objective_value.unwrap_or(f64::INFINITY))
        .then_with(||b.finite_existence_bounds[0].total_cmp(&a.finite_existence_bounds[0])).then_with(||a.unknown_fraction.total_cmp(&b.unknown_fraction)).then_with(||a.id.cmp(&b.id))).map(|q|q.id.clone());
    let pareto=results.iter().filter(|a|!results.iter().any(|b|dominates(b,a))).map(|q|q.id.clone()).collect();
    Ok(Report{document_key:scene.document_key.clone(),basis:"Route-specific explicit manufacturing records, identical selected acceptance scope and shared reviewed first-order model. Bounds concern numerical existence of an adjustable configuration, not manufactured quality or physical assembly; outside-domain, unresolved and unrepresented records are uncertain. Costs supplied externally, not inferred by DFM or CAD. No causal route comparison or engineering release.",
        reviewer:r.reviewer.clone(),comparability_evidence:r.comparability_evidence.clone(),cost_unit:r.cost_unit.clone(),lot_size:r.lot_size,objective:r.objective,
        minimum_witness_fraction:r.minimum_witness_fraction,maximum_unknown_fraction:r.maximum_unknown_fraction,baseline_route_id:r.baseline_route_id.clone(),
        preferred_route_id:preferred,pareto_route_ids:pareto,routes:results,analysis,requires_engineering_confirmation:true})
}
