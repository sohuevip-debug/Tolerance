//! Route tradeoffs on freshly evaluated externally supplied weighted joint
//! records. Reuses numerical cover assessment and existing cost division;
//! never estimates process capability, population yield or manufacturing cost.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_observed_cover as observed,parametric_route_allocation as cost,contact::TrimInput,fit::CylinderTrimInput};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RouteCost{
    pub route_id:String,pub recurring_cost_per_started_unit:f64,pub setup_cost_per_lot:f64,pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub cost_unit:String,pub comparable_cost_scope:String,
    pub lot_size:u64,pub baseline_route_id:String,pub minimum_model_witness_fraction:f64,pub maximum_unknown_fraction:f64,
    pub maximum_started_unit_cost:Option<f64>,pub acknowledge_finite_model_records_only:bool,
    pub mixed_source_comparability_evidence:Option<String>,pub costs:Vec<RouteCost>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub assessment:observed::Request,pub comparison:Policy}
#[derive(Debug,Serialize)]
pub struct RouteResult{
    pub route_id:String,pub source_kind:observed::SourceKind,pub cost_evidence:String,
    pub total_units:u64,pub witnessed_units:u64,pub excluded_units:u64,pub unknown_units:u64,
    pub finite_existence_bounds:[f64;2],pub unknown_fraction:f64,pub started_unit_cost:f64,
    pub modeled_cost_per_witnessed_unit_lower:Option<f64>,pub modeled_cost_per_witnessed_unit_upper:Option<f64>,
    pub meets_witness_floor:bool,pub meets_unknown_ceiling:bool,pub meets_cost_ceiling:bool,
    pub pareto_eligible:bool,pub dominated_by_route_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub basis:&'static str,pub cost_unit:String,pub comparable_cost_scope:String,
    pub lot_size:u64,pub baseline_route_id:String,pub minimum_model_witness_fraction:f64,pub maximum_unknown_fraction:f64,
    pub maximum_started_unit_cost:Option<f64>,pub mixed_source_comparability_evidence:Option<String>,
    pub routes:Vec<RouteResult>,pub pareto_route_ids:Vec<String>,pub noneligible_route_ids:Vec<String>,
    pub assessment:observed::Report<'a>,pub requires_engineering_confirmation:bool,
}
fn cost_ok(x:f64)->bool{x.is_finite()&&x>=0.0&&x<=1e12}
fn fraction(x:f64)->bool{x.is_finite()&&(0.0..=1.0).contains(&x)}
fn dominates(a:&RouteResult,b:&RouteResult)->bool{
    a.pareto_eligible&&b.pareto_eligible&&a.started_unit_cost<=b.started_unit_cost&&a.finite_existence_bounds[0]>=b.finite_existence_bounds[0]&&
        a.unknown_fraction<=b.unknown_fraction&&(a.started_unit_cost<b.started_unit_cost||a.finite_existence_bounds[0]>b.finite_existence_bounds[0]||a.unknown_fraction<b.unknown_fraction)
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    let p=&r.comparison;let input=&r.assessment.observations.routes;
    if p.reviewer.trim().is_empty()||p.source.trim().is_empty()||p.cost_unit.trim().is_empty()||p.comparable_cost_scope.trim().is_empty()||
        p.baseline_route_id.trim().is_empty()||!(1..=100_000_000).contains(&p.lot_size)||!fraction(p.minimum_model_witness_fraction)||
        !fraction(p.maximum_unknown_fraction)||p.maximum_started_unit_cost.is_some_and(|x|!cost_ok(x))||
        !p.acknowledge_finite_model_records_only||p.costs.len()!=input.len(){
        return Err("invalid finite observed-route cost comparison policy".into())
    }
    let ids:BTreeSet<_>=input.iter().map(|v|v.id.as_str()).collect();let mut seen=BTreeSet::new();
    if !ids.contains(p.baseline_route_id.as_str())||ids.len()!=input.len(){return Err("invalid observed baseline route identity".into())}
    let measured=input.iter().any(|r|matches!(r.source_kind,observed::SourceKind::MeasuredJointRecords));
    let simulated=input.iter().any(|r|matches!(r.source_kind,observed::SourceKind::ExternalSimulationJointRecords));
    if measured&&simulated&&p.mixed_source_comparability_evidence.as_ref().is_none_or(|s|s.trim().is_empty()){
        return Err("mixed measured/simulated route comparison requires explicit independent comparability evidence".into())
    }
    for c in &p.costs{
        if !ids.contains(c.route_id.as_str())||!seen.insert(c.route_id.as_str())||c.evidence.trim().is_empty()||
            !cost_ok(c.recurring_cost_per_started_unit)||!cost_ok(c.setup_cost_per_lot){
            return Err("missing, duplicate or undocumented external route cost".into())
        }
    }
    let assessment=observed::evaluate(scene,planes,cylinders,&r.assessment)?;
    let mut options=Vec::new();let mut noneligible=Vec::new();
    for t in &assessment.routes{
        let c=p.costs.iter().find(|v|v.route_id==t.id).ok_or("missing external cost for assessed route")?;
        let started=c.recurring_cost_per_started_unit+c.setup_cost_per_lot/p.lot_size as f64;
        if !started.is_finite(){return Err("external route cost arithmetic overflow".into())}
        let bounds=t.finite_weight_fraction_bounds;let unknown=t.unknown_units as f64/t.total_units as f64;
        let witness_ok=bounds[0]>=p.minimum_model_witness_fraction;let unknown_ok=unknown<=p.maximum_unknown_fraction;
        let ceiling_ok=p.maximum_started_unit_cost.is_none_or(|cap|started<=cap);let eligible=witness_ok&&unknown_ok&&ceiling_ok;
        if !eligible{noneligible.push(t.id.clone());}
        options.push(RouteResult{route_id:t.id.clone(),source_kind:t.source_kind,cost_evidence:c.evidence.clone(),total_units:t.total_units,
            witnessed_units:t.model_witnessed_units,excluded_units:t.model_excluded_units,unknown_units:t.unknown_units,finite_existence_bounds:bounds,
            unknown_fraction:unknown,started_unit_cost:started,modeled_cost_per_witnessed_unit_lower:cost::divide(started,bounds[1]),
            modeled_cost_per_witnessed_unit_upper:cost::divide(started,bounds[0]),meets_witness_floor:witness_ok,meets_unknown_ceiling:unknown_ok,
            meets_cost_ceiling:ceiling_ok,pareto_eligible:eligible,dominated_by_route_ids:Vec::new()});
    }
    let mut pareto=Vec::new();
    for i in 0..options.len(){
        if !options[i].pareto_eligible{continue}
        let by:Vec<_>=options.iter().enumerate().filter(|(j,a)|*j!=i&&dominates(a,&options[i])).map(|(_,a)|a.route_id.clone()).collect();
        if by.is_empty(){pareto.push(options[i].route_id.clone());}
        options[i].dominated_by_route_ids=by;
    }
    Ok(Report{document_key:scene.document_key.clone(),reviewer:p.reviewer.clone(),source:p.source.clone(),
        basis:"External route costs use explicit comparable scope, recurring started-unit cost and supplied lot setup cost. Compare only the supplied finite weighted numerical record existence bounds and unknown fraction; Pareto among routes passing explicit floors/ceilings. Cost per witnessed unit is a modeled ratio, unavailable when denominator zero; not cost per physically conforming manufactured unit. Mixed measured/simulated comparisons require independent comparability evidence. No inferred DFM costs, probabilistic yield, causal ranking, auto selection or release.",
        cost_unit:p.cost_unit.clone(),comparable_cost_scope:p.comparable_cost_scope.clone(),lot_size:p.lot_size,baseline_route_id:p.baseline_route_id.clone(),
        minimum_model_witness_fraction:p.minimum_model_witness_fraction,maximum_unknown_fraction:p.maximum_unknown_fraction,maximum_started_unit_cost:p.maximum_started_unit_cost,
        mixed_source_comparability_evidence:p.mixed_source_comparability_evidence.clone(),routes:options,pareto_route_ids:pareto,noneligible_route_ids:noneligible,
        assessment,requires_engineering_confirmation:true})
}
