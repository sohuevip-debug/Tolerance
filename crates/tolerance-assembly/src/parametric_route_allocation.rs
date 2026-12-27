//! Compare explicitly modeled manufacturing routes on one reviewed assembly.
//! Each route has its own joint process model and costed variable catalog;
//! comparisons of distinct record sets are not paired causal estimates.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_allocation as allocation,parametric_propagation::Scenario as Propagation,parametric_quality::ProcessInput};
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum Objective{StartedUnitCost,ConservativeCostPerAcceptedRecord}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Route{
    pub id:String,pub process_evidence:String,pub cost_evidence:String,
    /// Costs expressly exclude catalog variable costs to prevent double count.
    pub base_cost_per_started_unit:f64,pub setup_cost_per_lot:f64,
    pub process:ProcessInput,pub catalogs:Vec<allocation::Catalog>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Propagation,pub routes:Vec<Route>,pub allocation_policy:allocation::Policy,
    pub lot_size:usize,pub objective:Objective,
    pub baseline_route_id:String,
    /// Confirms identical functional targets, comparable cost basis and
    /// representative route process inputs. Not independently verified.
    pub comparability_evidence:String,
    pub max_total_combinations:usize,
}
#[derive(Clone,Debug,Serialize)]
pub struct OptionRef{pub route_id:String,pub alternative_index:usize}
#[derive(Debug,Serialize)]
pub struct RouteOption{
    pub index:usize,pub catalog_cost_per_started_unit:f64,
    pub total_cost_per_started_unit:f64,
    /// Cost divided by finite-record pass bounds. None if denominator zero.
    pub cost_per_accepted_record_lower:Option<f64>,
    pub cost_per_accepted_record_upper:Option<f64>,
    pub objective_value:Option<f64>,pub meets_policy:bool,
}
#[derive(Debug,Serialize)]
pub struct RouteResult{
    pub route_id:String,pub process_evidence:String,pub cost_evidence:String,
    pub base_cost_per_started_unit:f64,pub setup_cost_per_lot:f64,
    pub amortized_setup_cost_per_started_unit:f64,
    pub allocation:allocation::Report,pub options:Vec<RouteOption>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,
    pub comparability_evidence:String,pub cost_unit:String,pub lot_size:usize,pub objective:Objective,
    pub baseline:OptionRef,pub recommended:Option<OptionRef>,pub objective_delta_from_baseline:Option<f64>,
    pub pareto_options:Vec<OptionRef>,pub routes:Vec<RouteResult>,pub status:&'static str,
}
pub(crate) fn cost(v:f64)->bool{v.is_finite()&&(0.0..=1e12).contains(&v)}
pub(crate) fn divide(cost:f64,pass:f64)->Option<f64>{
    if pass<=0.0{return None}
    let x=cost/pass;x.is_finite().then_some(x)
}
fn no_worse_objective(a:Option<f64>,b:Option<f64>)->bool{
    match (a,b){(Some(a),Some(b))=>a<=b,(Some(_),None)|(None,None)=>true,(None,Some(_))=>false}
}
fn strictly_better_objective(a:Option<f64>,b:Option<f64>)->bool{
    match (a,b){(Some(a),Some(b))=>a<b,(Some(_),None)=>true,_=>false}
}
fn dominates(a:&RouteResult,ai:usize,b:&RouteResult,bi:usize)->bool{
    let x=&a.allocation.alternatives[ai];let y=&b.allocation.alternatives[bi];
    let u=&a.options[ai];let v=&b.options[bi];
    let no_worse=no_worse_objective(u.objective_value,v.objective_value)&&
        u.total_cost_per_started_unit<=v.total_cost_per_started_unit&&
        x.joint_pass_fraction_bounds[0]>=y.joint_pass_fraction_bounds[0]&&x.unknown_fraction<=y.unknown_fraction&&
        x.targets.iter().zip(&y.targets).all(|(x,y)|x.pass_fraction_bounds[0]>=y.pass_fraction_bounds[0]);
    let strict=strictly_better_objective(u.objective_value,v.objective_value)||
        u.total_cost_per_started_unit<v.total_cost_per_started_unit||
        x.joint_pass_fraction_bounds[0]>y.joint_pass_fraction_bounds[0]||x.unknown_fraction<y.unknown_fraction||
        x.targets.iter().zip(&y.targets).any(|(x,y)|x.pass_fraction_bounds[0]>y.pass_fraction_bounds[0]);
    no_worse&&strict
}
pub fn optimize(exchange:&Exchange,r:&Request)->Result<Report,String>{
    if r.routes.is_empty()||r.routes.len()>16||r.lot_size==0||r.lot_size>100_000_000||
        r.comparability_evidence.trim().is_empty()||!(1..=512).contains(&r.max_total_combinations){
        return Err("invalid route allocation policy".into())
    }
    let mut ids=BTreeSet::new();let mut total=0usize;let mut work=0usize;let mut record_count=None;
    let p=&r.allocation_policy;
    // Reject aggregate work before any route evaluation. Reuse allocation's
    // individual route budgets as well, including cold retry allowance.
    for route in &r.routes{
        if route.id.trim().is_empty()||!ids.insert(&route.id)||route.process_evidence.trim().is_empty()||
            route.cost_evidence.trim().is_empty()||!cost(route.base_cost_per_started_unit)||!cost(route.setup_cost_per_lot)||
            route.catalogs.len()!=r.model.variables.len(){
            return Err("invalid manufacturing route or cost provenance".into())
        }
        let meta=route.process.metadata()?;
        if meta.records>p.max_records||record_count.is_some_and(|n|n!=meta.records){
            return Err("route comparison requires equal bounded process record counts".into())
        }
        record_count=Some(meta.records);
        let mut combinations=1usize;
        for c in &route.catalogs{
            if c.levels.is_empty(){return Err("route variable requires a process-level catalog".into())}
            combinations=combinations.checked_mul(c.levels.len()).ok_or("route combination overflow")?;
        }
        if combinations>p.max_combinations{return Err("route catalog product exceeds route budget".into())}
        total=total.saturating_add(combinations);
        let solves=1usize.saturating_add(combinations.saturating_mul(meta.records).saturating_mul(if p.nominal_warm_start{2}else{1}));
        work=work.saturating_add(solves.saturating_mul(r.model.assembly.max_iterations).saturating_mul(205)
            .saturating_mul(r.model.assembly.mates.len()));
        if total>r.max_total_combinations||work>30_000_000{return Err("aggregate route nonlinear budget exceeded".into())}
    }
    if !r.routes.iter().any(|q|q.id==r.baseline_route_id){return Err("missing explicit baseline route".into())}
    let mut routes=Vec::new();
    for route in &r.routes{
        let a=allocation::optimize_parts(exchange,&r.model,&route.process,&route.catalogs,p)?;
        let setup=route.setup_cost_per_lot/r.lot_size as f64;
        let mut options=Vec::new();
        for q in &a.alternatives{
            let started=q.total_cost_per_unit+route.base_cost_per_started_unit+setup;
            if !started.is_finite(){return Err("route total cost overflow".into())}
            let lo=divide(started,q.joint_pass_fraction_bounds[1]);let hi=divide(started,q.joint_pass_fraction_bounds[0]);
            let objective_value=match r.objective{Objective::StartedUnitCost=>Some(started),
                Objective::ConservativeCostPerAcceptedRecord=>hi};
            options.push(RouteOption{index:q.index,catalog_cost_per_started_unit:q.total_cost_per_unit,
                total_cost_per_started_unit:started,cost_per_accepted_record_lower:lo,cost_per_accepted_record_upper:hi,
                objective_value,meets_policy:q.meets_sample_policy&&objective_value.is_some()});
        }
        routes.push(RouteResult{route_id:route.id.clone(),process_evidence:route.process_evidence.clone(),cost_evidence:route.cost_evidence.clone(),
            base_cost_per_started_unit:route.base_cost_per_started_unit,setup_cost_per_lot:route.setup_cost_per_lot,
            amortized_setup_cost_per_started_unit:setup,allocation:a,options});
    }
    let base=routes.iter().position(|q|q.route_id==r.baseline_route_id).ok_or("missing baseline result")?;
    let bi=routes[base].allocation.baseline_index;
    let mut pairs=Vec::new();
    for (i,q) in routes.iter().enumerate(){for j in 0..q.options.len(){pairs.push((i,j));}}
    let recommended=pairs.iter().copied().filter(|&(i,j)|routes[i].options[j].meets_policy)
        .min_by(|&(i,j),&(k,l)|{
            let a=&routes[i];let b=&routes[k];
            a.options[j].objective_value.unwrap_or(f64::INFINITY).total_cmp(&b.options[l].objective_value.unwrap_or(f64::INFINITY))
                .then(b.allocation.alternatives[l].joint_pass_fraction_bounds[0].total_cmp(&a.allocation.alternatives[j].joint_pass_fraction_bounds[0]))
                .then(a.allocation.alternatives[j].unknown_fraction.total_cmp(&b.allocation.alternatives[l].unknown_fraction))
                .then(a.route_id.cmp(&b.route_id)).then(j.cmp(&l))
        });
    let reference=|(i,j):(usize,usize)|OptionRef{route_id:routes[i].route_id.clone(),alternative_index:j};
    let pareto=pairs.iter().copied().filter(|&(i,j)|!pairs.iter().any(|&(k,l)|dominates(&routes[k],l,&routes[i],j))).map(|key|reference(key)).collect();
    let delta=recommended.and_then(|(i,j)|routes[i].options[j].objective_value.zip(routes[base].options[bi].objective_value)
        .map(|(x,y)|x-y));
    let baseline=reference((base,bi));let recommendation=recommended.map(|key|reference(key));
    Ok(Report{document_key:exchange.document_key.clone(),
        basis:"Explicit process routes, shared functional model, equal record counts, route-specific joint distributions and complete bounded catalogs. Costs per started unit include amortized setup and catalog costs; accepted-record cost uses finite-record pass bounds, not actual factory cost or certified yield. Across-route samples may be unpaired.",
        comparability_evidence:r.comparability_evidence.clone(),cost_unit:p.cost_unit.clone(),lot_size:r.lot_size,objective:r.objective,
        baseline,recommended:recommendation,objective_delta_from_baseline:delta,pareto_options:pareto,routes,
        status:if recommended.is_some(){"route_sample_policy_candidate"}else{"no_route_catalog_combination_met_sample_policy"}})
}
