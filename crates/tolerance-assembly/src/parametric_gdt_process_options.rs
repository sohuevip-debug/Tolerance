//! Cost / quality comparison over route-specific, disjoint explicit manufacturing
//! records with a fixed reviewed model and fixed GD&T specifications.
//! No rescaling of observed geometry, fitted yield, or route causal inference.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{fit,parametric_joint_gdt as joint,parametric_joint_pattern as pattern,parametric_route_allocation as cost};
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Analysis{Individual{request:joint::Request},Pattern{request:pattern::Request}}
impl Analysis{
    pub(crate) fn joint(&self)->&joint::Request{match self{Self::Individual{request}=>request,Self::Pattern{request}=>&request.analysis}}
    pub(crate) fn joint_mut(&mut self)->&mut joint::Request{match self{Self::Individual{request}=>request,Self::Pattern{request}=>&mut request.analysis}}
    fn patterns(&self)->&[pattern::Group]{match self{Self::Individual{..}=>&[],Self::Pattern{request}=>&request.patterns}}
}
#[derive(Debug,Serialize)]
#[serde(tag="kind",rename_all="snake_case")]
pub enum Evaluated{Individual{report:joint::Report},Pattern{report:pattern::Report}}
impl Evaluated{
    fn joint(&self)->&joint::Report{match self{Self::Individual{report}=>report,Self::Pattern{report}=>&report.analysis}}
    fn patterns(&self)->Option<&pattern::Report>{match self{Self::Individual{..}=>None,Self::Pattern{report}=>Some(report)}}
}
#[derive(Clone,Copy,Debug,Deserialize,Serialize,PartialEq,Eq,PartialOrd,Ord)]
#[serde(rename_all="snake_case")]
pub enum TargetKind{Dimension,Zone,Pattern}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct TargetPolicy{pub kind:TargetKind,pub id:String,pub minimum_pass_fraction:f64}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Route{
    pub id:String,pub process_evidence:String,pub cost_evidence:String,
    /// Explicit input record identities, one record per case; never repeated.
    pub case_ids:Vec<String>,pub unrepresented_records:usize,pub unrepresented_evidence:Option<String>,
    /// Includes all recurring costs, excludes the separately specified lot setup.
    pub recurring_cost_per_started_unit:f64,pub setup_cost_per_lot:f64,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub analysis:Analysis,pub routes:Vec<Route>,pub baseline_route_id:String,
    pub reviewer:String,pub comparability_evidence:String,pub cost_unit:String,pub lot_size:usize,
    pub objective:cost::Objective,pub minimum_joint_pass_fraction:f64,pub maximum_unknown_fraction:f64,
    pub targets:Vec<TargetPolicy>,
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,Serialize)]
#[serde(rename_all="snake_case")]
pub enum Outcome{Pass,ObservedFailure,Unknown,NumericalEstimate}
#[derive(Clone,Debug,Default,Serialize)]
pub struct Count{pub pass:usize,pub observed_failure:usize,pub unknown:usize,pub numerical_estimate:usize}
impl Count{
    fn add(&mut self,o:Outcome){match o{Outcome::Pass=>self.pass+=1,Outcome::ObservedFailure=>self.observed_failure+=1,Outcome::Unknown=>self.unknown+=1,Outcome::NumericalEstimate=>self.numerical_estimate+=1}}
    fn unresolved(&self)->usize{self.unknown+self.numerical_estimate}
    fn bounds(&self,n:usize)->[f64;2]{[self.pass as f64/n as f64,(self.pass+self.unresolved()) as f64/n as f64]}
}
#[derive(Debug,Serialize)]
pub struct TargetResult{
    pub kind:TargetKind,pub id:String,pub faces:Vec<FaceKey>,pub required_pass_fraction:Option<f64>,
    pub count:Count,pub pass_fraction_bounds:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct CaseResult{pub case_id:String,pub variable_values:Vec<f64>,pub classification:Outcome}
#[derive(Debug,Serialize)]
pub struct RouteResult{
    pub id:String,pub process_evidence:String,pub cost_evidence:String,pub unrepresented_records:usize,pub unrepresented_evidence:Option<String>,
    pub records:usize,pub cases:Vec<CaseResult>,pub count:Count,pub pass_fraction_bounds:[f64;2],pub unknown_fraction:f64,
    pub targets:Vec<TargetResult>,pub recurring_cost_per_started_unit:f64,pub setup_cost_per_lot:f64,
    pub total_cost_per_started_unit:f64,pub cost_per_accepted_record_lower:Option<f64>,pub cost_per_accepted_record_upper:Option<f64>,
    pub objective_value:Option<f64>,pub meets_finite_policy:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub reviewer:String,pub comparability_evidence:String,
    pub cost_unit:String,pub lot_size:usize,pub objective:cost::Objective,pub nominal_dimensional_within_limits:bool,
    pub minimum_joint_pass_fraction:f64,pub maximum_unknown_fraction:f64,pub baseline_route_id:String,
    pub preferred_route_id:Option<String>,pub pareto_route_ids:Vec<String>,pub routes:Vec<RouteResult>,
    pub analysis:Evaluated,pub requires_engineering_confirmation:bool,
}
fn fraction(x:f64)->bool{x.is_finite()&&(0.0..=1.0).contains(&x)}
fn present(s:&str)->bool{!s.trim().is_empty()}
fn observed(v:Option<bool>)->Outcome{match v{Some(true)=>Outcome::Pass,Some(false)=>Outcome::ObservedFailure,None=>Outcome::Unknown}}
fn pattern_status(v:&str)->Outcome{match v{"observed_pattern_pass"=>Outcome::Pass,"observed_fixed_or_size_failure"=>Outcome::ObservedFailure,"floating_failure_estimate_only"=>Outcome::NumericalEstimate,_=>Outcome::Unknown}}
fn dominates(a:&RouteResult,b:&RouteResult)->bool{
    let no_worse=a.total_cost_per_started_unit<=b.total_cost_per_started_unit&&a.pass_fraction_bounds[0]>=b.pass_fraction_bounds[0]&&a.unknown_fraction<=b.unknown_fraction&&
        a.targets.iter().zip(&b.targets).all(|(x,y)|x.pass_fraction_bounds[0]>=y.pass_fraction_bounds[0]);
    let strict=a.total_cost_per_started_unit<b.total_cost_per_started_unit||a.pass_fraction_bounds[0]>b.pass_fraction_bounds[0]||a.unknown_fraction<b.unknown_fraction||
        a.targets.iter().zip(&b.targets).any(|(x,y)|x.pass_fraction_bounds[0]>y.pass_fraction_bounds[0]);
    no_worse&&strict
}
pub(crate) fn validate_route_membership(r:&Request)->Result<(),String>{
    let a=r.analysis.joint();
    if !(2..=16).contains(&r.routes.len())||!present(&r.reviewer)||!present(&r.comparability_evidence)||!present(&r.cost_unit)||
        !(1..=100_000_000).contains(&r.lot_size)||!fraction(r.minimum_joint_pass_fraction)||!fraction(r.maximum_unknown_fraction)||
        a.model.continuation||a.model.cases.is_empty()||a.model.cases.len()>128{
        return Err("process comparison requires reviewed route evidence and independent bounded cases (continuation disabled)".into())
    }
    let ids:BTreeSet<_>=a.model.cases.iter().map(|v|v.id.as_str()).collect();
    if ids.len()!=a.model.cases.len()||ids.iter().any(|id|!present(id)||*id=="nominal"){return Err("invalid or duplicate route case identity".into())}
    validate_case_partition(&r.routes,&r.baseline_route_id,&ids)
}
/// Common explicit case-to-route partition and cost provenance validation.
pub(crate) fn validate_case_partition(route_inputs:&[Route],baseline_route_id:&str,ids:&BTreeSet<&str>)->Result<(),String>{
    if !(2..=16).contains(&route_inputs.len())||ids.is_empty(){return Err("invalid route partition inventory".into())}
    let mut seen=BTreeSet::new();let mut routes=BTreeSet::new();
    for route in route_inputs{
        if !present(&route.id)||!routes.insert(route.id.as_str())||!present(&route.process_evidence)||!present(&route.cost_evidence)||
            !cost::cost(route.recurring_cost_per_started_unit)||!cost::cost(route.setup_cost_per_lot)||
            route.case_ids.is_empty()||route.case_ids.len().saturating_add(route.unrepresented_records)>100_000||
            (route.unrepresented_records>0&&!route.unrepresented_evidence.as_deref().is_some_and(present)){
            return Err("invalid route inventory, cost or explicit unrepresented-record evidence".into())
        }
        for id in &route.case_ids{
            if !ids.contains(id.as_str())||!seen.insert(id.as_str()){return Err("route case IDs must be distinct, reviewed and assigned once".into())}
        }
    }
    if &seen!=ids||!routes.contains(baseline_route_id){return Err("all model cases must be assigned exactly once and baseline route must exist".into())}
    Ok(())
}
pub fn evaluate(exchange:&Exchange,cylinders:&fit::CylinderTrimInput,r:&Request)->Result<Report,String>{
    validate_route_membership(r)?;
    let a=r.analysis.joint();
    let mut inventory=BTreeMap::<(TargetKind,&str),Vec<FaceKey>>::new();
    for m in &a.model.measurements{inventory.insert((TargetKind::Dimension,m.id.as_str()),vec![m.a.face.clone(),m.b.face.clone()]);}
    for k in &a.checks{inventory.insert((TargetKind::Zone,k.id.as_str()),vec![k.feature.clone()]);}
    for g in r.analysis.patterns(){
        let mut faces=Vec::new();
        for m in &g.members{let k=a.checks.iter().find(|k|k.id==m.check_id).ok_or("unknown pattern member check")?;faces.push(k.feature.clone())}
        inventory.insert((TargetKind::Pattern,g.id.as_str()),faces);
    }
    let mut policies=BTreeMap::new();
    for t in &r.targets{
        let key=(t.kind,t.id.as_str());
        if !inventory.contains_key(&key)||!fraction(t.minimum_pass_fraction)||policies.insert(key,t.minimum_pass_fraction).is_some(){return Err("unknown or duplicate route target policy".into())}
    }
    let analysis=match &r.analysis{
        Analysis::Individual{request}=>Evaluated::Individual{report:joint::evaluate(exchange,request)?},
        Analysis::Pattern{request}=>Evaluated::Pattern{report:pattern::evaluate(exchange,cylinders,request)?},
    };
    let j=analysis.joint();let p=analysis.patterns();
    let nominal=j.propagation.nominal.measurements.as_ref().is_some_and(|m|m.len()==a.model.measurements.len()&&m.iter().all(|v|v.within_limits));
    let mut results=Vec::new();
    for route in &r.routes{
        let n=route.case_ids.len()+route.unrepresented_records;
        let mut count=Count{unknown:route.unrepresented_records,..Count::default()};
        let mut targets:Vec<_>=inventory.iter().map(|(&(kind,id),faces)|TargetResult{kind,id:id.to_owned(),faces:faces.clone(),required_pass_fraction:policies.get(&(kind,id)).copied(),
            count:Count{unknown:route.unrepresented_records,..Count::default()},pass_fraction_bounds:[0.0;2]}).collect();
        let mut cases=Vec::new();
        for id in &route.case_ids{
            let c=j.cases.iter().find(|c|c.case_id==*id).ok_or("missing route case result")?;
            let d=j.propagation.cases.iter().find(|c|c.id==*id).ok_or("missing route propagation result")?;
            let outcome=if let Some(p)=p{
                match p.cases.iter().find(|c|c.case_id==*id).ok_or("missing joint pattern case result")?.qualification_status{
                    "observed_pass"=>Outcome::Pass,"observed_failure"=>Outcome::ObservedFailure,"floating_failure_estimate_only"=>Outcome::NumericalEstimate,_=>Outcome::Unknown,
                }
            }else{match c.joint_classification{"observed_joint_pass"=>Outcome::Pass,"observed_joint_failure"=>Outcome::ObservedFailure,_=>Outcome::Unknown}};
            count.add(outcome);
            cases.push(CaseResult{case_id:id.clone(),variable_values:d.values.clone(),classification:outcome});
            for t in &mut targets{
                let v=match t.kind{
                    TargetKind::Dimension=>observed(d.measurements.as_ref().and_then(|m|m.iter().find(|v|v.id==t.id)).map(|v|v.within_limits)),
                    TargetKind::Zone=>observed(c.checks.iter().find(|v|v.check_id==t.id).and_then(|v|v.result.as_ref()).map(|v|v.observed_zone_pass)),
                    TargetKind::Pattern=>{
                        let group=p.and_then(|p|p.groups.iter().find(|g|g.id==t.id)).ok_or("missing route pattern result")?;
                        pattern_status(group.cases.iter().find(|c|c.case_id==*id).ok_or("missing route pattern case")?.status)
                    }
                };
                t.count.add(v);
            }
        }
        for t in &mut targets{t.pass_fraction_bounds=t.count.bounds(n)}
        let bounds=count.bounds(n);let unknown_fraction=count.unresolved() as f64/n as f64;
        let started=route.recurring_cost_per_started_unit+route.setup_cost_per_lot/r.lot_size as f64;
        if !started.is_finite(){return Err("route cost overflow".into())}
        let lo=cost::divide(started,bounds[1]);let hi=cost::divide(started,bounds[0]);
        let objective_value=match r.objective{cost::Objective::StartedUnitCost=>Some(started),cost::Objective::ConservativeCostPerAcceptedRecord=>hi};
        let meets=nominal&&bounds[0]>=r.minimum_joint_pass_fraction&&unknown_fraction<=r.maximum_unknown_fraction&&
            targets.iter().all(|t|t.required_pass_fraction.map_or(true,|v|t.pass_fraction_bounds[0]>=v))&&objective_value.is_some();
        results.push(RouteResult{id:route.id.clone(),process_evidence:route.process_evidence.clone(),cost_evidence:route.cost_evidence.clone(),unrepresented_records:route.unrepresented_records,
            unrepresented_evidence:route.unrepresented_evidence.clone(),records:n,cases,count,pass_fraction_bounds:bounds,unknown_fraction,targets,
            recurring_cost_per_started_unit:route.recurring_cost_per_started_unit,setup_cost_per_lot:route.setup_cost_per_lot,total_cost_per_started_unit:started,
            cost_per_accepted_record_lower:lo,cost_per_accepted_record_upper:hi,objective_value,meets_finite_policy:meets});
    }
    let preferred=results.iter().filter(|q|q.meets_finite_policy).min_by(|a,b|a.objective_value.unwrap_or(f64::INFINITY).total_cmp(&b.objective_value.unwrap_or(f64::INFINITY))
        .then_with(||b.pass_fraction_bounds[0].total_cmp(&a.pass_fraction_bounds[0])).then_with(||a.unknown_fraction.total_cmp(&b.unknown_fraction)).then_with(||a.id.cmp(&b.id))).map(|q|q.id.clone());
    let pareto=results.iter().filter(|a|!results.iter().any(|b|dominates(b,a))).map(|q|q.id.clone()).collect();
    Ok(Report{document_key:j.document_key.clone(),basis:"Fixed reviewed geometry, specifications and variable effect model; each explicit case belongs to one route only, with independent solve starts. Unknown, unrepresented and numerical-estimate records widen finite pass bounds. Route costs are user-supplied, not DFM inference; unequal record counts and unpaired cases are not causal or production yield estimates. Pattern groups do not certify a simultaneous fixture.",
        reviewer:r.reviewer.clone(),comparability_evidence:r.comparability_evidence.clone(),cost_unit:r.cost_unit.clone(),lot_size:r.lot_size,objective:r.objective,
        nominal_dimensional_within_limits:nominal,minimum_joint_pass_fraction:r.minimum_joint_pass_fraction,maximum_unknown_fraction:r.maximum_unknown_fraction,
        baseline_route_id:r.baseline_route_id.clone(),preferred_route_id:preferred,pareto_route_ids:pareto,routes:results,analysis,requires_engineering_confirmation:true})
}
