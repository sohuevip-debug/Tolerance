//! Replay explicit manufacturing offsets with the existing solver and
//! measurement kernel. Rigid meshes do not represent manufactured surfaces.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeSet,BTreeMap};
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_propagation::{Scenario,Model,CaseReport,MeasurementGeometry},parametric_pose,parametric_constraints::Witness};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Expectation{pub measurement_id:String,pub expected_mm:f64,pub allowed_difference_mm:f64}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Scenario,pub replay_id:String,pub case_id:String,pub values:Vec<f64>,
    pub engineering_source:String,pub nominal_warm_start:bool,pub expected:Vec<Expectation>,
}
#[derive(Debug,Serialize)]
pub struct Target{
    pub measurement_id:String,pub a:Witness,pub b:Witness,pub limits_mm:[f64;2],pub measurement_source:String,pub nominal:Option<MeasurementGeometry>,pub case:Option<MeasurementGeometry>,
    pub deviation_mm:Option<f64>,pub case_within_limits:Option<bool>,
    pub expected_mm:Option<f64>,pub allowed_difference_mm:Option<f64>,pub reproduction_difference_mm:Option<f64>,pub expectation_met:Option<bool>,pub expectation_status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct ReplayVariable{
    pub id:String,pub unit:String,pub source:String,pub reviewed_bounds:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub replay_id:String,pub engineering_source:String,pub basis:&'static str,
    pub variable_order:Vec<String>,pub reviewed_variables:Vec<ReplayVariable>,pub nominal_warm_start_requested:bool,
    pub nominal:CaseReport,pub case:CaseReport,pub targets:Vec<Target>,
    pub expected_count:usize,pub reproduced_count:usize,pub mismatch_count:usize,pub unresolved_expected_count:usize,
    pub expected_values_reproduced:Option<bool>,pub status:&'static str,
}
fn geometries(model:&Model<'_>,case:&CaseReport)->Result<BTreeMap<String,MeasurementGeometry>,String>{
    let Some(values)=&case.measurements else{return Ok(BTreeMap::new())};
    let r=case.solution.as_ref().filter(|r|r.locally_satisfied).ok_or("measurement result lacks locally satisfied pose")?;
    let g=model.measurement_geometry(r,&case.values)?;
    if g.len()!=values.len()||g.iter().zip(values).any(|(g,v)|g.id!=v.id||(g.geometry.value_mm-v.value_mm).abs()>1e-10){
        return Err("replay annotation and measurement mismatch".into())
    }
    Ok(g.into_iter().map(|g|(g.id.clone(),g)).collect())
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let s=&r.model;
    if r.replay_id.trim().is_empty()||r.case_id.trim().is_empty()||r.case_id=="nominal"||r.engineering_source.trim().is_empty()||
        r.values.len()!=s.variables.len()||r.values.iter().zip(&s.variables).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper)||
        r.expected.len()>s.measurements.len(){return Err("invalid replay scope or manufacturing offsets".into())}
    let mut ids=BTreeSet::new();
    for e in &r.expected{
        if !ids.insert(e.measurement_id.as_str())||!s.measurements.iter().any(|m|m.id==e.measurement_id)||
            !e.expected_mm.is_finite()||e.expected_mm.abs()>1e12||!e.allowed_difference_mm.is_finite()||e.allowed_difference_mm<0.0{
            return Err("invalid replay measurement expectation".into())
        }
    }
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let model=Model::new(exchange,s,if r.nominal_warm_start{3}else{2})?;
    let nominal=model.solve("nominal".into(),vec![0.0;s.variables.len()],None,None)?;
    let baseline=nominal.measurements.as_ref().map(|v|v.iter().map(|v|v.value_mm).collect::<Vec<_>>());
    let warm=if r.nominal_warm_start{nominal.solution.as_ref().filter(|q|q.locally_satisfied).map(|q|q.solver.parameters.as_slice())}else{None};
    let case=model.solve(r.case_id.clone(),r.values.clone(),warm,baseline.as_deref())?;
    let mut ng=geometries(&model,&nominal)?;let mut cg=geometries(&model,&case)?;
    let mut targets=Vec::new();
    for t in &s.measurements{
        let a=ng.remove(&t.id);let b=cg.remove(&t.id);
        let expected=r.expected.iter().find(|e|e.measurement_id==t.id);
        let diff=b.as_ref().zip(expected).map(|(b,e)|b.geometry.value_mm-e.expected_mm);
        let met=diff.zip(expected).map(|(d,e)|d.abs()<=e.allowed_difference_mm);
        let within=b.as_ref().map(|g|g.geometry.value_mm>=t.limits_mm[0]&&g.geometry.value_mm<=t.limits_mm[1]);
        targets.push(Target{measurement_id:t.id.clone(),a:t.a.clone(),b:t.b.clone(),limits_mm:t.limits_mm,measurement_source:t.source.clone(),deviation_mm:a.as_ref().zip(b.as_ref()).map(|(a,b)|b.geometry.value_mm-a.geometry.value_mm),
            nominal:a,case:b,case_within_limits:within,expected_mm:expected.map(|e|e.expected_mm),allowed_difference_mm:expected.map(|e|e.allowed_difference_mm),reproduction_difference_mm:diff,expectation_met:met,
            expectation_status:match (expected,met){(None,_)=>"not_requested",(Some(_),None)=>"unresolved",(Some(_),Some(true))=>"matched",(Some(_),Some(false))=>"mismatch"}});
    }
    let expected_count=r.expected.len();
    let reproduced_count=targets.iter().filter(|t|t.expectation_met==Some(true)).count();
    let mismatch_count=targets.iter().filter(|t|t.expectation_met==Some(false)).count();
    let unresolved_expected_count=expected_count-reproduced_count-mismatch_count;
    let expected_values_reproduced=if r.expected.is_empty()||case.measurements.is_none(){None}else{
        Some(targets.iter().filter(|t|t.expected_mm.is_some()).all(|t|t.expectation_met==Some(true)))
    };
    let status=if case.measurements.is_none(){"replay_unresolved_not_infeasibility"}else if expected_values_reproduced==Some(false){
        "replay_observed_different_local_measurement"
    }else{"replay_local_measurements_observed"};
    Ok(Report{document_key:exchange.document_key.clone(),replay_id:r.replay_id.clone(),engineering_source:r.engineering_source.clone(),
        basis:"Explicit case re-solved from common nominal/cold start, not a saved pose. Manufactured witness geometry uses the same numerical measurement formula. Rigid display meshes do not represent local manufactured face deformation; mismatch may reflect local solution selection. No global feasibility certificate.",
        variable_order:s.variables.iter().map(|v|v.id.clone()).collect(),
        reviewed_variables:s.variables.iter().map(|v|ReplayVariable{id:v.id.clone(),unit:v.unit.clone(),source:v.source.clone(),reviewed_bounds:[v.lower,v.upper]}).collect(),
        nominal_warm_start_requested:r.nominal_warm_start,nominal,case,targets,
        expected_count,reproduced_count,mismatch_count,unresolved_expected_count,expected_values_reproduced,status})
}
