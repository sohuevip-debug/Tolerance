//! Deterministic manufacturing-case continuation on one reviewed parametric
//! assembly. Shared variable bindings perturb local feature witnesses before
//! the same multi-body finite contact solve. Not a worst-case or yield proof.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::sdt::Variable;
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,WorldPatch,Sample}};
use crate::{parametric_pose as solver,parametric_constraints::{self,Witness},parametric_contact::{add,sub,norm,dot},finite_position as pose};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Effect{
    /// Constant displacement in nominal world frame, applied before body pose.
    Translation{mm_per_unit:V},
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Binding{pub variable_id:String,pub face:FaceKey,pub occt_tshape_id:u64,pub source:String,pub effect:Effect}
#[derive(Clone,Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum MeasureKind{
    SignedNormalGap,
    ProjectedDistance{direction_world:V,direction_follows_a:bool},
    PointDistance,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub a:Witness,pub b:Witness,pub kind:MeasureKind,
    pub limits_mm:[f64;2],pub source:String,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Case{pub id:String,pub values:Vec<f64>}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub assembly:solver::Scenario,pub variables:Vec<Variable>,pub bindings:Vec<Binding>,
    pub measurements:Vec<Measurement>,pub cases:Vec<Case>,
    /// Use previous locally satisfied result as initial state; cold retry on
    /// an unresolved continuation. Results can be path dependent.
    pub continuation:bool,
}
#[derive(Clone,Debug,Serialize)]
pub struct Value{pub id:String,pub value_mm:f64,pub deviation_from_baseline_mm:Option<f64>,pub within_limits:bool}
#[derive(Debug,Serialize)]
pub struct CaseReport{
    pub id:String,pub values:Vec<f64>,pub warm_started:bool,pub cold_retried:bool,
    pub solution:solver::Report,pub measurements:Option<Vec<Value>>,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct MeasurementSummary{
    pub id:String,pub baseline_mm:Option<f64>,pub observed_range_mm:Option<[f64;2]>,pub observed_deviation_range_mm:Option<[f64;2]>,
    pub controlling_min_case:Option<String>,pub controlling_max_case:Option<String>,pub observed_out_of_limits:usize,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub model:&'static str,pub variable_order:Vec<String>,pub bindings:Vec<Binding>,
    pub nominal:CaseReport,pub cases:Vec<CaseReport>,pub summaries:Vec<MeasurementSummary>,
    pub satisfied_cases:usize,pub unresolved_cases:usize,pub all_observed_within_limits:Option<bool>,
}
fn finite(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
fn interval(r:[f64;2])->bool{r.iter().copied().all(finite)&&r[0]<=r[1]}
struct Model<'a>{exchange:&'a Exchange,s:&'a Scenario,patches:Vec<WorldPatch>,binding_indices:Vec<usize>}
impl<'a> Model<'a>{
    fn new(exchange:&'a Exchange,s:&'a Scenario)->Result<Self,String>{
        if exchange.document_key!=s.assembly.document_key||s.variables.is_empty()||s.variables.len()>48||s.bindings.is_empty()||s.bindings.len()>512||
            s.measurements.is_empty()||s.measurements.len()>32||s.cases.is_empty()||s.cases.len()>128{return Err("invalid propagation dimensions".into())}
        let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
        let parts:BTreeSet<_>=s.assembly.parts.iter().map(|p|p.occurrence_key.as_str()).collect();
        let mut eligible=BTreeSet::new();let mut measurement_ids=BTreeSet::new();
        for m in &s.assembly.mates{eligible.insert(m.a.face.clone());eligible.insert(m.b.face.clone());}
        for m in &s.measurements{
            if m.id.trim().is_empty()||!measurement_ids.insert(&m.id)||m.source.trim().is_empty()||!interval(m.limits_mm)||
                (m.a.face==m.b.face&&m.a.uv==m.b.uv)||
                !parts.contains(m.a.face.occurrence_key.as_str())||!parts.contains(m.b.face.occurrence_key.as_str()){
                return Err("invalid functional witness".into())
            }
            if let MeasureKind::ProjectedDistance{direction_world:d,..}=&m.kind{
                if !d.iter().copied().all(finite)||(norm(*d)-1.0).abs()>1e-9{return Err("measurement direction must be unit".into())}
            }
            for w in [&m.a,&m.b]{parametric_constraints::sample(&patches,w)?;eligible.insert(w.face.clone());}
        }
        let mut ids=BTreeMap::new();
        for (i,v) in s.variables.iter().enumerate(){
            if v.id.trim().is_empty()||v.unit.trim().is_empty()||v.source.trim().is_empty()||
                !interval([v.lower,v.upper])||v.lower>0.0||v.upper<0.0||ids.insert(v.id.as_str(),i).is_some(){
                return Err("variable requires valid evidence and signed interval containing nominal zero".into())
            }
        }
        let mut binding_indices=Vec::new();let mut used=BTreeSet::new();let mut unique=BTreeSet::new();
        for b in &s.bindings{
            let i=*ids.get(b.variable_id.as_str()).ok_or("unknown manufacturing variable")?;
            if b.source.trim().is_empty()||!eligible.contains(&b.face)||
                !patches.iter().any(|p|p.key==b.face&&p.occt_tshape_id==b.occt_tshape_id){return Err("unbound or unreviewed manufacturing face".into())}
            let amp=s.variables[i].lower.abs().max(s.variables[i].upper.abs());
            match &b.effect{Effect::Translation{mm_per_unit:v}=>{
                if !v.iter().copied().all(finite)||norm(*v)==0.0||norm(*v)*amp>1e6||!unique.insert((i,b.face.clone(),0u8)){
                    return Err("invalid or duplicate translation effect".into())
                }
            }}
            binding_indices.push(i);used.insert(i);
        }
        if used.len()!=s.variables.len(){return Err("unused manufacturing variable".into())}
        let mut case_ids=BTreeSet::new();
        for c in &s.cases{
            if c.id.trim().is_empty()||c.id=="nominal"||!case_ids.insert(&c.id)||c.values.len()!=s.variables.len()||
                c.values.iter().zip(&s.variables).any(|(x,v)|!finite(*x)||*x<v.lower||*x>v.upper){return Err("invalid manufacturing case".into())}
        }
        // Bound total worst-case nonlinear residual work, including retry.
        let solves=1usize.saturating_add(s.cases.len().saturating_mul(if s.continuation{2}else{1}));
        let work=solves.saturating_mul(s.assembly.max_iterations).saturating_mul(205).saturating_mul(s.assembly.mates.len());
        if work>30_000_000{return Err("propagation nonlinear work budget exceeded".into())}
        Ok(Self{exchange,s,patches,binding_indices})
    }
    fn vary(&self,p:&WorldPatch,_uv:[f64;2],mut q:Sample,x:&[f64])->Result<Sample,String>{
        for (b,i) in self.s.bindings.iter().zip(&self.binding_indices){
            if b.face!=p.key{continue}
            match &b.effect{Effect::Translation{mm_per_unit:v}=>{q.point_mm=add(q.point_mm,v.map(|v|v*x[*i]));}}
        }
        if !q.point_mm.iter().chain(q.normal.iter()).copied().all(finite){return Err("feature perturbation overflow".into())}
        Ok(q)
    }
    fn measurement_values(&self,r:&solver::Report,x:&[f64],baseline:Option<&[f64]>)->Result<Vec<Value>,String>{
        let poses:BTreeMap<_,_>=r.parts.iter().map(|p|(p.occurrence_key.as_str(),&p.pose)).collect();
        let mut out=Vec::new();
        for (i,m) in self.s.measurements.iter().enumerate(){
            let (pa,a)=parametric_constraints::sample(&self.patches,&m.a)?;
            let (pb,b)=parametric_constraints::sample(&self.patches,&m.b)?;
            let a=self.vary(pa,m.a.uv,a,x)?;let b=self.vary(pb,m.b.uv,b,x)?;
            let ta=*poses.get(m.a.face.occurrence_key.as_str()).ok_or("missing measurement pose A")?;
            let tb=*poses.get(m.b.face.occurrence_key.as_str()).ok_or("missing measurement pose B")?;
            let delta=sub(pose::transform(b.point_mm,tb),pose::transform(a.point_mm,ta));
            let value=match &m.kind{
                MeasureKind::SignedNormalGap=>dot(delta,pose::rotate(a.normal,ta.rotation_vector_rad)),
                MeasureKind::ProjectedDistance{direction_world,direction_follows_a}=>dot(delta,if *direction_follows_a{pose::rotate(*direction_world,ta.rotation_vector_rad)}else{*direction_world}),
                MeasureKind::PointDistance=>norm(delta),
            };
            if !finite(value){return Err("functional measurement overflow".into())}
            out.push(Value{id:m.id.clone(),value_mm:value,deviation_from_baseline_mm:baseline.map(|v|value-v[i]),
                within_limits:value>=m.limits_mm[0]&&value<=m.limits_mm[1]});
        }
        Ok(out)
    }
    fn solve(&self,id:String,x:Vec<f64>,warm:Option<&[f64]>,baseline:Option<&[f64]>)->Result<CaseReport,String>{
        let vary=|p:&WorldPatch,uv:[f64;2],q:Sample|self.vary(p,uv,q,&x);
        let mut r=solver::evaluate_variant(self.exchange,&self.s.assembly,&vary,warm)?;
        let retry=warm.is_some()&&!r.locally_satisfied;
        if retry{r=solver::evaluate_variant(self.exchange,&self.s.assembly,&vary,None)?}
        let measurements=if r.locally_satisfied{Some(self.measurement_values(&r,&x,baseline)?)}else{None};
        let status=if measurements.is_some(){"local_solution_observed"}else{"unresolved_local_search_not_infeasible"};
        Ok(CaseReport{id,values:x,warm_started:warm.is_some(),cold_retried:retry,solution:r,measurements,status})
    }
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    let model=Model::new(exchange,s)?;
    let nominal=model.solve("nominal".into(),vec![0.0;s.variables.len()],None,None)?;
    let baseline=nominal.measurements.as_ref().map(|m|m.iter().map(|v|v.value_mm).collect::<Vec<_>>());
    let mut seed=nominal.solution.locally_satisfied.then(||nominal.solution.solver.parameters.clone());
    let mut reports=Vec::new();
    for c in &s.cases{
        let warm=if s.continuation{seed.as_deref()}else{None};
        let r=model.solve(c.id.clone(),c.values.clone(),warm,baseline.as_deref())?;
        if r.solution.locally_satisfied{seed=Some(r.solution.solver.parameters.clone())}
        reports.push(r);
    }
    let mut summaries=Vec::new();
    for (i,m) in s.measurements.iter().enumerate(){
        let mut low:Option<(f64,String)>=None;let mut high:Option<(f64,String)>=None;let mut violations=0;
        for r in &reports{if let Some(values)=&r.measurements{
            let v=&values[i];if !v.within_limits{violations+=1}
            if low.as_ref().is_none_or(|q|v.value_mm<q.0){low=Some((v.value_mm,r.id.clone()))}
            if high.as_ref().is_none_or(|q|v.value_mm>q.0){high=Some((v.value_mm,r.id.clone()))}
        }}
        let range=low.as_ref().zip(high.as_ref()).map(|(l,h)|[l.0,h.0]);
        let base=baseline.as_ref().map(|v|v[i]);
        summaries.push(MeasurementSummary{id:m.id.clone(),baseline_mm:base,observed_range_mm:range,
            observed_deviation_range_mm:range.zip(base).map(|(r,b)|r.map(|x|x-b)),
            controlling_min_case:low.map(|x|x.1),controlling_max_case:high.map(|x|x.1),observed_out_of_limits:violations});
    }
    let satisfied=reports.iter().filter(|r|r.measurements.is_some()).count();let unresolved=reports.len()-satisfied;
    let observed_pass=if summaries.iter().any(|m|m.observed_out_of_limits>0){Some(false)}else if unresolved==0{Some(true)}else{None};
    Ok(Report{document_key:exchange.document_key.clone(),model:"Explicit deterministic shared variable cases; finite local pose and sliding re-solve; observed functional measurements only; continuation may select different local solutions; not worst-case enclosure, probability or solid interference",
        variable_order:s.variables.iter().map(|v|v.id.clone()).collect(),bindings:s.bindings.clone(),nominal,cases:reports,summaries,
        satisfied_cases:satisfied,unresolved_cases:unresolved,all_observed_within_limits:observed_pass})
}
