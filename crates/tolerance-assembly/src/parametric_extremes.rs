//! Bounded deterministic search of observed nonlinear assembly extremes.
//! No global interval certificate: only resolved local measurements establish
//! observed counterexamples. Unknown probes remain unknown.
use serde::{Deserialize,Serialize};
use std::collections::BTreeMap;
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{parametric_propagation::{Scenario,Model,Case,CaseReport,Value},parametric_pose};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Scenario,pub max_evaluations:usize,
    pub interior_seed_count:usize,pub max_poll_rounds:usize,
    pub initial_step_fraction:f64,pub minimum_step_fraction:f64,
    pub nominal_warm_start:bool,
}
#[derive(Debug,Serialize)]
pub struct Probe{
    pub id:String,pub values:Vec<f64>,pub measurements:Option<Vec<Value>>,
    pub status:&'static str,pub diagnostic:Option<String>,pub cold_retried:bool,
}
#[derive(Debug,Serialize)]
pub struct Extremum{pub probe_id:String,pub value_mm:f64,pub variables:Vec<f64>}
#[derive(Debug,Serialize)]
pub struct DirectionalSeed{
    pub measurement_id:String,pub objective:&'static str,pub values:Vec<f64>,
    pub missing_axis_ids:Vec<String>,pub additive_prediction_mm:Option<f64>,
    pub probe_id:Option<String>,pub observed_mm:Option<f64>,pub observed_minus_prediction_mm:Option<f64>,
    pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Target{
    pub measurement_id:String,pub a:FaceKey,pub b:FaceKey,pub limits_mm:[f64;2],
    pub observed_min:Option<Extremum>,pub observed_max:Option<Extremum>,
    pub observed_signed_margin_mm:Option<f64>,pub observed_violation_count:usize,
    pub observed_lower_margin_mm:Option<f64>,pub observed_upper_margin_mm:Option<f64>,
    pub observed_lower_violation_count:usize,pub observed_upper_violation_count:usize,
    pub controlling_observed_limit:Option<&'static str>,
    pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct PairEvidence{
    pub a_measurement_id:String,pub b_measurement_id:String,
    pub both_within_limits:usize,pub only_a_violates:usize,pub only_b_violates:usize,
    pub both_violate:usize,pub unresolved:usize,
    pub first_joint_violation:Option<Case>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub variable_order:Vec<String>,
    pub nominal:CaseReport,pub probes:Vec<Probe>,pub targets:Vec<Target>,
    pub resolved_probes:usize,pub unknown_probes:usize,pub observed_joint_violations:usize,
    pub termination:&'static str,pub poll_rounds:usize,pub controlling_cases:Vec<Case>,
    pub global_bounds_certified:bool,pub directional_seeds:Vec<DirectionalSeed>,
    pub pair_evidence:Vec<PairEvidence>,pub maximum_simultaneous_violations:Option<usize>,
    pub simultaneous_violation_witness:Option<Case>,
    pub joint_objective_poll_attempts:usize,pub joint_objective_new_probes:usize,
}
const PRIMES:[u32;48]=[2,3,5,7,11,13,17,19,23,29,31,37,41,43,47,53,59,61,67,71,73,79,83,89,97,101,103,107,109,113,127,131,137,139,149,151,157,163,167,173,179,181,191,193,197,199,211,223];
fn radical(mut k:usize,p:u32)->f64{
    let p=p as usize;let mut f=1.0;let mut x=0.0;
    while k>0{f/=p as f64;x+=f*(k%p) as f64;k/=p;}x
}
struct Search<'a,'b>{
    model:&'a Model<'b>,scenario:&'a Scenario,budget:usize,
    warm:Option<&'a [f64]>,baseline:Option<&'a [f64]>,
    seen:BTreeMap<Vec<u64>,usize>,probes:Vec<Probe>,
}
fn key(x:&[f64])->Vec<u64>{x.iter().map(|v|if *v==0.0{0}else{v.to_bits()}).collect()}
impl Search<'_,'_>{
    fn add(&mut self,x:Vec<f64>)->Result<Option<usize>,String>{
        let k=key(&x);
        if let Some(&i)=self.seen.get(&k){return Ok(Some(i))}
        if self.probes.len()>=self.budget{return Ok(None)}
        if x.len()!=self.scenario.variables.len()||x.iter().zip(&self.scenario.variables).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){
            return Err("extreme search probe outside reviewed bounds".into())
        }
        let i=self.probes.len();let id=format!("extreme/{i}");
        let q=self.model.solve(id.clone(),x,self.warm,self.baseline)?;
        if let Some(v)=&q.measurements{
            if v.len()!=self.scenario.measurements.len()||v.iter().zip(&self.scenario.measurements).any(|(v,m)|v.id!=m.id||!v.value_mm.is_finite()){
                return Err("extreme search target identity mismatch".into())
            }
        }
        self.probes.push(Probe{id,values:q.values,measurements:q.measurements,status:q.status,diagnostic:q.diagnostic,cold_retried:q.cold_retried});
        self.seen.insert(k,i);Ok(Some(i))
    }
    fn observed(&self,i:usize,target:usize)->Option<f64>{
        self.probes.get(i)?.measurements.as_ref()?.get(target).map(|v|v.value_mm)
    }
    fn joint_best(&self)->Option<usize>{
        // Prefer more simultaneously violated dimensions; on a tie, seek
        // the nearest remaining acceptance boundary. No distribution,
        // dimensional weighting, or independent marginal extrema enter this score.
        let mut best:Option<(usize,usize,f64)>=None;
        for (i,p) in self.probes.iter().enumerate(){
            let Some(values)=&p.measurements else{continue};
            let mut failures=0;let mut next_boundary=f64::INFINITY;
            for (v,t) in values.iter().zip(&self.scenario.measurements){
                if !v.within_limits{failures+=1;}else{
                    let margin=(v.value_mm-t.limits_mm[0]).min(t.limits_mm[1]-v.value_mm);
                    next_boundary=next_boundary.min(margin);
                }
            }
            if best.is_none_or(|(_,count,distance)|failures>count||(failures==count&&next_boundary<distance)){
                best=Some((i,failures,next_boundary));
            }
        }
        best.map(|(i,_,_)|i)
    }
    fn best(&self,target:usize,maximize:bool)->Option<usize>{
        let mut best:Option<(usize,f64)>=None;
        for (i,p) in self.probes.iter().enumerate(){
            let Some(v)=p.measurements.as_ref().and_then(|a|a.get(target))else{continue};
            if best.is_none_or(|(_,x)|if maximize{v.value_mm>x}else{v.value_mm<x}){best=Some((i,v.value_mm))}
        }
        best.map(|(i,_)|i)
    }
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let s=&r.model;let n=s.variables.len();let m=s.measurements.len();
    if !(1..=48).contains(&n)||!(1..=32).contains(&m)||!s.cases.is_empty()||
        !(1..=1024).contains(&r.max_evaluations)||r.interior_seed_count>256||r.max_poll_rounds>128||
        !r.initial_step_fraction.is_finite()||!r.minimum_step_fraction.is_finite()||
        r.minimum_step_fraction<=0.0||r.initial_step_fraction>1.0||r.initial_step_fraction<r.minimum_step_fraction{
        return Err("invalid deterministic extreme-search policy; scenario cases must be empty".into())
    }
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let planned=1usize.saturating_add(r.max_evaluations.saturating_mul(if r.nominal_warm_start{2}else{1}));
    let model=Model::new(exchange,s,planned)?;
    let nominal=model.solve("nominal".into(),vec![0.0;n],None,None)?;
    let baseline=nominal.measurements.as_ref().map(|v|v.iter().map(|v|v.value_mm).collect::<Vec<_>>());
    let warm=if r.nominal_warm_start{nominal.solution.as_ref().filter(|p|p.locally_satisfied).map(|p|p.solver.parameters.as_slice())}else{None};
    let mut search=Search{model:&model,scenario:s,budget:r.max_evaluations,warm,baseline:baseline.as_deref(),
        seen:BTreeMap::new(),probes:Vec::new()};
    // Count the cold nominal once; do not re-solve it as a new probe.
    search.probes.push(Probe{id:"nominal".into(),values:vec![0.0;n],measurements:nominal.measurements.clone(),status:nominal.status,
        diagnostic:nominal.diagnostic.clone(),cold_retried:nominal.cold_retried});
    search.seen.insert(key(&vec![0.0;n]),0);
    let mut termination="poll_round_limit";
    // Explore all-low/all-high corners and individual manufacturing axes.
    let lo:Vec<_>=s.variables.iter().map(|v|v.lower).collect();
    let hi:Vec<_>=s.variables.iter().map(|v|v.upper).collect();
    for x in [lo,hi]{if search.add(x)?.is_none(){termination="evaluation_budget";break}}
    'axis:for j in 0..n{for edge in [s.variables[j].lower,s.variables[j].upper]{
        let mut x=vec![0.0;n];x[j]=edge;if search.add(x)?.is_none(){termination="evaluation_budget";break 'axis}
    }}
    // Build mixed-sign seeds from actual single-axis measurements, not from
    // inferred correlations or a claim that the response is affine.
    // Missing endpoint evidence is disclosed; zero remains an admissible
    // fallback coordinate, but does not count as an observed endpoint.
    let mut axes=Vec::with_capacity(n);
    for (j,v) in s.variables.iter().enumerate(){
        let endpoints=[v.lower,v.upper].map(|edge|{
            let mut x=vec![0.0;n];x[j]=edge;
            search.seen.get(&key(&x)).copied()
        });
        axes.push(endpoints);
    }
    let mut directional_seeds=Vec::with_capacity(2*m);
    for (j,t) in s.measurements.iter().enumerate(){
        for maximize in [false,true]{
            let mut x=vec![0.0;n];let mut missing=Vec::new();
            let base=search.observed(0,j);let mut estimate=base;
            if let Some(b)=base{
                for (k,v) in s.variables.iter().enumerate(){
                    let mut best=b;
                    let mut complete=true;
                    for (edge,i) in [v.lower,v.upper].into_iter().zip(axes[k]){
                        let Some(y)=i.and_then(|i|search.observed(i,j))else{complete=false;continue};
                        let improves=if maximize{y>best}else{y<best};
                        if improves{best=y;x[k]=edge;}
                    }
                    if !complete{missing.push(v.id.clone());}
                    estimate=estimate.map(|z|z+(best-b)).filter(|z|z.is_finite());
                }
            }else{
                missing.extend(s.variables.iter().map(|v|v.id.clone()));
            }
            if !missing.is_empty(){estimate=None;}
            let i=if base.is_some(){search.add(x.clone())?}else{None};
            if base.is_some()&&i.is_none(){termination="evaluation_budget";}
            let observed=i.and_then(|i|search.observed(i,j));
            let difference=observed.zip(estimate).map(|(y,p)|y-p).filter(|d|d.is_finite());
            directional_seeds.push(DirectionalSeed{
                measurement_id:t.id.clone(),objective:if maximize{"maximum"}else{"minimum"},
                values:x,missing_axis_ids:missing,additive_prediction_mm:estimate,
                probe_id:i.map(|i|search.probes[i].id.clone()),observed_mm:observed,
                observed_minus_prediction_mm:difference,
                status:if base.is_none(){"nominal_unresolved"}else if i.is_none(){"budget_exhausted"}else if observed.is_none(){"probe_unresolved"}else{"probe_resolved"},
            });
        }
    }
    for k in 1..=r.interior_seed_count{
        let x=s.variables.iter().enumerate().map(|(j,v)|(v.lower+(v.upper-v.lower)*radical(k,PRIMES[j])).clamp(v.lower,v.upper)).collect();
        if search.add(x)?.is_none(){termination="evaluation_budget";break}
    }
    // Fair rotating objective order and coordinate selection. Every resolved
    // probe helps every target, not just the objective that generated it.
    let mut step=r.initial_step_fraction;let mut rounds=0;
    let objectives=2*m+if m>1{1}else{0};
    let mut joint_objective_poll_attempts=0;let mut joint_objective_new_probes=0;
    'round:for round in 0..r.max_poll_rounds{
        if search.probes.len()>=r.max_evaluations{termination="evaluation_budget";break}
        if step<r.minimum_step_fraction{termination="step_below_minimum";break}
        let j=round%n;
        let v=&s.variables[j];let width=v.upper-v.lower;
        for offset in 0..objectives{
            let objective=(offset+round)%objectives;let joint=objective==2*m;
            let center_index=if joint{search.joint_best()}else{search.best(objective/2,objective%2==1)};
            let Some(i)=center_index else{continue};
            let center=search.probes[i].values.clone();
            for direction in [-1.0,1.0]{
                let mut x=center.clone();x[j]=(x[j]+direction*step*width).clamp(v.lower,v.upper);
                let before=search.probes.len();
                if joint{joint_objective_poll_attempts+=1;}
                if search.add(x)?.is_none(){termination="evaluation_budget";break 'round}
                if joint&&search.probes.len()>before{joint_objective_new_probes+=1;}
            }
        }
        rounds+=1;
        if (round+1)%n==0{step*=0.5;}
    }
    if search.probes.len()>=r.max_evaluations{termination="evaluation_budget";}
    let mut targets=Vec::new();let mut chosen=std::collections::BTreeSet::new();
    for (j,t) in s.measurements.iter().enumerate(){
        let a=search.best(j,false);let b=search.best(j,true);
        for i in [a,b].into_iter().flatten(){if i!=0{chosen.insert(i);}}
        let extremum=|i:usize|{let p=&search.probes[i];Extremum{probe_id:p.id.clone(),value_mm:p.measurements.as_ref().unwrap()[j].value_mm,variables:p.values.clone()}};
        let min=a.map(extremum);let max=b.map(extremum);
        let lower_margin=min.as_ref().map(|a|a.value_mm-t.limits_mm[0]).filter(|x|x.is_finite());
        let upper_margin=max.as_ref().map(|b|t.limits_mm[1]-b.value_mm).filter(|x|x.is_finite());
        let margin=lower_margin.zip(upper_margin).map(|(a,b)|a.min(b));
        let controlling=lower_margin.zip(upper_margin).and_then(|(a,b)|{
            if a<b{Some("lower")}else if b<a{Some("upper")}else{None}
        });
        let lower_violations=search.probes.iter().filter(|p|p.measurements.as_ref().is_some_and(|v|v[j].value_mm<t.limits_mm[0])).count();
        let upper_violations=search.probes.iter().filter(|p|p.measurements.as_ref().is_some_and(|v|v[j].value_mm>t.limits_mm[1])).count();
        let violations=search.probes.iter().filter(|p|p.measurements.as_ref().is_some_and(|v|!v[j].within_limits)).count();
        targets.push(Target{measurement_id:t.id.clone(),a:t.a.face.clone(),b:t.b.face.clone(),limits_mm:t.limits_mm,
            observed_min:min,observed_max:max,observed_signed_margin_mm:margin,observed_violation_count:violations,
            observed_lower_margin_mm:lower_margin,observed_upper_margin_mm:upper_margin,
            observed_lower_violation_count:lower_violations,observed_upper_violation_count:upper_violations,
            controlling_observed_limit:controlling,
            status:if violations>0{"observed_counterexample"}else if a.is_none(){"no_resolved_probe"}else{"no_violation_observed_not_certified"}});
    }
    // Paired decisions must come from the very same resolved assembly pose
    // and input vector. Marginal extrema cannot establish simultaneous failure.
    let mut pair_evidence=Vec::with_capacity(m*(m-1)/2);
    for a in 0..m{for b in a+1..m{
        let mut row=PairEvidence{a_measurement_id:s.measurements[a].id.clone(),
            b_measurement_id:s.measurements[b].id.clone(),both_within_limits:0,
            only_a_violates:0,only_b_violates:0,both_violate:0,unresolved:0,first_joint_violation:None};
        for p in &search.probes{
            let Some(v)=&p.measurements else{row.unresolved+=1;continue};
            match (v[a].within_limits,v[b].within_limits){
                (true,true)=>row.both_within_limits+=1,
                (false,true)=>row.only_a_violates+=1,
                (true,false)=>row.only_b_violates+=1,
                (false,false)=>{
                    row.both_violate+=1;
                    if row.first_joint_violation.is_none(){
                        row.first_joint_violation=Some(Case{id:p.id.clone(),values:p.values.clone()});
                    }
                }
            }
        }
        pair_evidence.push(row);
    }}
    let mut simultaneous:Option<(usize,usize)>=None;
    for (i,p) in search.probes.iter().enumerate(){
        let Some(v)=&p.measurements else{continue};
        let count=v.iter().filter(|v|!v.within_limits).count();
        if simultaneous.is_none_or(|(_,previous)|count>previous){simultaneous=Some((i,count));}
    }
    let maximum_simultaneous_violations=simultaneous.map(|(_,count)|count);
    let simultaneous_violation_witness=simultaneous.filter(|(_,count)|*count>0).map(|(i,_)|{
        if i!=0{chosen.insert(i);}
        Case{id:search.probes[i].id.clone(),values:search.probes[i].values.clone()}
    });
    let controlling_cases=chosen.into_iter().map(|i|Case{id:search.probes[i].id.clone(),values:search.probes[i].values.clone()}).collect();
    let resolved=search.probes.iter().filter(|p|p.measurements.is_some()).count();
    let violations=search.probes.iter().filter(|p|p.measurements.as_ref().is_some_and(|v|v.iter().any(|v|!v.within_limits))).count();
    let probes=search.probes;let unknown=probes.len()-resolved;
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Deterministic nominal, box corners, axis endpoints, mixed-sign seeds guided by resolved axis responses, low-discrepancy interior seeds and bounded rotating coordinate polls over individual extremes and (for multiple targets) simultaneous failure count. Every probe uses the same existing local nonlinear solver and start policy. Observed extrema are inner observations, not certified outer bounds; unresolved local searches remain unknown. Controlling cases can be re-solved independently. Pair counts are deterministic search observations, not probabilities or population quality estimates.",
        variable_order:s.variables.iter().map(|v|v.id.clone()).collect(),nominal,probes,targets,resolved_probes:resolved,
        unknown_probes:unknown,observed_joint_violations:violations,termination,poll_rounds:rounds,controlling_cases,global_bounds_certified:false,directional_seeds,pair_evidence,maximum_simultaneous_violations,simultaneous_violation_witness,joint_objective_poll_attempts,joint_objective_new_probes})
}
