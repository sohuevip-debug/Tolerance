//! Bounded continuous process-offset allocation using coordinate polling,
//! explicit piecewise-linear cost evidence, and common joint process records.
//! Local sampled optimization; no differentiability or global guarantee.
use serde::{Deserialize,Serialize};
use std::{collections::BTreeMap,cmp::Ordering};
use tolerance_drafton_bridge::exchange::Exchange;
use tolerance_core::process_records::Metadata;
use crate::{parametric_allocation as discrete,parametric_pose,parametric_quality::ProcessInput,
    parametric_propagation::{Scenario as Propagation,Model,CaseReport}};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Knot{pub offset_scale:f64,pub cost_per_unit:f64}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Curve{
    pub variable_id:String,pub engineering_evidence:String,
    /// Increasing positive scales, includes nominal baseline scale 1 exactly.
    /// Linear cost interpolation within these reviewed knots only.
    pub knots:Vec<Knot>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Propagation,pub process:ProcessInput,pub curves:Vec<Curve>,
    /// max_combinations is interpreted here as the maximum unique evaluations.
    pub policy:discrete::Policy,pub initial_step_fraction:f64,pub minimum_step_fraction:f64,pub max_rounds:usize,
}
#[derive(Debug,Serialize)]
pub struct Iteration{
    pub round:usize,pub step_fraction:f64,pub incumbent_before:usize,pub incumbent_after:usize,
    pub coordinate_new_evaluations:usize,pub knot_new_evaluations:usize,pub paired_new_evaluations:usize,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub cost_unit:String,pub process:Metadata,
    pub nominal:CaseReport,pub nominal_within_all_limits:bool,
    pub evaluations:Vec<discrete::Alternative>,pub iterations:Vec<Iteration>,
    pub baseline_index:usize,pub final_incumbent_index:usize,pub recommended_index:Option<usize>,
    pub cost_change_from_baseline:Option<f64>,pub pareto_indices:Vec<usize>,pub termination:&'static str,
}
fn fraction(x:f64)->bool{x.is_finite()&&(0.0..=1.0).contains(&x)}
fn choice(c:&Curve,v:&tolerance_core::sdt::Variable,x:f64)->Result<discrete::Choice,String>{
    let lo=c.knots.first().ok_or("missing curve lower bound")?;
    let hi=c.knots.last().ok_or("missing curve upper bound")?;
    if !x.is_finite()||x<lo.offset_scale||x>hi.offset_scale{return Err("scale outside reviewed interpolation domain".into())}
    let cost=if let Some(k)=c.knots.iter().find(|k|k.offset_scale==x){k.cost_per_unit}else{
        let pair=c.knots.windows(2).find(|w|w[0].offset_scale<x&&x<w[1].offset_scale).ok_or("missing scale interpolation segment")?;
        let t=(x-pair[0].offset_scale)/(pair[1].offset_scale-pair[0].offset_scale);
        pair[0].cost_per_unit*(1.0-t)+pair[1].cost_per_unit*t
    };
    if !cost.is_finite(){return Err("interpolated process cost overflow".into())}
    Ok(discrete::Choice{variable_id:v.id.clone(),level:discrete::Level{id:format!("continuous/{:016x}",x.to_bits()),
        offset_scale:x,cost_per_unit:cost,engineering_evidence:c.engineering_evidence.clone()},reviewed_domain:[v.lower,v.upper]})
}
fn violation(a:&discrete::Alternative,p:&discrete::Policy)->f64{
    (p.minimum_joint_pass_fraction-a.joint_pass_fraction_bounds[0]).max(0.0)+
    (a.unknown_fraction-p.max_unknown_fraction).max(0.0)+
    a.targets.iter().map(|q|(q.required_pass_fraction-q.pass_fraction_bounds[0]).max(0.0)).sum::<f64>()
}
fn order(a:&discrete::Alternative,b:&discrete::Alternative,p:&discrete::Policy)->Ordering{
    // Prefer sample-feasible configurations, then total violation, then cost.
    (!a.meets_sample_policy).cmp(&(!b.meets_sample_policy))
        .then(violation(a,p).total_cmp(&violation(b,p)))
        .then(a.total_cost_per_unit.total_cmp(&b.total_cost_per_unit))
        .then(b.joint_pass.cmp(&a.joint_pass)).then(a.unknown_fraction.total_cmp(&b.unknown_fraction))
}
struct Search<'a,'b>{
    model:&'a Model<'b>,request:&'a Request,records:&'a [Vec<f64>],
    warm:Option<&'a [f64]>,base:Option<&'a [f64]>,nominal_ok:bool,
    seen:BTreeMap<Vec<u64>,usize>,evaluations:Vec<discrete::Alternative>,
}
impl Search<'_,'_>{
    fn probe(&mut self,x:&[f64])->Result<Option<usize>,String>{
        let key:Vec<_>=x.iter().map(|x|x.to_bits()).collect();
        if let Some(&i)=self.seen.get(&key){return Ok(Some(i))}
        if self.evaluations.len()>=self.request.policy.max_combinations{return Ok(None)}
        let s=&self.request.model;
        let choices=self.request.curves.iter().zip(&s.variables).zip(x).map(|((c,v),x)|choice(c,v,*x))
            .collect::<Result<Vec<_>,String>>()?;
        let index=self.evaluations.len();
        let a=discrete::evaluate_choices(self.model,s,&self.request.policy,self.records,self.warm,self.base,
            self.nominal_ok,index,choices)?;
        self.evaluations.push(a);self.seen.insert(key,index);Ok(Some(index))
    }
    fn better(&self,a:usize,b:usize)->bool{
        order(&self.evaluations[a],&self.evaluations[b],&self.request.policy)==Ordering::Less
    }
    fn scales(&self,i:usize)->Vec<f64>{self.evaluations[i].choices.iter().map(|c|c.level.offset_scale).collect()}
}
pub fn optimize(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let s=&r.model;let p=&r.policy;let n=s.variables.len();let m=s.measurements.len();
    if n==0||n>48||m==0||m>32||r.curves.len()!=n||p.targets.len()!=m||p.cost_unit.trim().is_empty()||
        !fraction(p.minimum_joint_pass_fraction)||!fraction(p.max_unknown_fraction)||
        !(1..=256).contains(&p.max_combinations)||!(1..=4096).contains(&p.max_records)||!s.cases.is_empty()||
        !fraction(r.initial_step_fraction)||!fraction(r.minimum_step_fraction)||r.minimum_step_fraction<=0.0||
        r.initial_step_fraction<r.minimum_step_fraction||!(1..=128).contains(&r.max_rounds){
        return Err("invalid continuous allocation policy".into())
    }
    let mut bounds=Vec::new();
    for (c,v) in r.curves.iter().zip(&s.variables){
        if c.variable_id!=v.id||c.engineering_evidence.trim().is_empty()||!(1..=64).contains(&c.knots.len())||
            !c.knots.iter().any(|k|k.offset_scale==1.0)||c.knots.iter().any(|k|!k.offset_scale.is_finite()||
                k.offset_scale<=0.0||k.offset_scale>100.0||!k.cost_per_unit.is_finite()||!(0.0..=1e12).contains(&k.cost_per_unit))||
            c.knots.windows(2).any(|w|w[0].offset_scale>=w[1].offset_scale){
            return Err("invalid cost curve or missing explicit baseline knot".into())
        }
        bounds.push([c.knots[0].offset_scale,c.knots[c.knots.len()-1].offset_scale]);
    }
    for (t,q) in p.targets.iter().zip(&s.measurements){
        if t.measurement_id!=q.id||!fraction(t.minimum_pass_fraction){return Err("continuous target identity or threshold mismatch".into())}
    }
    let metadata=r.process.metadata()?;
    if metadata.records==0||metadata.records>p.max_records||
        p.max_combinations.saturating_mul(metadata.records).saturating_mul(n.max(m))>10_000_000{
        return Err("continuous sample work budget exceeded".into())
    }
    let planned=1usize.saturating_add(p.max_combinations.saturating_mul(metadata.records).saturating_mul(if p.nominal_warm_start{2}else{1}));
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let model=Model::new(exchange,s,planned)?;
    let ids:Vec<_>=s.variables.iter().map(|v|v.id.clone()).collect();let mut records=Vec::new();
    let meta=r.process.visit(&ids,p.max_records,|x|{
        if x.len()!=n||x.iter().any(|v|!v.is_finite()){return Err("invalid continuous allocation process record".into())}
        records.push(x.to_vec());Ok(())
    })?;
    if records.len()!=metadata.records||records.len()!=meta.records{return Err("continuous allocation record mismatch".into())}
    let nominal=model.solve("nominal".into(),vec![0.0;n],None,None)?;
    let nominal_ok=nominal.measurements.as_ref().is_some_and(|v|v.len()==m&&v.iter().all(|q|q.within_limits));
    let base=nominal.measurements.as_ref().map(|v|v.iter().map(|q|q.value_mm).collect::<Vec<_>>());
    let warm=if p.nominal_warm_start{nominal.solution.as_ref().filter(|q|q.locally_satisfied).map(|q|q.solver.parameters.as_slice())}else{None};
    let mut search=Search{model:&model,request:r,records:&records,warm,base:base.as_deref(),nominal_ok,
        seen:BTreeMap::new(),evaluations:Vec::new()};
    let baseline=search.probe(&vec![1.0;n])?.ok_or("continuous baseline not evaluated")?;
    let mut incumbent=baseline;
    let tight:Vec<_>=bounds.iter().map(|v|v[0]).collect();
    if let Some(i)=search.probe(&tight)?{if search.better(i,incumbent){incumbent=i}}
    let loose:Vec<_>=bounds.iter().map(|v|v[1]).collect();
    if let Some(i)=search.probe(&loose)?{if search.better(i,incumbent){incumbent=i}}
    let mut step=r.initial_step_fraction;let mut iterations=Vec::new();let mut termination="round_limit";
    for round in 0..r.max_rounds{
        if search.evaluations.len()>=p.max_combinations{termination="evaluation_budget";break}
        if step<r.minimum_step_fraction{termination="step_below_minimum";break}
        let before=incumbent;let center=search.scales(before);let mut best=before;let mut exhausted=false;
        let mut coordinate_new=0;let mut knot_new=0;let mut paired_new=0;
        // Rotate variable order so the same prefix does not always receive
        // the remaining unique-evaluation budget.
        'poll:for k in 0..n{
            let i=(k+round)%n;
            let [lo,hi]=bounds[i];if hi==lo{continue}
            for direction in [-1.0,1.0]{
                let mut x=center.clone();x[i]=(x[i]+direction*step*(hi-lo)).clamp(lo,hi);
                if x[i]==center[i]{continue}
                let count=search.evaluations.len();
                match search.probe(&x)?{
                    Some(j)=>{if search.better(j,best){best=j};coordinate_new+=search.evaluations.len()-count;}
                    None=>{exhausted=true;break 'poll}
                }
            }
        }
        // The cost function changes slope at reviewed knots. If the regular
        // poll stalls, try adjacent knots, not extrapolated costs.
        if !exhausted&&best==before{
            'knots:for k in 0..n{
                let i=(k+round)%n;let knots=&r.curves[i].knots;
                let left=knots.iter().rev().find(|q|q.offset_scale<center[i]);
                let right=knots.iter().find(|q|q.offset_scale>center[i]);
                for q in [left,right].into_iter().flatten(){
                    let mut x=center.clone();x[i]=q.offset_scale;
                    let count=search.evaluations.len();
                    match search.probe(&x)?{
                        Some(j)=>{if search.better(j,best){best=j};knot_new+=search.evaluations.len()-count;}
                        None=>{exhausted=true;break 'knots}
                    }
                }
            }
        }
        // At a coordinate-wise stall, allow paired scale changes. A shared
        // functional dimension can make two changes useful together even
        // when neither improves the sample policy on its own.
        if !exhausted&&best==before&&n>1{
            let stride=1+round%(n-1);
            let mut pairs=std::collections::BTreeSet::new();
            'pairs:for k in 0..n{
                let i=(k+round)%n;let j=(i+stride)%n;
                if !pairs.insert((i.min(j),i.max(j))){continue}
                let [li,hi]=bounds[i];let [lj,hj]=bounds[j];
                if li==hi||lj==hj{continue}
                for (di,dj) in [(-1.0,1.0),(1.0,-1.0),(-1.0,-1.0),(1.0,1.0)]{
                    let mut x=center.clone();
                    x[i]=(x[i]+di*step*(hi-li)).clamp(li,hi);
                    x[j]=(x[j]+dj*step*(hj-lj)).clamp(lj,hj);
                    if x[i]==center[i]||x[j]==center[j]{continue}
                    let count=search.evaluations.len();
                    match search.probe(&x)?{
                        Some(q)=>{if search.better(q,best){best=q};paired_new+=search.evaluations.len()-count;}
                        None=>{exhausted=true;break 'pairs}
                    }
                }
            }
        }
        incumbent=best;
        iterations.push(Iteration{round,step_fraction:step,incumbent_before:before,incumbent_after:incumbent,
            coordinate_new_evaluations:coordinate_new,knot_new_evaluations:knot_new,paired_new_evaluations:paired_new});
        if exhausted||search.evaluations.len()>=p.max_combinations{termination="evaluation_budget";break}
        if before==incumbent{step*=0.5}
    }
    let evaluations=search.evaluations;
    let recommended=evaluations.iter().filter(|a|a.meets_sample_policy)
        .min_by(|a,b|order(a,b,p).then(a.index.cmp(&b.index))).map(|a|a.index);
    let pareto_indices=evaluations.iter().filter(|a|!evaluations.iter().any(|b|discrete::dominates(b,a))).map(|a|a.index).collect();
    let delta=recommended.map(|i|evaluations[i].total_cost_per_unit-evaluations[baseline].total_cost_per_unit);
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Local derivative-free rotating coordinate, adjacent cost-knot and paired-scale polling over reviewed continuous positive process-offset scales, piecewise-linear supplied cost curves, common joint records and fixed reviewed manufacturing domain. Unknown outcomes are not passes; no exhaustive or global optimum, no certified capability or production yield.",
        cost_unit:p.cost_unit.clone(),process:meta,nominal,nominal_within_all_limits:nominal_ok,evaluations,iterations,
        baseline_index:baseline,final_incumbent_index:incumbent,recommended_index:recommended,
        cost_change_from_baseline:delta,pareto_indices,termination})
}
