//! Finite catalog allocation of manufacturing-process scales.
//! Same joint realization is reused across all alternatives. Only observed
//! local measurements classify a record; unknowns never count as passes.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::process_records::Metadata;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_propagation::{Scenario as Propagation,Model,CaseReport},
    parametric_quality::ProcessInput,parametric_pose};
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Level{
    pub id:String,
    /// Scale the entire signed process offset about nominal zero, including
    /// any bias. This is not a sigma-only change or a GD&T zone conversion.
    pub offset_scale:f64,
    pub cost_per_unit:f64,pub engineering_evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Catalog{pub variable_id:String,pub levels:Vec<Level>}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Target{
    pub measurement_id:String,pub minimum_pass_fraction:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub cost_unit:String,pub minimum_joint_pass_fraction:f64,
    pub max_unknown_fraction:f64,pub targets:Vec<Target>,
    pub max_combinations:usize,pub max_records:usize,
    pub nominal_warm_start:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Propagation,pub process:ProcessInput,
    /// Exactly one costed catalog for each reviewed variable, in model order.
    pub catalogs:Vec<Catalog>,pub policy:Policy,
}
#[derive(Debug,Serialize)]
pub struct Choice{
    pub variable_id:String,pub level:Level,
    pub reviewed_domain:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct TargetResult{
    pub measurement_id:String,pub required_pass_fraction:f64,
    pub resolved_pass:usize,pub resolved_fail:usize,pub pass_fraction_bounds:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct Alternative{
    pub index:usize,pub choices:Vec<Choice>,pub total_cost_per_unit:f64,
    pub joint_pass:usize,pub joint_fail:usize,pub outside_domain:usize,pub unresolved:usize,
    pub cold_retries:usize,pub joint_pass_fraction_bounds:[f64;2],
    pub unknown_fraction:f64,pub targets:Vec<TargetResult>,pub meets_sample_policy:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub cost_unit:String,pub process:Metadata,
    pub nominal:CaseReport,pub nominal_within_all_limits:bool,
    pub alternatives:Vec<Alternative>,pub baseline_index:usize,
    pub recommended_index:Option<usize>,pub cost_change_from_baseline:Option<f64>,
    pub pareto_indices:Vec<usize>,pub status:&'static str,
}
fn fraction(v:f64)->bool{v.is_finite()&&(0.0..=1.0).contains(&v)}
pub(crate) fn dominates(a:&Alternative,b:&Alternative)->bool{
    let no_worse=a.total_cost_per_unit<=b.total_cost_per_unit&&a.joint_pass>=b.joint_pass&&
        a.unknown_fraction<=b.unknown_fraction&&a.targets.iter().zip(&b.targets).all(|(x,y)|x.resolved_pass>=y.resolved_pass);
    let strict=a.total_cost_per_unit<b.total_cost_per_unit||a.joint_pass>b.joint_pass||
        a.unknown_fraction<b.unknown_fraction||a.targets.iter().zip(&b.targets).any(|(x,y)|x.resolved_pass>y.resolved_pass);
    no_worse&&strict
}
/// Validate one ordered process catalog without enumerating its Cartesian product.
pub(crate) fn validate_catalog(c:&Catalog,variable_id:&str)->Result<(),String>{
        if c.variable_id!=variable_id||c.levels.is_empty()||c.levels.len()>32{return Err("allocation catalog order or size mismatch".into())}
        let mut ids=BTreeSet::new();let mut baseline=0;
        for l in &c.levels{
            if l.id.trim().is_empty()||!ids.insert(&l.id)||l.engineering_evidence.trim().is_empty()||
                !l.offset_scale.is_finite()||l.offset_scale<=0.0||l.offset_scale>100.0||
                !l.cost_per_unit.is_finite()||l.cost_per_unit<0.0||l.cost_per_unit>1e12{
                return Err("invalid allocation level or missing cost/process evidence".into())
            }
            baseline+=(l.offset_scale==1.0) as usize;
        }
        if baseline!=1{return Err("each variable requires exactly one baseline scale=1 level".into())}
    Ok(())
}
/// Same signed offset scaling used in allocation and observation planning.
pub(crate) fn scaled_values(raw:&[f64],choices:&[Choice])->Vec<f64>{
    raw.iter().zip(choices).map(|(x,c)|x*c.level.offset_scale).collect()
}
pub fn optimize(exchange:&Exchange,r:&Request)->Result<Report,String>{
    optimize_parts(exchange,&r.model,&r.process,&r.catalogs,&r.policy)
}
/// Shared kernel for route-specific process catalogs over the same reviewed B-Rep model.
pub(crate) fn optimize_parts(exchange:&Exchange,s:&Propagation,process:&ProcessInput,catalogs:&[Catalog],p:&Policy)->Result<Report,String>{
    let n=s.variables.len();let m=s.measurements.len();
    if n==0||n>48||m==0||m>32||catalogs.len()!=n||p.targets.len()!=m||p.cost_unit.trim().is_empty()||
        !fraction(p.minimum_joint_pass_fraction)||!fraction(p.max_unknown_fraction)||
        !(1..=256).contains(&p.max_combinations)||!(1..=4096).contains(&p.max_records)||!s.cases.is_empty(){
        return Err("invalid allocation policy; scenario cases must be empty".into())
    }
    let mut count=1usize;
    for (c,v) in catalogs.iter().zip(&s.variables){
        validate_catalog(c,&v.id)?;
        count=count.checked_mul(c.levels.len()).ok_or("allocation combination overflow")?;
        if count>p.max_combinations{return Err("complete catalog product exceeds allocation budget".into())}
    }
    for (t,q) in p.targets.iter().zip(&s.measurements){
        if t.measurement_id!=q.id||!fraction(t.minimum_pass_fraction){return Err("target order or policy mismatch".into())}
    }
    let metadata=process.metadata()?;
    if metadata.records==0||metadata.records>p.max_records||
        count.saturating_mul(metadata.records).saturating_mul(n.max(m))>10_000_000{
        return Err("allocation joint sample work budget exceeded".into())
    }
    let planned=1usize.saturating_add(count.saturating_mul(metadata.records).saturating_mul(if p.nominal_warm_start{2}else{1}));
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let model=Model::new(exchange,s,planned)?;
    let ids:Vec<_>=s.variables.iter().map(|v|v.id.clone()).collect();
    let mut records=Vec::new();
    let meta=process.visit(&ids,p.max_records,|x|{
        if x.len()!=n||x.iter().any(|v|!v.is_finite()){return Err("invalid base allocation sample".into())}
        records.push(x.to_vec());Ok(())
    })?;
    if records.len()!=metadata.records||records.len()!=meta.records{return Err("allocation sample accounting mismatch".into())}
    let nominal=model.solve("nominal".into(),vec![0.0;n],None,None)?;
    let nominal_ok=nominal.measurements.as_ref().is_some_and(|v|v.len()==m&&v.iter().all(|q|q.within_limits));
    let base=nominal.measurements.as_ref().map(|v|v.iter().map(|q|q.value_mm).collect::<Vec<_>>());
    let warm=if p.nominal_warm_start{nominal.solution.as_ref().filter(|r|r.locally_satisfied).map(|r|r.solver.parameters.as_slice())}else{None};
    let mut alternatives=Vec::new();let mut baseline_index=None;
    for index in 0..count{
        let mut cursor=index;let mut choices=Vec::new();
        for (c,v) in catalogs.iter().zip(&s.variables){
            let l=c.levels[cursor%c.levels.len()].clone();cursor/=c.levels.len();
            choices.push(Choice{variable_id:c.variable_id.clone(),level:l,reviewed_domain:[v.lower,v.upper]});
        }
        if choices.iter().all(|c|c.level.offset_scale==1.0){baseline_index=Some(index)}
        alternatives.push(evaluate_choices(&model,s,p,&records,warm,base.as_deref(),nominal_ok,index,choices)?);
    }
    let baseline=baseline_index.ok_or("missing allocation baseline")?;
    let recommended=alternatives.iter().filter(|a|a.meets_sample_policy).min_by(|a,b|
        a.total_cost_per_unit.total_cmp(&b.total_cost_per_unit).then(b.joint_pass.cmp(&a.joint_pass))
            .then(a.unknown_fraction.total_cmp(&b.unknown_fraction)).then(a.index.cmp(&b.index))).map(|a|a.index);
    let pareto=alternatives.iter().filter(|a|!alternatives.iter().any(|b|dominates(b,a))).map(|a|a.index).collect();
    let delta=recommended.map(|i|alternatives[i].total_cost_per_unit-alternatives[baseline].total_cost_per_unit);
    Ok(Report{document_key:exchange.document_key.clone(),
        basis:"Complete bounded discrete process-level catalog search; common joint records scaled about nominal zero; fixed reviewed domain, shared nonlinear solve; finite-record joint and marginal pass bounds treat unknowns conservatively; additive reviewed level costs; not continuous global optimization, physical yield or GD&T certification",
        cost_unit:p.cost_unit.clone(),process:meta,nominal,nominal_within_all_limits:nominal_ok,alternatives,
        baseline_index:baseline,recommended_index:recommended,cost_change_from_baseline:delta,pareto_indices:pareto,
        status:if recommended.is_some(){"sample_policy_allocation_candidate"}else{"no_catalog_combination_met_sample_policy"}})
}

/// Evaluate one explicit process configuration using the common nonlinear kernel.
pub(crate) fn evaluate_choices(model:&Model<'_>,s:&Propagation,p:&Policy,records:&[Vec<f64>],
    warm:Option<&[f64]>,base:Option<&[f64]>,nominal_ok:bool,index:usize,choices:Vec<Choice>)->Result<Alternative,String>{
    let m=s.measurements.len();let len=records.len();let denom=len as f64;
    if len==0||choices.len()!=s.variables.len()||p.targets.len()!=m||records.iter().any(|x|x.len()!=choices.len()){
        return Err("invalid shared allocation evaluation dimensions".into())
    }
        let cost: f64=choices.iter().map(|c|c.level.cost_per_unit).sum();
        if !cost.is_finite(){return Err("allocation cost overflow".into())}
        let mut joint_pass=0usize;let mut joint_fail=0usize;let mut outside=0usize;let mut unresolved=0usize;let mut retries=0usize;
        let mut passes=vec![0usize;m];
        for (record_index,raw) in records.iter().enumerate(){
            let x=scaled_values(raw,&choices);
            if x.iter().zip(&s.variables).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){outside+=1;continue}
            let q=model.solve(format!("allocation/{index}/{record_index}"),x,warm,base)?;
            if q.cold_retried{retries+=1}
            let Some(values)=q.measurements else{unresolved+=1;continue};
            if values.len()!=m||values.iter().zip(&s.measurements).any(|(x,y)|x.id!=y.id){return Err("allocation measurement identity mismatch".into())}
            for (i,v) in values.iter().enumerate(){if v.within_limits{passes[i]+=1}}
            if values.iter().all(|v|v.within_limits){joint_pass+=1}else{joint_fail+=1}
        }
        let unknown=outside+unresolved;let resolved=joint_pass+joint_fail;
        if resolved+unknown!=len{return Err("allocation classification count mismatch".into())}
        let bounds=|k:usize|[k as f64/denom,(k+unknown) as f64/denom];
        let targets:Vec<_>=p.targets.iter().enumerate().map(|(i,t)|TargetResult{measurement_id:t.measurement_id.clone(),
            required_pass_fraction:t.minimum_pass_fraction,resolved_pass:passes[i],resolved_fail:resolved-passes[i],
            pass_fraction_bounds:bounds(passes[i])}).collect();
        let joint_bounds=bounds(joint_pass);let unknown_fraction=unknown as f64/denom;
        let meets=nominal_ok&&joint_bounds[0]>=p.minimum_joint_pass_fraction&&unknown_fraction<=p.max_unknown_fraction&&
            targets.iter().all(|q|q.pass_fraction_bounds[0]>=q.required_pass_fraction);
        Ok(Alternative{index,choices,total_cost_per_unit:cost,joint_pass,joint_fail,
            outside_domain:outside,unresolved,cold_retries:retries,joint_pass_fraction_bounds:joint_bounds,
            unknown_fraction,targets,meets_sample_policy:meets})
}
