//! Nonlinear joint-process prediction through the existing reviewed parametric
//! assembly model. Local solve failures and outside-domain samples are unknown,
//! not manufacturing defects. Every record uses the same nominal start policy.
use serde::{Deserialize,Serialize};
use tolerance_core::{mixed::Process,copula_records,process_records::{self,Moments,Association,Covariance}};
use tolerance_drafton_bridge::exchange::Exchange;
use crate::parametric_propagation::{self as propagation,Model,CaseReport};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub model:propagation::Scenario,
    pub process:ProcessInput,
    /// Optional same nominal continuation seed for every record; retry cold
    /// when local solve is unresolved. Never seed from the previous record.
    pub nominal_warm_start:bool,
    /// Store first N nonpassing/unresolved/outside examples for diagnosis.
    pub max_trace_records:usize,
}
#[derive(Debug,Deserialize)]
#[serde(untagged)]
pub enum ProcessInput{Existing(Process),Copula(CopulaInput)}
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum CopulaInput{GaussianCopula{model:copula_records::Model}}
impl ProcessInput{
    pub(crate) fn metadata(&self)->Result<process_records::Metadata,String>{
        match self{Self::Existing(p)=>process_records::metadata(p),Self::Copula(CopulaInput::GaussianCopula{model})=>copula_records::metadata(model)}
    }
    pub(crate) fn visit(&self,ids:&[String],max_records:usize,consume:impl FnMut(&[f64])->Result<(),String>)->Result<process_records::Metadata,String>{
        match self{
            Self::Existing(p)=>process_records::visit(p,ids.len(),max_records,consume),
            Self::Copula(CopulaInput::GaussianCopula{model})=>copula_records::visit(model,ids,max_records,consume),
        }
    }
}
#[derive(Debug,Serialize)]
pub struct ProcessTrace{
    pub record_index:usize,pub values:Vec<f64>,pub classification:&'static str,
    pub failed_measurements:Vec<String>,pub diagnostic:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct MeasurementQuality{
    pub id:String,pub limits_mm:[f64;2],
    pub locally_resolved_records:usize,pub observed_out_of_limits:usize,
    pub observed_below_limit:usize,pub observed_above_limit:usize,pub exclusive_failure_records:usize,
    pub conditional_pass_fraction:Option<f64>,
    pub observed_mean_mm:Option<f64>,pub observed_sample_sigma_mm:Option<f64>,
    pub observed_range_mm:Option<[f64;2]>,pub observed_p05_p50_p95_mm:Option<[f64;3]>,
    pub pearson_by_variable:Vec<Option<f64>>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub process:process_records::Metadata,
    pub variable_order:Vec<String>,pub measurement_order:Vec<String>,pub nominal:CaseReport,
    pub in_box:usize,pub out_of_box:usize,pub locally_resolved:usize,pub unresolved_in_box:usize,
    pub accepted:usize,pub rejected:usize,pub cold_retries:usize,
    pub resolved_only_pass_fraction:Option<f64>,
    /// Unknown samples may pass or fail; these are bounds on this finite
    /// record set, not confidence bounds on physical production yield.
    pub all_records_pass_fraction_bounds:[f64;2],
    pub gaussian_model_wilson_95:Option<[f64;2]>,
    pub simulated_model_wilson_95:Option<[f64;2]>,
    pub measurements:Vec<MeasurementQuality>,
    /// Diagonal = failures of this measurement; off-diagonal = co-failures.
    pub resolved_failure_cooccurrence:Vec<Vec<usize>>,
    /// Index k counts resolved records failing exactly k measurements.
    pub resolved_failure_count_histogram:Vec<usize>,
    pub resolved_input_covariance:Option<Vec<Vec<f64>>>,
    pub resolved_measurement_covariance_mm2:Option<Vec<Vec<f64>>>,
    pub traces:Vec<ProcessTrace>,pub omitted_trace_records:usize,
}
fn quantiles(v:&mut [f64])->Option<[f64;3]>{
    if v.is_empty(){return None}
    v.sort_by(f64::total_cmp);
    Some([0.05_f64,0.5,0.95].map(|p|v[((p*v.len() as f64).ceil() as usize).saturating_sub(1).min(v.len()-1)]))
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    evaluate_parts(exchange,&s.model,&s.process,s.nominal_warm_start,s.max_trace_records)
}
/// Shared quality engine for explicitly separate process-model scenarios.
pub(crate) fn evaluate_parts(exchange:&Exchange,scenario:&propagation::Scenario,process:&ProcessInput,nominal_warm_start:bool,max_trace_records:usize)->Result<Report,String>{
    let meta=process.metadata()?;
    let ids:Vec<_>=scenario.variables.iter().map(|v|v.id.clone()).collect();
    let n=scenario.variables.len();let m=scenario.measurements.len();
    if meta.records==0||meta.records>4096||max_trace_records>256||meta.records.saturating_mul(n.max(1)).saturating_mul(m.max(1))>10_000_000{
        return Err("nonlinear process record or attribution budget exceeded".into())
    }
    let planned=1usize.saturating_add(meta.records.saturating_mul(if nominal_warm_start{2}else{1}));
    let model=Model::new(exchange,scenario,planned)?;
    let nominal=model.solve("nominal".into(),vec![0.0;n],None,None)?;
    let base=nominal.measurements.as_ref().map(|v|v.iter().map(|v|v.value_mm).collect::<Vec<_>>());
    let warm=if nominal_warm_start{nominal.solution.as_ref().filter(|r|r.locally_satisfied).map(|r|r.solver.parameters.as_slice())}else{None};
    let mut moments:Vec<Moments>=(0..m).map(|_|Moments::default()).collect();
    let mut associations:Vec<Vec<Association>>=(0..m).map(|_|(0..n).map(|_|Association::default()).collect()).collect();
    let mut outputs=vec![Vec::<f64>::new();m];let mut per_fail=vec![0usize;m];
    let mut below=vec![0usize;m];let mut above=vec![0usize;m];let mut exclusive=vec![0usize;m];
    let mut cofailure=vec![vec![0usize;m];m];let mut failure_histogram=vec![0usize;m+1];
    let mut cv_in=Covariance::new(n)?;let mut cv_out=Covariance::new(m)?;
    let mut outside=0usize;let mut unresolved=0usize;let mut pass=0usize;let mut fail=0usize;
    let mut cold_retries=0usize;let mut index=0usize;let mut traces=Vec::new();let mut omitted=0usize;
    let mut trace=|t:ProcessTrace|{if traces.len()<max_trace_records{traces.push(t)}else{omitted+=1}};
    process.visit(&ids,4096,|x|{
        let i=index;index+=1;
        if x.iter().zip(&scenario.variables).any(|(x,v)|*x<v.lower||*x>v.upper){
            outside+=1;trace(ProcessTrace{record_index:i,values:x.to_vec(),classification:"outside_reviewed_manufacturing_domain",
                failed_measurements:vec![],diagnostic:None});return Ok(())
        }
        let r=model.solve(format!("process/{i}"),x.to_vec(),warm,base.as_deref())?;
        if r.cold_retried{cold_retries+=1}
        let Some(v)=r.measurements.as_ref() else{
            unresolved+=1;trace(ProcessTrace{record_index:i,values:x.to_vec(),classification:"unresolved_local_model",
                failed_measurements:vec![],diagnostic:r.diagnostic.clone().or_else(||Some(r.status.into()))});return Ok(())
        };
        if v.len()!=m||v.iter().zip(&scenario.measurements).any(|(x,y)|x.id!=y.id){return Err("unexpected process measurement identity".into())}
        let y:Vec<_>=v.iter().map(|v|v.value_mm).collect();
        cv_in.add(x)?;cv_out.add(&y)?;
        let mut failed=Vec::new();let mut failed_indices=Vec::new();
        for (j,v) in v.iter().enumerate(){
            moments[j].add(v.value_mm)?;outputs[j].push(v.value_mm);
            for (k,val) in x.iter().enumerate(){associations[j][k].add(*val,v.value_mm)?}
            if !v.within_limits{
                per_fail[j]+=1;failed.push(v.id.clone());failed_indices.push(j);
                if v.value_mm<scenario.measurements[j].limits_mm[0]{below[j]+=1;}
                else if v.value_mm>scenario.measurements[j].limits_mm[1]{above[j]+=1;}
                else{return Err("inconsistent measurement limit classification".into())}
            }
        }
        failure_histogram[failed_indices.len()]+=1;
        if failed_indices.len()==1{exclusive[failed_indices[0]]+=1;}
        for &i in &failed_indices{for &j in &failed_indices{cofailure[i][j]+=1;}}
        if failed.is_empty(){pass+=1}else{
            fail+=1;trace(ProcessTrace{record_index:i,values:x.to_vec(),classification:"locally_resolved_measurement_out_of_limits",
                failed_measurements:failed,diagnostic:None});
        }
        Ok(())
    })?;
    let resolved=pass+fail;let unknown=outside+unresolved;
    if index!=meta.records||resolved+unknown!=index{return Err("process record accounting mismatch".into())}
    let measurements=scenario.measurements.iter().enumerate().map(|(i,q)|MeasurementQuality{
        id:q.id.clone(),limits_mm:q.limits_mm,locally_resolved_records:resolved,observed_out_of_limits:per_fail[i],observed_below_limit:below[i],
        observed_above_limit:above[i],exclusive_failure_records:exclusive[i],
        conditional_pass_fraction:(resolved>0).then(||(resolved-per_fail[i]) as f64/resolved as f64),
        observed_mean_mm:moments[i].mean(),observed_sample_sigma_mm:moments[i].sigma(),observed_range_mm:moments[i].range(),
        observed_p05_p50_p95_mm:quantiles(&mut outputs[i]),pearson_by_variable:associations[i].iter().map(|a|a.pearson()).collect(),
    }).collect();
    let simulated_model_wilson_95=if meta.seed.is_some()&&unknown==0{process_records::wilson_95(pass,index)}else{None};
    let gaussian_model_wilson_95=if meta.method=="joint_gaussian_scenario"{simulated_model_wilson_95}else{None};
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Joint Gaussian, explicit Gaussian-copula marginals or empirical records with shared variables; finite local pose/sliding solve for each in-box record; resolved-only moments and associations are conditional; unknown records retained in finite-sample pass bounds; no physical yield certification, independent-fit guarantee or full solid interference",
        process:meta,variable_order:scenario.variables.iter().map(|v|v.id.clone()).collect(),
        measurement_order:scenario.measurements.iter().map(|m|m.id.clone()).collect(),nominal,
        in_box:index-outside,out_of_box:outside,locally_resolved:resolved,unresolved_in_box:unresolved,
        accepted:pass,rejected:fail,cold_retries,resolved_only_pass_fraction:(resolved>0).then(||pass as f64/resolved as f64),
        all_records_pass_fraction_bounds:[pass as f64/index as f64,(pass+unknown) as f64/index as f64],
        gaussian_model_wilson_95,simulated_model_wilson_95,measurements,resolved_failure_cooccurrence:cofailure,resolved_failure_count_histogram:failure_histogram,resolved_input_covariance:cv_in.sample_matrix(),
        resolved_measurement_covariance_mm2:cv_out.sample_matrix(),traces,omitted_trace_records:omitted})
}
