//! Allocate symmetric SDT tolerances against all explicit functional outputs.
use crate::spatial::{self,Scenario};
use serde::Serialize;
use tolerance_core::{multi_allocation,sdt};
use tolerance_drafton_bridge::exchange::ValidatedScene;
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub discarded_previous_gaussian:bool,
    pub allocation:multi_allocation::Report,pub final_analysis:sdt::Report,
}
pub fn optimize(scene:&ValidatedScene,mut scenario:Scenario,policy:&multi_allocation::Policy)->Result<Report,String>{
    if scenario.model.variables.len()!=policy.variables.len(){return Err("policy variable count mismatch".into())}
    for (v,p) in scenario.model.variables.iter_mut().zip(&policy.variables){
        if v.id!=p.id||v.unit!=p.unit{return Err("policy variable ID/unit/order mismatch".into())}
        if !p.max_half_width.is_finite()||p.max_half_width<=0.{return Err("invalid maximum width".into())}
        v.lower=-p.max_half_width;v.upper=p.max_half_width;
    }
    // Check the complete optimization box against the small-angle model.
    let discarded_previous_gaussian=scenario.model.gaussian.take().is_some();
    let baseline=spatial::evaluate(scene,&scenario)?;
    let budgets:Vec<f64>=baseline.outputs.iter().zip(&scenario.model.measurements).map(|(o,m)|{
        let l=m.limits_mm.ok_or("all optimization targets need explicit limits")?;
        let b=(o.nominal_mm-l[0]).min(l[1]-o.nominal_mm);
        // Numerical margin for summing intervals around nonzero nominal values.
        let safe=b-64.*f64::EPSILON*o.nominal_mm.abs().max(b).max(1.);
        if safe<=0.||!safe.is_finite(){return Err("nominal outside target or no symmetric budget")}
        Ok(safe)
    }).collect::<Result<_,_>>()?;
    let allocation=multi_allocation::allocate(&baseline.jacobian_mm_per_unit,&budgets,policy)?;
    for (v,a) in scenario.model.variables.iter_mut().zip(&allocation.allocations){
        v.lower=-a.half_width;v.upper=a.half_width;v.source=a.source.clone();
    }
    let final_analysis=spatial::evaluate(scene,&scenario)?;
    if final_analysis.outputs.iter().any(|o|o.worst_case_pass!=Some(true)){
        return Err("independent final SDT verification failed".into())
    }
    Ok(Report{document_key:scenario.document_key,reviewer:scenario.reviewer,discarded_previous_gaussian,allocation,final_analysis})
}
