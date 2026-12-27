//! Explicit one-variable-at-a-time challenge cases under a shared adjustable
//! first-order assembly model. Classification transitions, not derivatives,
//! global robustness, probability or sensitivity of a unique physical pose.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_case_qualification as qual,contact::TrimInput,fit::CylinderTrimInput};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Step{
    pub variable_id:String,pub unit:String,
    /// Positive magnitudes in the reviewed variable unit; do not clip at
    /// a domain boundary. None means that direction was not requested.
    pub negative_step:Option<f64>,pub positive_step:Option<f64>,pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,
    /// Exactly one anchor case and the reviewed target scope/search policy.
    pub qualification:qual::CaseSet,
    pub steps:Vec<Step>,pub reviewer:String,pub source:String,
}
#[derive(Debug,Serialize)]
pub struct Challenge{
    pub case_id:String,pub variable_id:String,pub unit:String,pub direction:&'static str,
    pub requested_delta:f64,pub actual_delta:f64,pub anchor_value:f64,pub challenge_value:f64,pub evidence:String,
    pub status:&'static str,pub existence_change_bounds:Option<[i8;2]>,pub transition:&'static str,
}
#[derive(Debug,Serialize)]
pub struct VariableSummary{
    pub variable_id:String,pub unit:String,pub challenges:Vec<Challenge>,
    pub observed_loss_count:usize,pub observed_recovery_count:usize,pub unresolved_count:usize,pub outside_domain_count:usize,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub basis:&'static str,
    pub anchor_case_id:String,pub anchor_status:&'static str,pub anchor_values:Vec<f64>,
    pub variables:Vec<VariableSummary>,pub observed_loss_variable_ids:Vec<String>,
    pub analysis:floating::Report<'a>,pub requires_engineering_confirmation:bool,
}
fn good_step(x:Option<f64>)->bool{x.map_or(true,|v|v.is_finite()&&v>0.0&&v<=1e12)}
fn existence(s:&str)->Option<[i8;2]>{match s{
    "common_configuration_witness_in_linear_model"=>Some([1,1]),
    "no_common_configuration_in_linear_model"=>Some([0,0]),
    "common_configuration_unresolved"=>Some([0,1]),
    _=>None,
}}
fn transition(anchor:&str,other:&str)->(&'static str,Option<[i8;2]>){
    let Some(a)=existence(anchor)else{return ("anchor_outside_or_unavailable",None)};
    let Some(b)=existence(other)else{return ("challenge_outside_or_unavailable",None)};
    let delta=Some([b[0]-a[1],b[1]-a[0]]);
    let status=match(a,b){
        ([1,1],[0,0])=>"model_witness_to_proven_infeasible",
        ([0,0],[1,1])=>"model_infeasible_to_witness",
        ([1,1],[1,1])=>"both_witnessed",
        ([0,0],[0,0])=>"both_model_infeasible",
        _=>"one_or_both_unresolved",
    };
    (status,delta)
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||r.qualification.cases.len()!=1||!(1..=15).contains(&r.steps.len()){
        return Err("sensitivity requires one reviewed anchor and bounded explicit step inventory".into())
    }
    let anchor=&r.qualification.cases[0];let variables=&r.scenario.variables;
    if anchor.id.trim().is_empty()||anchor.values.len()!=variables.len()||anchor.values.iter().zip(variables).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){
        return Err("sensitivity anchor must lie in reviewed manufacturing domain".into())
    }
    let index:BTreeMap<_,_>=variables.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    let mut seen=BTreeSet::new();let mut cases=vec![anchor.clone()];let mut planned=Vec::new();
    for (k,s) in r.steps.iter().enumerate(){
        let i=*index.get(s.variable_id.as_str()).ok_or("unknown challenge variable")?;
        if !seen.insert(s.variable_id.as_str())||s.unit!=variables[i].unit||s.evidence.trim().is_empty()||
            !good_step(s.negative_step)||!good_step(s.positive_step)||(s.negative_step.is_none()&&s.positive_step.is_none()){
            return Err("duplicate or undocumented step, invalid variable unit or step".into())
        }
        let mut rows=Vec::new();
        for (direction,step) in [("negative",s.negative_step.map(|v|-v)),("positive",s.positive_step)]{
            let Some(delta)=step else{continue};
            let mut values=anchor.values.clone();values[i]+=delta;
            let actual=values[i]-anchor.values[i];
            if !values[i].is_finite()||values[i].abs()>1e12||actual==0.0||!actual.is_finite(){
                return Err("challenge offset outside numeric representation or rounded to zero".into())
            }
            let id=format!("challenge/{k}/{direction}");
            if id==anchor.id{return Err("anchor ID collides with reserved challenge ID".into())}
            rows.push(Challenge{case_id:id.clone(),variable_id:s.variable_id.clone(),unit:s.unit.clone(),direction,
                requested_delta:delta,actual_delta:actual,anchor_value:anchor.values[i],challenge_value:values[i],evidence:s.evidence.clone(),
                status:"not_evaluated",existence_change_bounds:None,transition:"not_evaluated"});
            cases.push(qual::Case{id,values});
        }
        planned.push(VariableSummary{variable_id:s.variable_id.clone(),unit:s.unit.clone(),challenges:rows,
            observed_loss_count:0,observed_recovery_count:0,unresolved_count:0,outside_domain_count:0});
    }
    let request=qual::CaseSet{reviewer:r.qualification.reviewer.clone(),source:r.qualification.source.clone(),variable_order:r.qualification.variable_order.clone(),
        cases,targets:r.qualification.targets.clone(),diagnose_unqualified_cases:r.qualification.diagnose_unqualified_cases,policy:r.qualification.policy};
    let analysis=floating::evaluate_with_cases(scene,planes,cylinders,&r.scenario,Some(&request))?;
    let q=analysis.case_qualification.as_ref().ok_or("missing fixed-case challenge results")?;
    let by_id:BTreeMap<_,_>=q.cases.iter().map(|c|(c.id.as_str(),c)).collect();
    let a=by_id.get(anchor.id.as_str()).ok_or("missing anchor result")?.status;
    for v in &mut planned{
        for p in &mut v.challenges{
            let c=by_id.get(p.case_id.as_str()).ok_or("missing challenge result")?;
            p.status=c.status;let (t,b)=transition(a,c.status);p.transition=t;p.existence_change_bounds=b;
            match t{
                "model_witness_to_proven_infeasible"=>v.observed_loss_count+=1,
                "model_infeasible_to_witness"=>v.observed_recovery_count+=1,
                "one_or_both_unresolved"=>v.unresolved_count+=1,
                "challenge_outside_or_unavailable"|"anchor_outside_or_unavailable"=>v.outside_domain_count+=1,
                _=>{},
            }
        }
    }
    let losses=planned.iter().filter(|v|v.observed_loss_count>0).map(|v|v.variable_id.clone()).collect();
    Ok(Report{document_key:scene.document_key.clone(),reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"One-at-a-time explicit signed perturbations about a reviewed fixed anchor; all other manufacturing values, selected limits and adjustable model remain unchanged. Outcomes compare existence of numerical common configurations, not derivatives, probabilities, unique pose sensitivity, global robustness or manufacturing yield. Outside-domain probes are not clipped or counted as failures.",
        anchor_case_id:anchor.id.clone(),anchor_status:a,anchor_values:anchor.values.clone(),variables:planned,observed_loss_variable_ids:losses,
        analysis,requires_engineering_confirmation:true})
}
