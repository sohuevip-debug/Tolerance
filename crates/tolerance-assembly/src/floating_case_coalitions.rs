//! Exhaustive finite coalition challenge for at most five explicitly reviewed
//! signed manufacturing perturbations. Each state receives its own common
//! adjustable configuration search; no interpolation between states.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_case_qualification as qual,floating_case_interactions as pair,contact::TrimInput,fit::CylinderTrimInput};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qual::CaseSet,
    pub steps:Vec<pair::Step>,pub reviewer:String,pub source:String,
}
#[derive(Debug,Serialize)]
pub struct State{
    pub mask:usize,pub case_id:String,pub active_variable_ids:Vec<String>,pub status:&'static str,
    pub minimal_infeasible_on_reviewed_subset_lattice:bool,pub minimal_recovery_on_reviewed_subset_lattice:bool,
    pub unresolved_proper_subsets:usize,pub outside_proper_subsets:usize,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub basis:&'static str,
    pub steps:Vec<pair::AppliedStep>,pub anchor_case_id:String,pub anchor_status:&'static str,
    pub states:Vec<State>,pub full_mask:usize,pub full_status:&'static str,
    pub full_mixed_existence_contrast_bounds:Option<[i32;2]>,
    pub minimal_infeasible_masks:Vec<usize>,pub minimal_recovery_masks:Vec<usize>,
    pub analysis:floating::Report<'a>,pub requires_engineering_confirmation:bool,
}
const GOOD:&str="common_configuration_witness_in_linear_model";
const BAD:&str="no_common_configuration_in_linear_model";
const UNKNOWN:&str="common_configuration_unresolved";
const OUT:&str="outside_reviewed_model_domain";
fn indicator(s:&str)->Option<[i32;2]>{match s{GOOD=>Some([1,1]),BAD=>Some([0,0]),UNKNOWN=>Some([0,1]),_=>None}}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||r.qualification.cases.len()!=1||!(2..=5).contains(&r.steps.len()){
        return Err("coalition requires one reviewed anchor and 2..5 signed steps".into())
    }
    let anchor=&r.qualification.cases[0];let vars=&r.scenario.variables;
    if anchor.id.trim().is_empty()||anchor.values.len()!=vars.len()||anchor.values.iter().zip(vars).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){
        return Err("coalition anchor must lie in reviewed manufacturing domain".into())
    }
    let index:BTreeMap<_,_>=vars.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    let mut seen=BTreeSet::new();let mut steps=Vec::new();let mut columns=Vec::new();
    for s in &r.steps{
        let i=*index.get(s.variable_id.as_str()).ok_or("unknown coalition variable")?;
        if !seen.insert(i){return Err("coalition steps must address distinct variables".into())}
        columns.push(i);steps.push(pair::applied(s,&r.scenario,i,anchor)?);
    }
    let count=1usize<<steps.len();let full=count-1;
    let mut cases=Vec::with_capacity(count);let mut states=Vec::with_capacity(count);
    for mask in 0..count{
        let id=if mask==0{anchor.id.clone()}else{format!("coalition/{mask}")};
        if mask!=0&&id==anchor.id{return Err("anchor collides with reserved coalition IDs".into())}
        let mut values=anchor.values.clone();let mut active=Vec::new();
        for (i,s) in steps.iter().enumerate(){if mask&(1<<i)!=0{values[columns[i]]=s.challenge_value;active.push(s.variable_id.clone());}}
        cases.push(qual::Case{id:id.clone(),values});
        states.push(State{mask,case_id:id,active_variable_ids:active,status:"not_evaluated",minimal_infeasible_on_reviewed_subset_lattice:false,
            minimal_recovery_on_reviewed_subset_lattice:false,unresolved_proper_subsets:0,outside_proper_subsets:0});
    }
    let request=qual::CaseSet{reviewer:r.qualification.reviewer.clone(),source:r.qualification.source.clone(),variable_order:r.qualification.variable_order.clone(),
        cases,targets:r.qualification.targets.clone(),diagnose_unqualified_cases:r.qualification.diagnose_unqualified_cases,policy:r.qualification.policy};
    let analysis=floating::evaluate_with_cases(scene,planes,cylinders,&r.scenario,Some(&request))?;
    let q=analysis.case_qualification.as_ref().ok_or("missing coalition qualification")?;
    let by_id:BTreeMap<_,_>=q.cases.iter().map(|c|(c.id.as_str(),c.status)).collect();
    for s in &mut states{s.status=*by_id.get(s.case_id.as_str()).ok_or("missing coalition state")?;}
    let statuses:Vec<_>=states.iter().map(|s|s.status).collect();
    let mut losses=Vec::new();let mut recoveries=Vec::new();
    for mask in 1..count{
        let proper:Vec<_>=(0..mask).filter(|p|(*p&mask)==*p).map(|p|statuses[p]).collect();
        states[mask].unresolved_proper_subsets=proper.iter().filter(|p|**p==UNKNOWN).count();
        states[mask].outside_proper_subsets=proper.iter().filter(|p|**p==OUT).count();
        // All proper subsets, not merely leave-one-out states: no monotonicity
        // of feasibility as perturbation variables are activated is assumed.
        if statuses[mask]==BAD&&proper.iter().all(|p|*p==GOOD){
            states[mask].minimal_infeasible_on_reviewed_subset_lattice=true;losses.push(mask);
        }
        if statuses[mask]==GOOD&&proper.iter().all(|p|*p==BAD){
            states[mask].minimal_recovery_on_reviewed_subset_lattice=true;recoveries.push(mask);
        }
    }
    let mut contrast=Some([0i32,0i32]);
    for (mask,&status) in statuses.iter().enumerate(){
        contrast=match (contrast,indicator(status)){
            (Some([lo,hi]),Some([a,b]))=>if (steps.len() as u32-mask.count_ones())%2==0{Some([lo+a,hi+b])}else{Some([lo-b,hi-a])},
            _=>None,
        };
    }
    Ok(Report{document_key:scene.document_key.clone(),reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"All subsets of 2..5 explicit, signed manufacturing perturbations around one reviewed anchor. Minimal loss/recovery requires every proper subset to have the opposite proven status; unresolved or outside states cannot establish minimality. The alternating full-subset contrast encloses binary existence indicators, not a derivative, probability, causal interaction, physical pose or unlisted manufacturing state.",
        steps,anchor_case_id:anchor.id.clone(),anchor_status:statuses[0],states,full_mask:full,full_status:statuses[full],
        full_mixed_existence_contrast_bounds:contrast,minimal_infeasible_masks:losses,minimal_recovery_masks:recoveries,analysis,requires_engineering_confirmation:true})
}
