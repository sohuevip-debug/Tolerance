//! Reviewed two-variable factorial challenge in the same fixed-state model.
//! Contrast of existence indicators, not a continuous mixed derivative.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_case_qualification as qual,contact::TrimInput,fit::CylinderTrimInput};

#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Step{pub variable_id:String,pub unit:String,pub signed_delta:f64,pub evidence:String}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pair{pub id:String,pub a:Step,pub b:Step,pub evidence:String}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub pairs:Vec<Pair>,pub reviewer:String,pub source:String,
}
#[derive(Debug,Serialize)]
pub struct AppliedStep{
    pub variable_id:String,pub unit:String,pub requested_delta:f64,pub actual_delta:f64,pub anchor_value:f64,pub challenge_value:f64,pub evidence:String,
}
#[derive(Debug,Serialize)]
pub struct PairResult{
    pub id:String,pub a:AppliedStep,pub b:AppliedStep,pub evidence:String,
    pub case_ids:[String;3],pub statuses:[&'static str;3],
    pub interaction_bounds:Option<[i8;2]>,pub interpretation:&'static str,
    pub shared_direct_selected_factors:Vec<usize>,pub shared_possible_selected_factors:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub basis:&'static str,
    pub anchor_case_id:String,pub anchor_status:&'static str,pub anchor_values:Vec<f64>,
    pub pairs:Vec<PairResult>,pub analysis:floating::Report<'a>,pub requires_engineering_confirmation:bool,
}
fn existence(s:&str)->Option<[i8;2]>{match s{
    "common_configuration_witness_in_linear_model"=>Some([1,1]),
    "no_common_configuration_in_linear_model"=>Some([0,0]),
    "common_configuration_unresolved"=>Some([0,1]),
    _=>None,
}}
fn classify(anchor:&str,states:[&str;3])->(&'static str,Option<[i8;2]>){
    let (Some(o),Some(a),Some(b),Some(ab))=(existence(anchor),existence(states[0]),existence(states[1]),existence(states[2]))else{return("outside_or_unavailable",None)};
    let bounds=[ab[0]-a[1]-b[1]+o[0],ab[1]-a[0]-b[0]+o[1]];
    let kind=match(o,a,b,ab){
        ([1,1],[1,1],[1,1],[0,0])=>"joint_loss_with_both_single_witnesses",
        ([0,0],[0,0],[0,0],[1,1])=>"joint_recovery_with_both_singles_infeasible",
        _ if bounds[0]>0=>"positive_existence_contrast",
        _ if bounds[1]<0=>"negative_existence_contrast",
        _ if bounds==[0,0]=>"zero_existence_contrast",
        _=>"contrast_unresolved",
    };
    (kind,Some(bounds))
}
pub(crate) fn applied(s:&Step,v:&floating::Scenario,i:usize,anchor:&qual::Case)->Result<AppliedStep,String>{
    if s.unit!=v.variables[i].unit||s.evidence.trim().is_empty()||!s.signed_delta.is_finite()||s.signed_delta==0.0||s.signed_delta.abs()>1e12{
        return Err("invalid or undocumented signed pair perturbation".into())
    }
    let x=anchor.values[i];let y=x+s.signed_delta;let actual=y-x;
    if !y.is_finite()||y.abs()>1e12||actual==0.0||!actual.is_finite(){return Err("pair perturbation outside numeric representation or rounded to zero".into())}
    Ok(AppliedStep{variable_id:s.variable_id.clone(),unit:s.unit.clone(),requested_delta:s.signed_delta,actual_delta:actual,anchor_value:x,challenge_value:y,evidence:s.evidence.clone()})
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||r.qualification.cases.len()!=1||!(1..=10).contains(&r.pairs.len()){
        return Err("pair interaction requires one reviewed anchor and 1..10 explicit pairs".into())
    }
    let anchor=&r.qualification.cases[0];let v=&r.scenario.variables;
    if anchor.id.trim().is_empty()||anchor.values.len()!=v.len()||anchor.values.iter().zip(v).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){
        return Err("pair anchor must lie in reviewed manufacturing domain".into())
    }
    let index:BTreeMap<_,_>=v.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    let mut seen_ids=BTreeSet::new();let mut seen_steps=BTreeSet::new();let mut cases=vec![anchor.clone()];let mut pairs=Vec::new();
    for (k,p) in r.pairs.iter().enumerate(){
        let i=*index.get(p.a.variable_id.as_str()).ok_or("unknown first pair variable")?;
        let j=*index.get(p.b.variable_id.as_str()).ok_or("unknown second pair variable")?;
        if i==j||p.id.trim().is_empty()||p.evidence.trim().is_empty()||!seen_ids.insert(p.id.as_str()){
            return Err("pair requires distinct variables and unique documented ID".into())
        }
        let a=applied(&p.a,&r.scenario,i,anchor)?;let b=applied(&p.b,&r.scenario,j,anchor)?;
        let key=if i<j{(i,j,a.challenge_value.to_bits(),b.challenge_value.to_bits())}else{(j,i,b.challenge_value.to_bits(),a.challenge_value.to_bits())};
        if !seen_steps.insert(key){return Err("duplicate realized pair perturbation".into())}
        let ids=[format!("interaction/{k}/a"),format!("interaction/{k}/b"),format!("interaction/{k}/ab")];
        for (case_id,flip_a,flip_b) in [(&ids[0],true,false),(&ids[1],false,true),(&ids[2],true,true)]{
            if case_id==&anchor.id{return Err("anchor collides with reserved interaction ID".into())}
            let mut values=anchor.values.clone();if flip_a{values[i]=a.challenge_value}if flip_b{values[j]=b.challenge_value}
            cases.push(qual::Case{id:case_id.clone(),values});
        }
        pairs.push(PairResult{id:p.id.clone(),a,b,evidence:p.evidence.clone(),case_ids:ids,statuses:["not_evaluated";3],
            interaction_bounds:None,interpretation:"not_evaluated",shared_direct_selected_factors:Vec::new(),shared_possible_selected_factors:Vec::new()});
    }
    let request=qual::CaseSet{reviewer:r.qualification.reviewer.clone(),source:r.qualification.source.clone(),variable_order:r.qualification.variable_order.clone(),
        cases,targets:r.qualification.targets.clone(),diagnose_unqualified_cases:r.qualification.diagnose_unqualified_cases,policy:r.qualification.policy};
    let analysis=floating::evaluate_with_cases(scene,planes,cylinders,&r.scenario,Some(&request))?;
    let q=analysis.case_qualification.as_ref().ok_or("missing pair qualification results")?;
    let by_id:BTreeMap<_,_>=q.cases.iter().map(|c|(c.id.as_str(),c)).collect();
    let anchor_status=by_id.get(anchor.id.as_str()).ok_or("missing pair anchor result")?.status;
    for p in &mut pairs{
        for (k,id) in p.case_ids.iter().enumerate(){p.statuses[k]=by_id.get(id.as_str()).ok_or("missing interaction result")?.status;}
        let (label,bounds)=classify(anchor_status,p.statuses);p.interpretation=label;p.interaction_bounds=bounds;
        let a=q.influence.variables.iter().find(|v|v.variable_id==p.a.variable_id).ok_or("missing first influence record")?;
        let b=q.influence.variables.iter().find(|v|v.variable_id==p.b.variable_id).ok_or("missing second influence record")?;
        p.shared_direct_selected_factors=a.direct_selected_factors.iter().filter(|k|b.direct_selected_factors.contains(k)).copied().collect();
        let support_a:BTreeSet<_>=a.direct_selected_factors.iter().chain(&a.potential_indirect_selected_factors).copied().collect();
        let support_b:BTreeSet<_>=b.direct_selected_factors.iter().chain(&b.potential_indirect_selected_factors).copied().collect();
        p.shared_possible_selected_factors=support_a.intersection(&support_b).copied().collect();
    }
    Ok(Report{document_key:scene.document_key.clone(),reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Four fixed manufacturing states: anchor, A only, B only, A+B; each permits its own shared adjustable numerical witness under identical reviewed constraints. Contrast E_AB-E_A-E_B+E_anchor bounds binary model existence. Outside-domain cases are not clipped or counted as failures; unresolved existence spans zero to one. Not a mixed derivative, physical seating, covariance, probability, global interaction or yield estimate.",
        anchor_case_id:anchor.id.clone(),anchor_status,anchor_values:anchor.values.clone(),pairs,analysis,requires_engineering_confirmation:true})
}
