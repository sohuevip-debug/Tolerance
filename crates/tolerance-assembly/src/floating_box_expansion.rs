//! Bounded, conservative search for larger conditional tolerance boxes.
//! Starts from a reviewed seed and accepts only fresh full-box enclosure.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use crate::{floating_envelope as floating,floating_case_qualification as qual,floating_joint_projection as joint,floating_joint_allocation as allocation};
#[derive(Clone,Copy,Debug,Deserialize,Serialize,PartialEq,Eq,PartialOrd,Ord)]
#[serde(rename_all="snake_case")]
pub enum Side{Lower,Upper}
#[derive(Debug,Deserialize,Serialize,Clone)]
#[serde(deny_unknown_fields)]
pub struct Face{pub variable_id:String,pub side:Side}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub axes:Vec<allocation::Axis>,
    pub seed_id:String,pub seed_intervals:Vec<be::Interval>,pub seed_evidence:String,
    pub process_route_id:String,pub reviewed_process_envelope:Vec<be::Interval>,pub process_envelope_source:String,
    pub expansion_order:Vec<Face>,pub max_queries:usize,pub max_attempts_per_face:usize,pub minimum_relative_step:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub box_expansion:Policy}
#[derive(Debug,Serialize)]
pub struct Attempt{
    pub query_index:usize,pub face:Option<Face>,pub intervals:Vec<be::Interval>,pub accepted:bool,pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct FaceSummary{
    pub face:Face,pub attempts:usize,pub accepted_attempts:usize,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct CandidateDraft{
    pub seed_id:String,pub axes:Vec<allocation::Axis>,pub proposed_intervals:Vec<be::Interval>,
    pub process_route_id:String,pub reviewed_process_envelope:Vec<be::Interval>,pub process_envelope_source:String,
    pub supporting_query_index:usize,pub requires_new_cost_review:bool,pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub anchor_case_id:String,pub anchor_status:&'static str,
    pub axes:Vec<allocation::Axis>,pub seed_id:String,pub attempts:Vec<Attempt>,pub faces:Vec<FaceSummary>,
    pub candidate_draft:Option<CandidateDraft>,pub query_budget_exhausted:bool,pub status:&'static str,pub requires_engineering_confirmation:bool,
}
fn valid(b:be::Interval)->bool{b.0.is_finite()&&b.1.is_finite()&&b.0<=b.1&&b.0.abs().max(b.1.abs())<=1e12}
fn inside(b:be::Interval,outer:be::Interval)->bool{b.0>=outer.0&&b.1<=outer.1}
fn coordinate(b:be::Interval,side:Side)->f64{match side{Side::Lower=>b.0,Side::Upper=>b.1}}
fn set(b:&mut be::Interval,side:Side,x:f64){match side{Side::Lower=>b.0=x,Side::Upper=>b.1=x}}
fn query(c:&qual::Context<'_>,q:&qual::CaseSet,columns:&[usize],bounds:&[be::Interval],i:usize,face:Option<Face>)->Result<Attempt,String>{
    let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
        cases:vec![qual::Case{id:format!("box_expansion/{i}"),values:q.cases[0].values.clone()}],targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
    let mut evaluated=qual::evaluate_boxes(c,&request,columns,&[bounds.to_vec()])?;
    let result=evaluated.cases.pop().ok_or("missing box expansion result")?;
    let accepted=result.fixed_adjustable_box_certificate.as_ref().is_some_and(|v|v.fully_enclosed);
    if accepted&&(result.status!=joint::GOOD||result.witness.is_none()){return Err("expansion box certificate missing valid witness".into())}
    Ok(Attempt{query_index:i,face,intervals:bounds.to_vec(),accepted,result})
}
pub(crate) fn expand(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Policy)->Result<Report,String>{
    if q.cases.len()!=1||!(2..=4).contains(&r.axes.len())||r.seed_intervals.len()!=r.axes.len()||r.reviewed_process_envelope.len()!=r.axes.len()||
        !(1..=8).contains(&r.expansion_order.len())||!(1..=33).contains(&r.max_queries)||!(1..=8).contains(&r.max_attempts_per_face)||
        !r.minimum_relative_step.is_finite()||r.minimum_relative_step<=0.0||r.minimum_relative_step>=1.0||
        r.reviewer.trim().is_empty()||r.source.trim().is_empty()||r.seed_id.trim().is_empty()||r.seed_evidence.trim().is_empty()||
        r.process_route_id.trim().is_empty()||r.process_envelope_source.trim().is_empty(){return Err("invalid reviewed box expansion policy".into())}
    let base=baseline.cases.first().ok_or("missing expansion anchor")?;
    if base.status=="outside_reviewed_model_domain"{return Err("expansion anchor outside reviewed model".into())}
    let mut columns=Vec::new();let mut domain=Vec::new();let mut seen=BTreeSet::new();
    for (i,a) in r.axes.iter().enumerate(){
        let j=c.scenario.variables.iter().position(|v|v.id==a.variable_id).ok_or("unknown expansion variable")?;
        let v=&c.scenario.variables[j];let b=be::Interval(v.lower,v.upper);
        if !seen.insert(j)||v.unit!=a.unit||b.0>=b.1||!valid(r.seed_intervals[i])||!valid(r.reviewed_process_envelope[i])||
            !inside(r.seed_intervals[i],b)||!inside(r.reviewed_process_envelope[i],r.seed_intervals[i]){
            return Err("expansion seed must contain reviewed process envelope inside original variable domains".into())
        }
        columns.push(j);domain.push(b);
    }
    let mut faces_seen=BTreeSet::new();
    for f in &r.expansion_order{
        if !r.axes.iter().any(|a|a.variable_id==f.variable_id)||!faces_seen.insert((f.variable_id.as_str(),f.side)){return Err("duplicate or unknown expansion face".into())}
    }
    joint::budget(c,q,r.max_queries)?;
    let mut current=r.seed_intervals.clone();
    let seed=query(c,q,&columns,&current,0,None)?;
    let seed_ok=seed.accepted;let seed_status=seed.result.status;
    let mut attempts=vec![seed];let mut summaries=Vec::new();let mut supporting=0;let mut exhausted=false;
    if seed_ok{
        for f in &r.expansion_order{
            let i=r.axes.iter().position(|a|a.variable_id==f.variable_id).ok_or("missing expansion axis")?;
            let limit=coordinate(domain[i],f.side);let width=domain[i].1-domain[i].0;
            let mut frontier=limit;let mut direct=true;let(mut n,mut accepted)=(0,0);
            let status=loop{
                let old=coordinate(current[i],f.side);
                if old==limit{break "original_domain_face_reached"}
                if attempts.len()>=r.max_queries{exhausted=true;break "query_budget"}
                if n>=r.max_attempts_per_face{break "face_attempt_limit"}
                let x=if direct{frontier}else{old*0.5+frontier*0.5};
                if x==old||(x-old).abs()/width<r.minimum_relative_step{break "relative_step_or_numeric_limit"}
                if (f.side==Side::Lower&&x>old)||(f.side==Side::Upper&&x<old){return Err("non-monotone candidate expansion".into())}
                let mut candidate=current.clone();set(&mut candidate[i],f.side,x);
                if !inside(candidate[i],domain[i]){return Err("expanded candidate outside original domain".into())}
                let step=query(c,q,&columns,&candidate,attempts.len(),Some(f.clone()))?;
                n+=1;
                if step.result.status==joint::BAD{
                    // Every candidate contains the previously certified box.
                    return Err("expanded candidate proven empty despite contained certified seed".into())
                }
                if step.accepted{current=candidate;supporting=step.query_index;accepted+=1;}
                else{frontier=x;direct=false;}
                attempts.push(step);
            };
            summaries.push(FaceSummary{face:f.clone(),attempts:n,accepted_attempts:accepted,status});
        }
    }
    let candidate=seed_ok.then(||CandidateDraft{seed_id:r.seed_id.clone(),axes:r.axes.clone(),proposed_intervals:current,
        process_route_id:r.process_route_id.clone(),reviewed_process_envelope:r.reviewed_process_envelope.clone(),process_envelope_source:r.process_envelope_source.clone(),
        supporting_query_index:supporting,requires_new_cost_review:true,requires_engineering_confirmation:true});
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Greedy face-wise expansion of a supplied reviewed seed over continuous original coordinate bounds. Each accepted enclosing box has fresh sufficient fixed-adjustable enclosure. Failed enclosure shrinks the search trial bracket only; it is not an infeasibility or maximality bound. Result is order- and witness-dependent, not a globally optimal tolerance box. All other offsets fixed at anchor. No cost carryover, automatic allocation approval, physical assembly or manufactured yield.",
        axes:r.axes.clone(),anchor_case_id:q.cases[0].id.clone(),anchor_status:base.status,seed_id:r.seed_id.clone(),attempts,faces:summaries,
        candidate_draft:candidate,query_budget_exhausted:exhausted,status:if seed_ok{"certified_model_box_candidate_requires_review"}
            else if seed_status==joint::BAD{"reviewed_seed_proven_infeasible"}else{"seed_full_box_proof_unresolved"},requires_engineering_confirmation:true})
}
