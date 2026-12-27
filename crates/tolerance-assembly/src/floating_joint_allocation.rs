//! Pareto screening of explicitly supplied candidate tolerance boxes and
//! process envelopes in one reviewed first-order assembly model.
//! No manufacturing simulation, inference of capability, or release action.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use crate::{floating_envelope as floating,floating_case_qualification as qual,floating_joint_projection as joint};
#[derive(Debug,Deserialize,Serialize,Clone)]
#[serde(deny_unknown_fields)]
pub struct Axis{pub variable_id:String,pub unit:String}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct OptionInput{
    pub id:String,pub source:String,pub proposed_intervals:Vec<be::Interval>,
    pub process_route_id:String,pub process_envelope_source:String,pub reviewed_process_envelope:Vec<be::Interval>,
    pub recurring_cost_per_started_unit:f64,pub cost_source:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub axes:Vec<Axis>,pub baseline_option_id:String,
    pub cost_unit:String,pub comparable_cost_scope:String,pub maximum_recurring_cost_per_started_unit:Option<f64>,
    pub acknowledge_conditional_model_only:bool,pub options:Vec<OptionInput>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub allocation:Policy,
}
#[derive(Debug,Serialize)]
pub struct OptionResult{
    pub id:String,pub source:String,pub proposed_intervals:Vec<be::Interval>,
    pub process_route_id:String,pub process_envelope_source:String,pub reviewed_process_envelope:Vec<be::Interval>,
    pub capability_not_contained_axis_indices:Vec<usize>,pub recurring_cost_per_started_unit:f64,pub cost_source:String,
    pub within_cost_ceiling:bool,pub numerical_status:&'static str,pub fixed_adjustable_full_box_proof:bool,
    pub screening_status:&'static str,pub pareto_eligible:bool,pub dominated_by_option_ids:Vec<String>,
    pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub anchor_case_id:String,pub anchor_status:&'static str,
    pub axes:Vec<Axis>,pub cost_unit:String,pub comparable_cost_scope:String,pub maximum_recurring_cost_per_started_unit:Option<f64>,
    pub baseline_option_id:String,pub options:Vec<OptionResult>,pub pareto_option_ids:Vec<String>,
    pub unresolved_option_ids:Vec<String>,pub status:&'static str,pub requires_engineering_confirmation:bool,
}
fn valid(b:be::Interval)->bool{b.0.is_finite()&&b.1.is_finite()&&b.0<=b.1&&b.0.abs().max(b.1.abs())<=1e12}
fn contains(a:be::Interval,b:be::Interval)->bool{a.0<=b.0&&a.1>=b.1}
fn cost_ok(x:f64)->bool{x.is_finite()&&x>=0.0&&x<=1e12}
fn dominates(a:&OptionResult,b:&OptionResult)->bool{
    if !a.pareto_eligible||!b.pareto_eligible||a.recurring_cost_per_started_unit>b.recurring_cost_per_started_unit{return false}
    // Prefer interval containment rather than summing widths of mixed units
    // or ranking equal-width but shifted intervals as equivalent.
    a.proposed_intervals.iter().zip(&b.proposed_intervals).all(|(&x,&y)|contains(x,y))&&
        (a.recurring_cost_per_started_unit<b.recurring_cost_per_started_unit||a.proposed_intervals.iter().zip(&b.proposed_intervals).any(|(x,y)|x.0<y.0||x.1>y.1))
}
pub(crate) fn screen(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Policy)->Result<Report,String>{
    if q.cases.len()!=1||!(2..=4).contains(&r.axes.len())||!(1..=12).contains(&r.options.len())||
        !r.acknowledge_conditional_model_only||r.reviewer.trim().is_empty()||r.source.trim().is_empty()||
        r.cost_unit.trim().is_empty()||r.comparable_cost_scope.trim().is_empty()||r.baseline_option_id.trim().is_empty()||
        r.maximum_recurring_cost_per_started_unit.is_some_and(|v|!cost_ok(v)){
        return Err("joint allocation requires reviewed axes, options, comparable cost scope and conditional-model acknowledgement".into())
    }
    let anchor=&q.cases[0];let base=baseline.cases.first().ok_or("missing allocation anchor")?;
    if base.status=="outside_reviewed_model_domain"{return Err("allocation anchor outside reviewed domain".into())}
    let mut columns=Vec::new();let mut seen=BTreeSet::new();
    for a in &r.axes{
        let i=c.scenario.variables.iter().position(|v|v.id==a.variable_id).ok_or("unknown allocation axis")?;
        if !seen.insert(i)||a.unit!=c.scenario.variables[i].unit{return Err("duplicate allocation axis or wrong native unit".into())}
        columns.push(i);
    }
    let mut ids=BTreeSet::new();let mut boxes=Vec::new();
    for o in &r.options{
        if o.id.trim().is_empty()||!ids.insert(o.id.as_str())||o.source.trim().is_empty()||o.process_route_id.trim().is_empty()||
            o.process_envelope_source.trim().is_empty()||o.cost_source.trim().is_empty()||!cost_ok(o.recurring_cost_per_started_unit)||
            o.proposed_intervals.len()!=columns.len()||o.reviewed_process_envelope.len()!=columns.len()||
            o.reviewed_process_envelope.iter().any(|&b|!valid(b)){
            return Err("invalid allocation option or missing reviewed capability/cost provenance".into())
        }
        for (&b,&i) in o.proposed_intervals.iter().zip(&columns){
            let v=&c.scenario.variables[i];
            if !valid(b)||b.0<v.lower||b.1>v.upper{return Err("allocation option outside original reviewed model domain".into())}
        }
        boxes.push(o.proposed_intervals.clone());
    }
    if !ids.contains(r.baseline_option_id.as_str()){return Err("missing named baseline allocation option".into())}
    joint::budget(c,q,boxes.len())?;
    let cases=r.options.iter().enumerate().map(|(i,_)|qual::Case{id:format!("joint_allocation/{i}"),values:anchor.values.clone()}).collect();
    let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
        cases,targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
    let evaluated=qual::evaluate_boxes(c,&request,&columns,&boxes)?;
    let mut options=Vec::new();let mut unknown=Vec::new();
    for (o,result) in r.options.iter().zip(evaluated.cases){
        let not_contained:Vec<_>=o.proposed_intervals.iter().zip(&o.reviewed_process_envelope).enumerate()
            .filter_map(|(i,(&a,&b))|(!contains(a,b)).then_some(i)).collect();
        let affordable=r.maximum_recurring_cost_per_started_unit.is_none_or(|limit|o.recurring_cost_per_started_unit<=limit);
        let robust=result.fixed_adjustable_box_certificate.as_ref().is_some_and(|v|v.fully_enclosed);
        let numerical=result.status;
        if robust&&numerical!=joint::GOOD{return Err("allocation enclosure contradicts witness status".into())}
        let eligible=robust&&not_contained.is_empty()&&affordable;
        let status=if !not_contained.is_empty(){"reviewed_process_envelope_not_contained"}
            else if !affordable{"reviewed_cost_ceiling_exceeded"}
            else if numerical==joint::BAD{"candidate_box_proven_infeasible_in_model"}
            else if !robust{"fixed_adjustable_full_box_proof_unresolved"}
            else{"eligible_for_conditional_pareto_screening"};
        if not_contained.is_empty()&&affordable&&numerical!=joint::BAD&&!robust{unknown.push(o.id.clone());}
        options.push(OptionResult{id:o.id.clone(),source:o.source.clone(),proposed_intervals:o.proposed_intervals.clone(),
            process_route_id:o.process_route_id.clone(),process_envelope_source:o.process_envelope_source.clone(),reviewed_process_envelope:o.reviewed_process_envelope.clone(),
            capability_not_contained_axis_indices:not_contained,recurring_cost_per_started_unit:o.recurring_cost_per_started_unit,cost_source:o.cost_source.clone(),
            within_cost_ceiling:affordable,numerical_status:numerical,fixed_adjustable_full_box_proof:robust,screening_status:status,pareto_eligible:eligible,
            dominated_by_option_ids:Vec::new(),result});
    }
    // Check contradictory witness against independently proven-empty options.
    let offset=c.system.free_occurrences.len()*6;
    let points:Vec<Vec<f64>>=options.iter().filter_map(|o|o.result.witness.as_ref()).chain(base.witness.as_ref())
        .map(|w|columns.iter().map(|&i|w.normalized_vector[offset+i]).collect()).collect();
    if options.iter().filter(|o|o.numerical_status==joint::BAD).any(|o|points.iter().any(|p|joint::within(p,&o.proposed_intervals))){
        return Err("contradictory allocation witness and proven-empty candidate".into())
    }
    let mut front=Vec::new();
    for i in 0..options.len(){
        if !options[i].pareto_eligible{continue}
        let dominated_by:Vec<_>=options.iter().enumerate().filter(|(j,a)|*j!=i&&dominates(a,&options[i])).map(|(_,a)|a.id.clone()).collect();
        if dominated_by.is_empty(){front.push(options[i].id.clone());}
        options[i].dominated_by_option_ids=dominated_by;
    }
    let status=if front.is_empty(){"no_candidate_proven_eligible"}else if unknown.is_empty(){"conditional_pareto_front_of_reviewed_eligible_options"}else{"conditional_pareto_front_with_unresolved_alternatives"};
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Reviewed discrete tolerance boxes in 2..4 manufacturing variables with all others fixed at anchor. Eligibility requires a sufficient uncontracted whole-box witness at one fixed adjustable configuration, containment of externally reviewed process envelope and explicit comparable cost ceiling. Pareto dominance minimizes supplied recurring cost and prefers interval containment coordinatewise, not summed widths. Unknown alternatives are not proven dominated. No probability, independent capability inference, global optimization, manufacturing yield, physical seating, or automatic allocation release.",
        anchor_case_id:anchor.id.clone(),anchor_status:base.status,axes:r.axes.clone(),cost_unit:r.cost_unit.clone(),comparable_cost_scope:r.comparable_cost_scope.clone(),
        maximum_recurring_cost_per_started_unit:r.maximum_recurring_cost_per_started_unit,baseline_option_id:r.baseline_option_id.clone(),
        options,pareto_option_ids:front,unresolved_option_ids:unknown,status,requires_engineering_confirmation:true})
}
