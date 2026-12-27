//! Bounded adaptive partition of a continuous reviewed manufacturing box.
//! Leaves cover the original box. Only actual interval exclusion/containment
//! evidence changes classification; search exhaustion is explicit.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use crate::{floating_envelope as floating,floating_case_qualification as qual,floating_joint_projection as joint};
#[derive(Debug,Deserialize,Serialize,Clone)]
#[serde(deny_unknown_fields)]
pub struct Axis{pub variable_id:String,pub unit:String,pub evidence:String}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub source:String,pub axes:Vec<Axis>,
    /// Optional explicitly reviewed sub-box; None projects full model domain.
    #[serde(default)]pub candidate_box:Option<Vec<be::Interval>>,
    pub max_queries:usize,pub max_depth:usize,pub minimum_relative_axis_width:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub adaptive_projection:Policy}
#[derive(Debug,Serialize)]
pub struct Node{
    pub id:usize,pub parent_id:Option<usize>,pub depth:usize,pub intervals:Vec<be::Interval>,
    pub child_ids:Option<[usize;2]>,pub split_axis:Option<usize>,pub split_value:Option<f64>,
    pub status:&'static str,pub leaf_reason:&'static str,pub joint_witness:Option<Vec<f64>>,pub result:qual::CaseResult,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub axes:Vec<Axis>,pub anchor_case_id:String,pub anchor_status:&'static str,
    pub anchor_values:Vec<f64>,pub root_intervals:Vec<be::Interval>,pub nodes:Vec<Node>,pub leaf_ids:Vec<usize>,pub possible_outer_leaf_ids:Vec<usize>,
    pub proven_empty_leaf_ids:Vec<usize>,pub sufficient_leaf_ids:Vec<usize>,pub unresolved_leaf_ids:Vec<usize>,
    pub queries_used:usize,pub query_budget_exhausted:bool,pub cover_status:&'static str,pub piecewise_sufficient_cover:bool,pub requires_engineering_confirmation:bool,
}
fn split(bounds:&[be::Interval],original:&[be::Interval],minimum:f64)->Option<(usize,f64)>{
    let mut best:Option<(usize,f64,f64)>=None;
    for (i,(b,o)) in bounds.iter().zip(original).enumerate(){
        let relative=(b.1-b.0)/(o.1-o.0);let mid=b.0*0.5+b.1*0.5;
        if relative>minimum&&mid>b.0&&mid<b.1&&best.is_none_or(|(_,width,_)|relative>width){best=Some((i,relative,mid));}
    }
    best.map(|(i,_,m)|(i,m))
}
fn evaluated_nodes(c:&qual::Context<'_>,q:&qual::CaseSet,columns:&[usize],boxes:&[Vec<be::Interval>],start:usize,parent:Option<usize>,depth:usize)->Result<Vec<Node>,String>{
    let cases=(0..boxes.len()).map(|i|qual::Case{id:format!("adaptive_projection/{}",start+i),values:q.cases[0].values.clone()}).collect();
    let request=qual::CaseSet{reviewer:q.reviewer.clone(),source:q.source.clone(),variable_order:q.variable_order.clone(),
        cases,targets:q.targets.clone(),diagnose_unqualified_cases:false,policy:q.policy};
    let report=qual::evaluate_boxes(c,&request,columns,boxes)?;
    if report.cases.len()!=boxes.len(){return Err("adaptive query result count mismatch".into())}
    let offset=c.system.free_occurrences.len()*6;
    report.cases.into_iter().zip(boxes).enumerate().map(|(i,(result,b))|{
        let point=result.witness.as_ref().map(|w|columns.iter().map(|&j|w.normalized_vector[offset+j]).collect::<Vec<_>>());
        if point.as_ref().is_some_and(|p|result.status!=joint::GOOD||!joint::within(p,b)){return Err("invalid adaptive cell witness".into())}
        let full=result.fixed_adjustable_box_certificate.as_ref().is_some_and(|c|c.fully_enclosed);
        let status=if result.status==joint::BAD{"proven_empty"}else if full&&point.is_some(){"sufficient_fixed_adjustable"}else{"unresolved_outer"};
        if full&&point.is_none(){return Err("adaptive full-box proof missing witness".into())}
        if result.status=="outside_reviewed_model_domain"{return Err("adaptive anchor outside reviewed model".into())}
        Ok(Node{id:start+i,parent_id:parent,depth,intervals:b.clone(),child_ids:None,split_axis:None,split_value:None,status,
            leaf_reason:if status=="unresolved_outer"{"pending"}else{"certified"},joint_witness:point,result})
    }).collect()
}
pub(crate) fn project(c:&qual::Context<'_>,q:&qual::CaseSet,baseline:&qual::Report,r:&Policy)->Result<Report,String>{
    if q.cases.len()!=1||!(2..=4).contains(&r.axes.len())||!(1..=63).contains(&r.max_queries)||!(1..=16).contains(&r.max_depth)||
        !r.minimum_relative_axis_width.is_finite()||r.minimum_relative_axis_width<=0.0||r.minimum_relative_axis_width>=1.0||
        r.reviewer.trim().is_empty()||r.source.trim().is_empty(){return Err("invalid bounded adaptive projection policy".into())}
    let base=baseline.cases.first().ok_or("missing adaptive projection anchor")?;
    if base.status=="outside_reviewed_model_domain"{return Err("adaptive projection anchor outside reviewed domain".into())}
    let mut columns=Vec::new();let mut original=Vec::new();let mut seen=BTreeSet::new();
    for a in &r.axes{
        let i=c.scenario.variables.iter().position(|v|v.id==a.variable_id).ok_or("unknown adaptive projection variable")?;
        let v=&c.scenario.variables[i];
        if !seen.insert(i)||a.unit!=v.unit||a.evidence.trim().is_empty()||v.lower>=v.upper{
            return Err("adaptive axes require distinct documented nonzero intervals in native units".into())
        }
        columns.push(i);original.push(be::Interval(v.lower,v.upper));
    }
    if let Some(b)=&r.candidate_box{
        if b.len()!=original.len()||b.iter().zip(&original).any(|(x,o)|!x.0.is_finite()||!x.1.is_finite()||x.0>=x.1||x.0<o.0||x.1>o.1){
            return Err("candidate adaptive cover box must be nondegenerate and within reviewed manufacturing domains".into())
        }
        original=b.clone();
    }
    joint::budget(c,q,r.max_queries)?;
    let mut nodes=evaluated_nodes(c,q,&columns,&[original.clone()],0,None,0)?;
    // Breadth-first stable splitting. Never discard an unresolved leaf when
    // the remaining budget cannot evaluate *both* closed children.
    let mut cursor=0;
    while cursor<nodes.len(){
        if nodes[cursor].status!="unresolved_outer"{cursor+=1;continue}
        if nodes[cursor].depth>=r.max_depth{nodes[cursor].leaf_reason="depth_limit";cursor+=1;continue}
        let Some((axis,mid))=split(&nodes[cursor].intervals,&original,r.minimum_relative_axis_width)else{
            nodes[cursor].leaf_reason="relative_width_or_numeric_limit";cursor+=1;continue
        };
        if nodes.len()+2>r.max_queries{nodes[cursor].leaf_reason="query_budget";cursor+=1;continue}
        let mut left=nodes[cursor].intervals.clone();let mut right=left.clone();
        left[axis].1=mid;right[axis].0=mid;
        let first=nodes.len();let depth=nodes[cursor].depth+1;
        let children=evaluated_nodes(c,q,&columns,&[left,right],first,Some(cursor),depth)?;
        nodes[cursor].child_ids=Some([first,first+1]);nodes[cursor].split_axis=Some(axis);
        nodes[cursor].split_value=Some(mid);nodes[cursor].leaf_reason="split";nodes.extend(children);cursor+=1;
    }
    let offset=c.system.free_occurrences.len()*6;
    let points:Vec<Vec<f64>>=nodes.iter().filter_map(|n|n.joint_witness.clone()).chain(base.witness.as_ref().map(|w|columns.iter().map(|&i|w.normalized_vector[offset+i]).collect())).collect();
    if nodes.iter().filter(|n|n.status=="proven_empty").any(|n|points.iter().any(|p|joint::within(p,&n.intervals))||
        nodes.iter().filter(|m|m.status=="sufficient_fixed_adjustable").any(|m|m.intervals.iter().zip(&n.intervals).all(|(x,y)|x.0<=y.1&&y.0<=x.1))){
        return Err("adaptive projection contradiction: witness inside excluded cell".into())
    }
    let mut leaves=Vec::new();let mut outer=Vec::new();let mut empty=Vec::new();let mut sufficient=Vec::new();let mut unresolved=Vec::new();
    for n in nodes.iter().filter(|n|n.child_ids.is_none()){
        leaves.push(n.id);
        match n.status{
            "proven_empty"=>empty.push(n.id),
            "sufficient_fixed_adjustable"=>{sufficient.push(n.id);outer.push(n.id);},
            _=>{unresolved.push(n.id);outer.push(n.id);},
        }
    }
    let used=nodes.len();let exhausted=nodes.iter().any(|n|n.leaf_reason=="query_budget");
    // Structural coverage follows from retaining both closed children of
    // every split. A leaf's own fixed adjustable witness suffices for all
    // its manufacturing points; different leaves may have different poses.
    // Success of this test is sufficient to prove that every point has
    // at least one numerical configuration; failure is not necessary evidence.
    let covered=!leaves.is_empty()&&sufficient.len()==leaves.len();
    let cover_status=if covered{"piecewise_sufficient_for_every_point_in_root_box"}
        else if !empty.is_empty(){"root_box_contains_proven_infeasible_manufacturing_points"}
        else{"whole_root_box_coverage_unresolved"};
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),
        basis:"Adaptive closed-box partition of 2..4 manufacturing axes with other offsets fixed at anchor. Split unresolved leaves along largest relative axis width, deterministic breadth-first. Leaves cover the full reviewed root box or explicit candidate sub-box. Empty leaves are proven excluded; sufficient leaves hold under one fixed adjustable numerical configuration each, which may differ between leaves; remaining leaves are outer possibilities only. Boundaries overlap. All leaves sufficient proves for every manufacturing point existence of at least one numerical adjustable configuration; no assertion of one shared pose across leaves or a continuous adjustment path. An empty leaf provides a counterexample to universal model feasibility; unknown leaves prevent proof. No volume probability, unique pose, global optimum or engineering release.",
        axes:r.axes.clone(),anchor_case_id:q.cases[0].id.clone(),anchor_status:base.status,anchor_values:q.cases[0].values.clone(),root_intervals:original,
        nodes,leaf_ids:leaves,possible_outer_leaf_ids:outer,proven_empty_leaf_ids:empty,sufficient_leaf_ids:sufficient,unresolved_leaf_ids:unresolved,
        queries_used:used,query_budget_exhausted:exhausted,cover_status,piecewise_sufficient_cover:covered,requires_engineering_confirmation:true})
}
