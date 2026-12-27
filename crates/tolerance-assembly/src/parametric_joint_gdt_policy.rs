//! Policy over the same finite reviewed cases, not a probability model or
//! a simultaneous zone optimizer. Common datum IDs refer to the same frame.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::Exchange;
use crate::parametric_joint_gdt as joint;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Group{
    pub id:String,pub check_ids:Vec<String>,pub common_datum_system_id:String,
    pub include_dimensional_limits:bool,pub minimum_pass_fraction:f64,
    pub maximum_unknown_fraction:f64,pub source:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub analysis:joint::Request,pub groups:Vec<Group>,pub reviewer:String}
#[derive(Debug,Serialize)]
pub struct UnknownDetail{pub check_id:String,pub status:&'static str,pub diagnostic:Option<String>}
#[derive(Debug,Serialize)]
pub struct CaseOutcome{pub case_id:String,pub status:&'static str,pub failed_checks:Vec<String>,pub unknown_checks:Vec<String>,
    pub unknown_details:Vec<UnknownDetail>,pub dimensional_failure:bool,pub dimensional_unknown:bool}
#[derive(Debug,Serialize)]
pub struct ZoneAudit{pub check_id:String,pub observed_size_cases:usize,pub out_of_size_cases:usize,pub positive_bonus_cases:usize,
    pub minimum_effective_tolerance_mm:Option<f64>,pub maximum_effective_tolerance_mm:Option<f64>,
    pub controlling_case_id:Option<String>,pub minimum_zone_margin_mm:Option<f64>,
    pub controlling_size_case_id:Option<String>,pub minimum_signed_size_margin_mm:Option<f64>}
#[derive(Debug,Serialize)]
pub struct Pair{pub first:String,pub second:String,pub both_observed:usize,pub both_failed:usize,
    pub both_passed:usize,pub first_only_failed:usize,pub second_only_failed:usize,
    pub unresolved_in_either:usize,pub possible_additional_co_failures:usize,pub finite_co_failure_fraction_bounds:[f64;2]}
#[derive(Debug,Serialize)]
pub struct GroupReport{
    pub id:String,pub common_datum_system_id:String,pub source:String,pub include_dimensional_limits:bool,
    pub cases:Vec<CaseOutcome>,pub passed:usize,pub failed:usize,pub unknown:usize,
    pub finite_pass_fraction_bounds:[f64;2],pub unknown_fraction:f64,
    pub cases_with_unresolved_evidence:usize,pub unresolved_evidence_fraction:f64,
    pub minimum_pass_fraction:f64,pub maximum_unknown_fraction:f64,pub policy_status:&'static str,
    pub co_failures:Vec<Pair>,pub material_audit:Vec<ZoneAudit>,
}
#[derive(Debug,Serialize)]
pub struct Report{pub document_key:String,pub reviewer:String,pub basis:&'static str,pub analysis:joint::Report,pub groups:Vec<GroupReport>}
fn fraction(v:f64)->bool{v.is_finite()&&(0.0..=1.0).contains(&v)}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    if r.reviewer.trim().is_empty()||!(1..=32).contains(&r.groups.len()){return Err("invalid reviewed group inventory".into())}
    let mut groups=BTreeSet::new();
    let checks:BTreeMap<_,_>=r.analysis.checks.iter().map(|c|(c.id.as_str(),c)).collect();
    for g in &r.groups{
        if g.id.trim().is_empty()||!groups.insert(g.id.as_str())||g.source.trim().is_empty()||
            !(1..=32).contains(&g.check_ids.len())||!fraction(g.minimum_pass_fraction)||!fraction(g.maximum_unknown_fraction){
            return Err("invalid reviewed group policy".into())
        }
        let mut seen=BTreeSet::new();
        for id in &g.check_ids{
            if !seen.insert(id.as_str())||!checks.get(id.as_str()).is_some_and(|c|c.datum_system_id==g.common_datum_system_id){
                return Err("group members must be distinct checks using the explicit common datum system".into())
            }
        }
    }
    let analysis=joint::evaluate(exchange,&r.analysis)?;
    let n=analysis.cases.len();
    if n==0{return Err("no explicit cases".into())}
    let mut results=Vec::new();
    for g in &r.groups{
        let mut outcomes=Vec::new();let (mut passed,mut failed,mut unknown)=(0,0,0);let mut incomplete=0usize;
        let mut pairs=Vec::new();
        let mut audits:Vec<_>=g.check_ids.iter().map(|id|ZoneAudit{check_id:id.clone(),observed_size_cases:0,out_of_size_cases:0,positive_bonus_cases:0,
            minimum_effective_tolerance_mm:None,maximum_effective_tolerance_mm:None,controlling_case_id:None,minimum_zone_margin_mm:None,controlling_size_case_id:None,minimum_signed_size_margin_mm:None}).collect();
        for (i,a) in g.check_ids.iter().enumerate(){for b in &g.check_ids[i+1..]{pairs.push(Pair{first:a.clone(),second:b.clone(),both_observed:0,both_failed:0,both_passed:0,first_only_failed:0,second_only_failed:0,unresolved_in_either:0,possible_additional_co_failures:0,finite_co_failure_fraction_bounds:[0.,0.]})}}
        for c in &analysis.cases{
            let by_id:BTreeMap<_,_>=c.checks.iter().map(|v|(v.check_id.as_str(),v)).collect();
            let result=|id:&str|by_id.get(id).and_then(|v|v.result.as_ref());
            let mut failed_checks=Vec::new();let mut unknown_checks=Vec::new();let mut unknown_details=Vec::new();
            for (id,audit) in g.check_ids.iter().zip(audits.iter_mut()){
                match result(id){
                    Some(q)=>{
                        if !q.observed_zone_pass{failed_checks.push(id.clone())}
                        if let Some(in_limits)=q.size_in_limits{audit.observed_size_cases+=1;if !in_limits{audit.out_of_size_cases+=1}}
                        if let Some(b)=&q.bonus_evidence{
                            let margin=(b.observed_size_mm-b.lower_size_mm).min(b.upper_size_mm-b.observed_size_mm);
                            if !margin.is_finite(){return Err("size margin arithmetic overflow".into())}
                            if audit.minimum_signed_size_margin_mm.map_or(true,|m|margin<m){
                                audit.minimum_signed_size_margin_mm=Some(margin);audit.controlling_size_case_id=Some(c.case_id.clone());
                            }
                        }
                        if q.bonus_mm>0.0{audit.positive_bonus_cases+=1}
                        let t=q.effective_tolerance_mm;
                        audit.minimum_effective_tolerance_mm=Some(audit.minimum_effective_tolerance_mm.map_or(t,|x|x.min(t)));
                        audit.maximum_effective_tolerance_mm=Some(audit.maximum_effective_tolerance_mm.map_or(t,|x|x.max(t)));
                        let margin=t-q.deviation_mm;
                        if audit.minimum_zone_margin_mm.map_or(true,|x|margin<x){audit.minimum_zone_margin_mm=Some(margin);audit.controlling_case_id=Some(c.case_id.clone())}
                    }
                    None=>{
                        unknown_checks.push(id.clone());
                        let trace=by_id.get(id.as_str()).ok_or("missing checked case trace")?;
                        unknown_details.push(UnknownDetail{check_id:id.clone(),status:trace.status,diagnostic:trace.diagnostic.clone()});
                    },
                }
            }
            for p in &mut pairs{
                let a=result(&p.first).map(|q|q.observed_zone_pass);
                let b=result(&p.second).map(|q|q.observed_zone_pass);
                match (a,b){
                    (Some(a),Some(b))=>{
                        p.both_observed+=1;
                        match (a,b){(true,true)=>p.both_passed+=1,(false,false)=>p.both_failed+=1,
                            (false,true)=>p.first_only_failed+=1,(true,false)=>p.second_only_failed+=1}
                    },
                    _=>{
                        p.unresolved_in_either+=1;
                        // A known passing check precludes co-failure even
                        // when its counterpart has no usable observation.
                        if a!=Some(true)&&b!=Some(true){p.possible_additional_co_failures+=1;}
                    }
                }
            }
            let dimensional_failure=g.include_dimensional_limits&&c.dimensional_pass==Some(false);
            let dimensional_unknown=g.include_dimensional_limits&&c.dimensional_pass.is_none();
            if dimensional_unknown||!unknown_checks.is_empty(){incomplete+=1;}
            let status=if dimensional_failure||!failed_checks.is_empty(){failed+=1;"observed_fail"}
                else if dimensional_unknown||!unknown_checks.is_empty(){unknown+=1;"unknown"}
                else{passed+=1;"observed_pass"};
            outcomes.push(CaseOutcome{case_id:c.case_id.clone(),status,failed_checks,unknown_checks,unknown_details,dimensional_failure,dimensional_unknown});
        }
        for p in &mut pairs{p.finite_co_failure_fraction_bounds=[p.both_failed as f64/n as f64,
            (p.both_failed+p.possible_additional_co_failures) as f64/n as f64];}
        let lower=passed as f64/n as f64;let upper=(passed+unknown) as f64/n as f64;let u=unknown as f64/n as f64;
        let status=if upper<g.minimum_pass_fraction{"finite_case_policy_fail"}
            else if u>g.maximum_unknown_fraction{"insufficient_case_coverage"}
            else if lower>=g.minimum_pass_fraction{"finite_case_policy_met"}
            else{"indeterminate"};
        results.push(GroupReport{id:g.id.clone(),common_datum_system_id:g.common_datum_system_id.clone(),source:g.source.clone(),
            include_dimensional_limits:g.include_dimensional_limits,cases:outcomes,passed,failed,unknown,finite_pass_fraction_bounds:[lower,upper],
            unknown_fraction:u,cases_with_unresolved_evidence:incomplete,unresolved_evidence_fraction:incomplete as f64/n as f64,minimum_pass_fraction:g.minimum_pass_fraction,maximum_unknown_fraction:g.maximum_unknown_fraction,
            policy_status:status,co_failures:pairs,material_audit:audits});
    }
    Ok(Report{document_key:analysis.document_key.clone(),reviewer:r.reviewer.clone(),basis:"Equal-count bounds over explicitly listed cases only. Common frame, not optimized simultaneous datum mobility; zone margin does not substitute for size limits. Decision-unknown fraction is separate from incomplete-evidence fraction (a known failure may coexist with a missing check); pair bounds describe finite counts only. No production probability, GD&T release or automatic approval.",analysis,groups:results})
}
