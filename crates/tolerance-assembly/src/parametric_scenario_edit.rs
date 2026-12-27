//! Reviewed numerical scenario revisions; this does not modify B-Rep,
//! manufacture PMI, infer a process law, or silently rebind native geometry.
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_propagation as prop,parametric_pose as solver,parametric_measurement as target,
    parametric_constraints::ContactKind};
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Edit{
    VariableBounds{variable_id:String,expected:[f64;2],replacement:[f64;2],evidence:String},
    MeasurementLimits{measurement_id:String,expected_mm:[f64;2],replacement_mm:[f64;2],evidence:String},
    /// Keep the confirmed relationship kind; a semantic role change needs
    /// the separate engineering model-review workflow.
    ContactGap{contact_id:String,expected:ContactKind,replacement:ContactKind,evidence:String},
    AddReviewedTarget{target:target::Target,evidence:String},
    RemoveMeasurement{measurement_id:String,expected_mm:[f64;2],evidence:String},
    /// Explicit case replacement, e.g. after narrowing variable bounds.
    ReplaceCases{expected_case_ids:Vec<String>,cases:Vec<prop::Case>,evidence:String},
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub document_key:String,pub parent_revision_id:String,pub revision_id:String,
    pub reviewer:String,pub source:String,pub model:prop::Scenario,pub edits:Vec<Edit>,
}
#[derive(Debug,Serialize)]
pub struct Audit{
    pub category:&'static str,pub object_id:String,pub before:Value,pub after:Value,pub evidence:String,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub parent_revision_id:String,pub revision_id:String,
    pub reviewer:String,pub source:String,pub audits:Vec<Audit>,
    pub process_review_required_for_variables:Vec<String>,pub invalidate_old_solver_results:bool,
    pub scenario:prop::Scenario,pub status:&'static str,
}
fn present(s:&str)->bool{!s.trim().is_empty()}
fn interval(x:[f64;2])->bool{x.iter().all(|x|x.is_finite()&&x.abs()<=1e12)&&x[0]<=x[1]}
fn same_kind(a:&ContactKind,b:&ContactKind)->bool{
    matches!((a,b),(ContactKind::Bilateral{..},ContactKind::Bilateral{..})|(ContactKind::Unilateral{..},ContactKind::Unilateral{..}))
}
fn gap_matches(a:&ContactKind,b:&ContactKind)->bool{
    match (a,b){
        (ContactKind::Bilateral{allowed_gap_mm:x},ContactKind::Bilateral{allowed_gap_mm:y})=>x==y,
        (ContactKind::Unilateral{minimum_gap_mm:x},ContactKind::Unilateral{minimum_gap_mm:y})=>x==y,
        _=>false,
    }
}
fn reserve(seen:&mut BTreeSet<(&'static str,String)>,category:&'static str,id:&str,e:&str)->Result<(),String>{
    if !present(id)||!present(e)||!seen.insert((category,id.to_owned())){return Err("duplicate, empty or undocumented scenario edit".into())}
    Ok(())
}
pub fn apply(exchange:&Exchange,r:Request)->Result<Report,String>{
    if r.document_key!=exchange.document_key||r.model.assembly.document_key!=r.document_key||
        !present(&r.parent_revision_id)||!present(&r.revision_id)||r.parent_revision_id==r.revision_id||
        !present(&r.reviewer)||!present(&r.source)||r.edits.is_empty()||r.edits.len()>128{
        return Err("invalid reviewed scenario revision metadata".into())
    }
    let mut model=r.model;
    solver::validate_scenario(exchange,&model.assembly)?;
    prop::Model::new(exchange,&model,1)?;
    let mut seen=BTreeSet::new();let mut audits=Vec::new();let mut process_review=BTreeSet::new();
    for edit in r.edits{
        match edit{
            Edit::VariableBounds{variable_id,expected,replacement,evidence}=>{
                reserve(&mut seen,"variable",&variable_id,&evidence)?;
                let v=model.variables.iter_mut().find(|v|v.id==variable_id).ok_or("unknown manufacturing variable")?;
                if expected!=[v.lower,v.upper]||!interval(replacement)||replacement[0]>0.0||replacement[1]<0.0||expected==replacement{
                    return Err("stale or invalid signed variable interval".into())
                }
                let before=json!({"bounds":[v.lower,v.upper],"source":v.source});
                v.lower=replacement[0];v.upper=replacement[1];
                v.source=format!("{} | revision {}: {}",v.source,r.revision_id,evidence);
                let after=json!({"bounds":[v.lower,v.upper],"source":v.source});
                process_review.insert(variable_id.clone());
                audits.push(Audit{category:"variable_bounds",object_id:variable_id,before,after,evidence});
            }
            Edit::MeasurementLimits{measurement_id,expected_mm,replacement_mm,evidence}=>{
                reserve(&mut seen,"measurement",&measurement_id,&evidence)?;
                let m=model.measurements.iter_mut().find(|m|m.id==measurement_id).ok_or("unknown functional measurement")?;
                if m.limits_mm!=expected_mm||!interval(replacement_mm)||replacement_mm==expected_mm{return Err("stale or invalid functional limits".into())}
                let before=json!({"limits_mm":m.limits_mm,"source":m.source});
                m.limits_mm=replacement_mm;m.source=format!("{} | revision {}: {}",m.source,r.revision_id,evidence);
                let after=json!({"limits_mm":m.limits_mm,"source":m.source});
                audits.push(Audit{category:"measurement_limits",object_id:measurement_id,before,after,evidence});
            }
            Edit::ContactGap{contact_id,expected,replacement,evidence}=>{
                reserve(&mut seen,"contact",&contact_id,&evidence)?;
                let c=model.assembly.mates.iter_mut().find(|c|c.id==contact_id).ok_or("unknown reviewed contact")?;
                if !gap_matches(&c.kind,&expected)||!same_kind(&expected,&replacement)||gap_matches(&expected,&replacement){
                    return Err("stale gap edit or forbidden implicit contact-kind change".into())
                }
                let before=json!({"kind":c.kind,"engineering_evidence":c.engineering_evidence});
                c.kind=replacement;c.engineering_evidence=format!("{} | revision {}: {}",c.engineering_evidence,r.revision_id,evidence);
                let after=json!({"kind":c.kind,"engineering_evidence":c.engineering_evidence});
                audits.push(Audit{category:"contact_gap",object_id:contact_id,before,after,evidence});
            }
            Edit::AddReviewedTarget{target:t,evidence}=>{
                let id=t.id.clone();reserve(&mut seen,"measurement",&id,&evidence)?;
                if model.measurements.iter().any(|m|m.id==id){return Err("new target ID already exists".into())}
                let review=target::Request{document_key:r.document_key.clone(),reviewer:Some(r.reviewer.clone()),
                    targets:vec![t],reviewed_assembly:None,max_paths_per_target:1,max_path_length:1,max_graph_visits_per_target:1};
                let mut built=target::build(exchange,&review)?;
                let mut m=built.targets.pop().and_then(|t|t.measurement).ok_or("new functional target lacks reviewed source, limits or native evidence")?;
                m.source=format!("{} | revision {}: {}",m.source,r.revision_id,evidence);
                let after=serde_json::to_value(&m).map_err(|e|e.to_string())?;
                model.measurements.push(m);
                audits.push(Audit{category:"add_reviewed_target",object_id:id,before:Value::Null,after,evidence});
            }
            Edit::RemoveMeasurement{measurement_id,expected_mm,evidence}=>{
                reserve(&mut seen,"measurement",&measurement_id,&evidence)?;
                let i=model.measurements.iter().position(|m|m.id==measurement_id).ok_or("unknown functional measurement")?;
                if model.measurements[i].limits_mm!=expected_mm{return Err("stale functional removal limits".into())}
                let previous=model.measurements.remove(i);
                let before=serde_json::to_value(&previous).map_err(|e|e.to_string())?;
                audits.push(Audit{category:"remove_measurement",object_id:measurement_id,before,after:Value::Null,evidence});
            }
            Edit::ReplaceCases{expected_case_ids,cases,evidence}=>{
                reserve(&mut seen,"cases","manufacturing_cases",&evidence)?;
                let current:Vec<_>=model.cases.iter().map(|c|c.id.clone()).collect();
                if current!=expected_case_ids||cases.len()>128{return Err("stale case inventory or replacement budget".into())}
                let before=serde_json::to_value(&model.cases).map_err(|e|e.to_string())?;
                model.cases=cases;
                let after=serde_json::to_value(&model.cases).map_err(|e|e.to_string())?;
                audits.push(Audit{category:"replace_cases",object_id:"manufacturing_cases".into(),before,after,evidence});
            }
        }
    }
    // Preserve topology, occurrence poses, bindings and reviewed contact kinds.
    // Reuse the actual input validation; do not solve or silently drop cases.
    solver::validate_scenario(exchange,&model.assembly)?;
    prop::Model::new(exchange,&model,1)?;
    Ok(Report{document_key:r.document_key,parent_revision_id:r.parent_revision_id,revision_id:r.revision_id,
        reviewer:r.reviewer,source:r.source,audits,process_review_required_for_variables:process_review.into_iter().collect(),
        invalidate_old_solver_results:true,scenario:model,status:"reviewed_scenario_revision_prepared_not_solved"})
}
