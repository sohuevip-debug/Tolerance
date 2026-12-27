//! Reviewed numerical scenario revisions; this does not modify B-Rep,
//! manufacture PMI, infer a process law, or silently rebind native geometry.
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_propagation as prop,parametric_measurement as target,parametric_chain_graph as graph,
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
pub struct EditImpact{
    pub edit_category:&'static str,pub object_id:String,
    pub before_related_target_ids:Vec<String>,pub after_related_target_ids:Vec<String>,
    pub affected_variable_ids:Vec<String>,pub affected_contact_ids:Vec<String>,
    pub affected_faces:Vec<tolerance_drafton_bridge::exchange::FaceKey>,
}
#[derive(Clone,Debug,PartialEq,Eq,PartialOrd,Ord,Serialize)]
pub struct ConflictFinding{
    pub kind:&'static str,pub measurement_ids:Vec<String>,pub contact_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct StructuralRevision{
    pub before_conflict_findings:Vec<ConflictFinding>,pub after_conflict_findings:Vec<ConflictFinding>,
    pub added_finding_keys:Vec<ConflictFinding>,pub removed_finding_keys:Vec<ConflictFinding>,
    pub retained_finding_keys:Vec<ConflictFinding>,pub impacts:Vec<EditImpact>,
    pub requires_conflict_resolution_before_use:bool,
    pub basis:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub parent_revision_id:String,pub revision_id:String,
    pub reviewer:String,pub source:String,pub audits:Vec<Audit>,
    pub process_review_required_for_variables:Vec<String>,pub invalidate_old_solver_results:bool,
    pub scenario:prop::Scenario,pub status:&'static str,pub structural_revision:StructuralRevision,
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
pub(crate) fn findings(a:&graph::Report)->BTreeSet<ConflictFinding>{
    let mut out=BTreeSet::new();
    for g in a.equivalent_measurement_limit_groups.iter().filter(|q|q.conflicting){
        let mut ids:Vec<_>=g.members.iter().map(|m|m.measurement_id.clone()).collect();ids.sort();ids.dedup();
        out.insert(ConflictFinding{kind:"equivalent_scalar_limits",measurement_ids:ids,contact_ids:vec![]});
    }
    for g in a.fixed_contact_gap_groups.iter().filter(|q|q.residual_relaxed_conflict){
        let mut ids=g.contact_ids.clone();ids.sort();ids.dedup();
        out.insert(ConflictFinding{kind:"fixed_contact_gap",measurement_ids:vec![],contact_ids:ids});
    }
    for g in a.fixed_contact_target_checks.iter().filter(|q|q.residual_relaxed_disjoint){
        let mut ids=g.contact_ids.clone();ids.sort();ids.dedup();
        out.insert(ConflictFinding{kind:"fixed_contact_target",measurement_ids:vec![g.measurement_id.clone()],contact_ids:ids});
    }
    out
}
fn impact(a:&Audit,before:&graph::Report,after:&graph::Report)->EditImpact{
    use tolerance_drafton_bridge::exchange::FaceKey;
    let mut variables=BTreeSet::<String>::new();let mut contacts=BTreeSet::<String>::new();let mut faces=BTreeSet::<FaceKey>::new();
    let mut related=|g:&graph::Report|{
        let mut targets=BTreeSet::new();
        match a.category{
            "variable_bounds"=>{
                variables.insert(a.object_id.clone());
                for f in &g.face_inventory{if f.bound_variable_ids.contains(&a.object_id){
                    faces.insert(f.face.clone());contacts.extend(f.contact_ids.iter().cloned());
                }}
                for t in &g.targets{if t.links.iter().any(|l|l.variable_id==a.object_id){targets.insert(t.measurement_id.clone());}}
            }
            "contact_gap"=>{
                contacts.insert(a.object_id.clone());
                for f in &g.face_inventory{if f.contact_ids.contains(&a.object_id){faces.insert(f.face.clone());variables.extend(f.bound_variable_ids.iter().cloned());}}
                for t in &g.targets{if g.components.iter().any(|c|c.contact_ids.contains(&a.object_id)&&t.components.contains(&c.index)){
                    targets.insert(t.measurement_id.clone());
                }}
            }
            "measurement_limits"|"add_reviewed_target"|"remove_measurement"=>{
                if let Some(t)=g.targets.iter().find(|t|t.measurement_id==a.object_id){
                    targets.insert(t.measurement_id.clone());faces.insert(t.a.clone());faces.insert(t.b.clone());
                    variables.extend(t.links.iter().map(|l|l.variable_id.clone()));
                    if let Some(p)=&t.shortest_contact_path{contacts.extend(p.iter().map(|s|s.contact_id.clone()));}
                    for eq in &g.equivalent_measurement_limit_groups{
                        if eq.members.iter().any(|m|m.measurement_id==a.object_id){targets.extend(eq.members.iter().map(|m|m.measurement_id.clone()));}
                    }
                }
            }
            "replace_cases"=>{targets.extend(g.targets.iter().map(|t|t.measurement_id.clone()));
                variables.extend(g.face_inventory.iter().flat_map(|f|f.bound_variable_ids.iter().cloned()));}
            _=>{},
        }
        targets.into_iter().collect::<Vec<_>>()
    };
    let before_related_target_ids=related(before);let after_related_target_ids=related(after);drop(related);
    EditImpact{edit_category:a.category,object_id:a.object_id.clone(),before_related_target_ids,after_related_target_ids,
        affected_variable_ids:variables.into_iter().collect(),affected_contact_ids:contacts.into_iter().collect(),affected_faces:faces.into_iter().collect()}
}
pub fn apply(exchange:&Exchange,r:Request)->Result<Report,String>{
    if r.document_key!=exchange.document_key||r.model.assembly.document_key!=r.document_key||
        !present(&r.parent_revision_id)||!present(&r.revision_id)||r.parent_revision_id==r.revision_id||
        !present(&r.reviewer)||!present(&r.source)||r.edits.is_empty()||r.edits.len()>128{
        return Err("invalid reviewed scenario revision metadata".into())
    }
    let mut model=r.model;
    let before_structure=graph::analyze(exchange,&model)?;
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
    let after_structure=graph::analyze(exchange,&model)?;
    let before_findings=findings(&before_structure);let after_findings=findings(&after_structure);
    let structural_revision=StructuralRevision{
        before_conflict_findings:before_findings.iter().cloned().collect(),after_conflict_findings:after_findings.iter().cloned().collect(),
        added_finding_keys:after_findings.difference(&before_findings).cloned().collect(),
        removed_finding_keys:before_findings.difference(&after_findings).cloned().collect(),
        retained_finding_keys:after_findings.intersection(&before_findings).cloned().collect(),
        impacts:audits.iter().map(|a|impact(a,&before_structure,&after_structure)).collect(),
        requires_conflict_resolution_before_use:!after_findings.is_empty(),
        basis:"Before/after exact structural audit, not a solve. Finding keys track category and member identities, so membership edits may change a key without resolving the underlying problem. Related targets are structural candidates, not numerical impact or a proof of no impact. All old solver results remain invalidated.",
    };
    Ok(Report{document_key:r.document_key,parent_revision_id:r.parent_revision_id,revision_id:r.revision_id,
        reviewer:r.reviewer,source:r.source,audits,process_review_required_for_variables:process_review.into_iter().collect(),
        invalidate_old_solver_results:true,scenario:model,status:if structural_revision.requires_conflict_resolution_before_use{"reviewed_scenario_revision_prepared_scalar_conflicts_require_resolution_not_solved"}else{"reviewed_scenario_revision_prepared_not_solved"},structural_revision})
}
