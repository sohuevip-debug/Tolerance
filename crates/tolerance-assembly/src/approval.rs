//! Explicit engineering approval of a recomputed nominal path and catalog snapshot.
use crate::{catalog::{self,Catalog,Context},contact::TrimInput,proposal::{self,Target}};
use serde::{Deserialize,Serialize};
use tolerance_core::{analyze,Deviation,DimensionTerm,EvidenceSource,Stackup};
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Approval {
    pub document_key:String,
    pub catalog_id:String,
    pub catalog_revision:String,
    pub reviewer:String,
    pub direction:[f64;3],
    pub acceptance_limits_mm:[f64;2],
    pub edges:Vec<ApprovedEdge>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ApprovedEdge {
    pub from:FaceKey,pub to:FaceKey,
    pub nominal_mm:f64,
    pub confirmed:bool,
    pub lower_deviation_mm:f64,pub upper_deviation_mm:f64,
    pub origin:Origin,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Origin {
    Catalog {rule_id:String,source:String},
    Manual {source:String},
}
#[derive(Debug,Serialize)]
pub struct Trace {
    pub from:FaceKey,pub to:FaceKey,pub kind:&'static str,
    pub nominal_mm:f64,pub lower_deviation_mm:f64,pub upper_deviation_mm:f64,
    pub origin:Origin,
}
#[derive(Debug,Serialize)]
pub struct Report {
    pub document_key:String,pub catalog_id:String,pub catalog_revision:String,pub reviewer:String,
    pub nominal_mm:f64,pub worst_min_mm:f64,pub worst_max_mm:f64,
    pub acceptance_limits_mm:[f64;2],pub worst_case_pass:bool,
    pub edges:Vec<Trace>,pub status:&'static str,
}
pub fn evaluate(scene:&ValidatedScene,trim:&TrimInput,target:&Target,rules:&Catalog,ctx:&Context,a:&Approval)->Result<Report,String>{
    if a.document_key!=scene.document_key||a.catalog_id!=rules.catalog_id||a.catalog_revision!=rules.revision||
        a.reviewer.trim().is_empty()||a.direction!=target.direction{
        return Err("approval revision, direction or reviewer mismatch".into())
    }
    if a.edges.is_empty()||a.edges.len()>100_000{return Err("empty or oversized approval path".into())}
    let mut nodes=Vec::with_capacity(a.edges.len()+1);nodes.push(target.start.clone());
    for edge in &a.edges{
        if nodes.last()!=Some(&edge.from){return Err("disconnected approval path".into())}
        nodes.push(edge.to.clone());
    }
    let path=proposal::selected(scene,trim,target,&nodes)?;
    let suggestion=catalog::suggest(&path,rules,ctx)?;
    if a.edges.len()!=path.edges.len(){return Err("approval must cover every proposed edge".into())}
    let mut terms=Vec::new();let mut traces=Vec::new();
    for (i,((edge,s),approved)) in path.edges.iter().zip(&suggestion.edges).zip(&a.edges).enumerate(){
        if !approved.confirmed||approved.from!=edge.from||approved.to!=edge.to||
            approved.nominal_mm!=edge.nominal_mm{
            return Err(format!("stale or unconfirmed edge {i}"))
        }
        let deviation=Deviation{lower_mm:approved.lower_deviation_mm,upper_mm:approved.upper_deviation_mm};
        deviation.validate().map_err(|e|format!("{e:?}"))?;
        let origin=match &approved.origin{
            Origin::Catalog{rule_id,source}=>{
                if s.rule_id.as_ref()!=Some(rule_id)||s.source.as_ref()!=Some(source)||
                    s.lower_deviation_mm!=Some(deviation.lower_mm)||s.upper_deviation_mm!=Some(deviation.upper_mm){
                    return Err(format!("catalog snapshot differs on edge {i}"))
                }
                Origin::Catalog{rule_id:rule_id.clone(),source:source.clone()}
            }
            Origin::Manual{source}=>{
                if source.trim().is_empty(){return Err("manual deviation requires source".into())}
                Origin::Manual{source:source.clone()}
            }
        };
        // Source remains separately preserved in trace; user confirmation is not PMI.
        terms.push(DimensionTerm{id:format!("edge-{i}"),nominal_mm:edge.nominal_mm,sensitivity:1.,
            deviation,evidence:EvidenceSource::UserConfirmed,independent_normal_sigma_mm:None});
        traces.push(Trace{from:edge.from.clone(),to:edge.to.clone(),kind:edge.kind,nominal_mm:edge.nominal_mm,
            lower_deviation_mm:deviation.lower_mm,upper_deviation_mm:deviation.upper_mm,origin});
    }
    let limits=a.acceptance_limits_mm;
    let r=analyze(&Stackup{id:"approved-no-pmi".into(),terms,acceptance_limits_mm:Some((limits[0],limits[1]))}).map_err(|e|format!("{e:?}"))?;
    Ok(Report{document_key:a.document_key.clone(),catalog_id:a.catalog_id.clone(),catalog_revision:a.catalog_revision.clone(),
        reviewer:a.reviewer.clone(),nominal_mm:r.nominal_mm,worst_min_mm:r.worst_min_mm,worst_max_mm:r.worst_max_mm,
        acceptance_limits_mm:limits,worst_case_pass:r.worst_case_pass.ok_or("missing functional limits")?,edges:traces,
        status:"confirmed_interval_scenario_not_pmi_no_process_distribution_no_yield"})
}
