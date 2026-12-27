//! One revision-bound no-PMI recommendation workflow. No analysis is approved
//! merely because a relation or functional target was recommended by AI.
use crate::{catalog::{Catalog,Context},contact::{self,TrimInput,ContactPolicy},fit::CylinderTrimInput,functional_targets,model_draft,radial_draft,relation_network,semantic::{self,LinearRanker}};
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::ValidatedScene;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub document_key:String,pub network:relation_network::Policy,pub gap_policy:functional_targets::Policy,
    pub radial:radial_draft::Request,
    #[serde(default)]pub explicit_targets:Vec<model_draft::FunctionalTarget>,
}
pub fn build(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,request:Request,model:&LinearRanker,catalog:&Catalog,diameters:&radial_draft::DiameterCatalogs,ctx:&Context)->Result<Value,String>{
    if request.document_key!=scene.document_key||ctx.document_key!=scene.document_key||request.explicit_targets.len()>100{
        return Err("invalid automatic model revision or explicit target budget".into())
    }
    // A common rank report makes abstention and score policy identical across
    // the occurrence network, functional targets, axial paths and radial drafts.
    let contacts=contact::discover(scene,planes,ContactPolicy::default())?;
    let rank=semantic::rank(semantic::features_with_contacts(scene,cylinders,model.reference_length_mm,&contacts)?,model)?;
    let network=relation_network::build(scene,&rank,&request.network,model.reference_length_mm)?;
    let rigid=crate::rigid_draft::build(&scene.document_key,&network)?;
    let datums=crate::datum_draft::build(scene,&rank)?;
    let patterns=crate::hole_pattern::discover(scene,cylinders,&rank,&datums)?;
    let gaps=functional_targets::discover_with_contacts(scene,planes,&rank,&request.gap_policy,&contacts)?;
    let inferred:model_draft::Request=serde_json::from_value(gaps["draft_request"].clone()).map_err(|e|e.to_string())?;
    let mut targets=request.explicit_targets;
    let mut seen=BTreeSet::new();
    for t in &targets{if !seen.insert(t.id.clone()){return Err("duplicate explicit target ID".into())}}
    let mut omitted=0usize;let mut merged=0usize;
    for mut t in inferred.targets{
        if targets.len()==100{omitted+=1;continue}
        if targets.iter().any(|e|e.target.start==t.target.start&&e.target.end==t.target.end&&e.target.direction==t.target.direction){omitted+=1;continue}
        let base=format!("auto-{}",t.id);let mut id=base.clone();let mut i=0;
        while !seen.insert(id.clone()){i+=1;id=format!("{base}-{i}");}
        t.id=id;targets.push(t);merged+=1;
    }
    let axial=if targets.is_empty(){None}else{Some(model_draft::build_with_contacts(scene,&model_draft::Request{document_key:scene.document_key.clone(),targets},&rank,catalog,ctx,&contacts)?)};
    let radial=radial_draft::draft_ranked(scene,cylinders,&request.radial,&rank,diameters,ctx)?;
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"model_id":rank.model_id,
        "training_data_id":rank.training_data_id,"score_semantics":rank.score_semantics,"status":"automatic_recommendations_require_engineering_review",
        "network":network,"rigid_drafts":rigid,"datum_drafts":datums,"hole_patterns":patterns,"functional_gaps":gaps,"inferred_targets_merged":merged,"inferred_targets_omitted":omitted,
        "axial":axial,"radial":radial,"limitations":"No invented tolerances or functional limits, no automatic mate approval, no proven mechanical cycle or manufacturing yield"}))
}
