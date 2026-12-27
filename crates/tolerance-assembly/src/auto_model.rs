//! One revision-bound no-PMI recommendation workflow. No analysis is approved
//! merely because a relation or functional target was recommended by AI.
use crate::{catalog::{Catalog,Context},contact::{self,TrimInput,ContactPolicy},fit::{self,CylinderTrimInput,FitPolicy},functional_targets,model_draft,radial_draft,relation_network,semantic::{self,LinearRanker}};
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,ValidatedScene};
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
    let fits=fit::discover(scene,cylinders,FitPolicy::default())?;
    let rank=semantic::rank(semantic::features_with_relations(scene,model.reference_length_mm,&contacts,&fits)?,model)?;
    let network=relation_network::build(scene,&rank,&request.network,model.reference_length_mm)?;
    let rigid=crate::rigid_draft::build(&scene.document_key,&network)?;
    let datums=crate::datum_draft::build(scene,&rank)?;
    let patterns=crate::hole_pattern::discover(scene,cylinders,&rank,&datums)?;
    let gaps=functional_targets::discover_with_contacts(scene,planes,&rank,&request.gap_policy,&contacts)?;
    let inferred:model_draft::Request=serde_json::from_value(gaps["draft_request"].clone()).map_err(|e|e.to_string())?;
    let mut targets=request.explicit_targets;
    let mut seen=BTreeSet::new();
    let mut identities=BTreeMap::new();
    let mut duplicate_explicit=Vec::new();
    for t in &targets{
        if !seen.insert(t.id.clone()){return Err("duplicate explicit target ID".into())}
        // Use the existing shared-variable exact axis and endpoint convention.
        // Explicit requests are never removed (they can have distinct limits
        // or intent); only inferred, unconfirmed duplicates are suppressed.
        if let Ok((key,_,sign))=crate::shared_stackup::canonical(&t.target.start,&t.target.end,t.target.direction){
            if let Some((first,first_sign))=identities.get(&key){
                duplicate_explicit.push(json!({"target_id":t.id,"other_target_id":first,"relative_sign":sign* *first_sign}));
            }else{identities.insert(key,(t.id.clone(),sign));}
        }
    }
    let mut omitted=0usize;let mut merged=0usize;let mut omissions=Vec::new();
    for mut t in inferred.targets{
        let (key,_,sign)=crate::shared_stackup::canonical(&t.target.start,&t.target.end,t.target.direction)?;
        if let Some((id,other_sign))=identities.get(&key){
            omitted+=1;omissions.push(json!({"inferred_target_id":t.id,"reason":"same_exact_endpoint_axis_identity",
                "retained_target_id":id,"relative_sign":sign* *other_sign}));continue
        }
        if targets.len()==100{omitted+=1;omissions.push(json!({"inferred_target_id":t.id,"reason":"target_budget"}));continue}
        let base=format!("auto-{}",t.id);let mut id=base.clone();let mut i=0;
        while !seen.insert(id.clone()){i+=1;id=format!("{base}-{i}");}
        identities.insert(key,(id.clone(),sign));
        t.id=id;targets.push(t);merged+=1;
    }
    let axial=if targets.is_empty(){None}else{Some(model_draft::build_with_contacts(scene,&model_draft::Request{document_key:scene.document_key.clone(),targets},&rank,catalog,ctx,&contacts)?)};
    let radial=radial_draft::draft_with_fits(scene,cylinders,&request.radial,&rank,diameters,ctx,&fits)?;
    // These counts cover exported analytic faces only. The native exporter
    // may omit unrepresentable faces or whole occurrences; no total model
    // denominator is inferred from complete_topology or from display meshes.
    let planar:BTreeSet<_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|&p.face).collect();
    let cylindrical:BTreeSet<_>=cylinders.cylinders.iter().filter(|p|p.exact_full_band).map(|p|&p.face).collect();
    let mut counts=BTreeMap::<&str,[usize;4]>::new();
    for f in &scene.faces{
        let row=counts.entry(f.key.occurrence_key.as_str()).or_default();
        match &f.surface{
            AnalyticSurface::Plane(_)=>{row[0]+=1;if planar.contains(&f.key){row[1]+=1}},
            AnalyticSurface::Cylinder(_)=>{row[2]+=1;if cylindrical.contains(&f.key){row[3]+=1}},
        }
    }
    let coverage:Vec<_>=counts.into_iter().map(|(key,[np,tp,nc,tc])|json!({"occurrence_key":key,"exported_plane_faces":np,
        "eligible_planar_trim_faces":tp,"exported_cylinder_faces":nc,"eligible_full_band_faces":tc})).collect();
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"model_id":rank.model_id,
        "training_data_id":rank.training_data_id,"score_semantics":rank.score_semantics,"status":"automatic_recommendations_require_engineering_review",
        "analytic_coverage":{"scope":"exported_validated_analytic_faces_only","full_native_face_count":null,"complete_native_assembly_coverage":null,"occurrences":coverage,"source_diagnostics":scene.diagnostics,"planar_pair_checks":contacts.checked_pairs,"cylindrical_pair_checks":fits.checked_pairs,"planar_candidates":contacts.candidates.len(),"cylindrical_candidates":fits.candidates.len()},
        "network":network,"rigid_drafts":rigid,"datum_drafts":datums,"hole_patterns":patterns,"functional_gaps":gaps,"inferred_targets_merged":merged,"inferred_targets_omitted":omitted,"inferred_target_omissions":omissions,"duplicate_explicit_target_identities":duplicate_explicit,
        "axial":axial,"radial":radial,"limitations":"No invented tolerances or functional limits, no automatic mate approval, no proven mechanical cycle or manufacturing yield"}))
}
