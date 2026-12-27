//! Model-ready geometric relation features and optional linear ranker.
//! Coefficients must come from an explicitly supplied model. There are no
//! pretrained manufacturing weights or calibrated confidence claims here.
//! No output can create a confirmed mate or assign a tolerance.
use crate::{contact::{self,ContactPolicy,TrimInput},fit::{self,FitPolicy,CylinderTrimInput}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};
pub const FEATURE_SCHEMA:&str="tolerance.relation_features.v1";
pub const FEATURE_NAMES:[&str;8]=["planar","cylindrical","relative_overlap_area","relative_axial_overlap","relative_absolute_offset","relative_signed_radial_clearance","relative_combined_geometric_error","distinct_occurrences"];
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FeatureRow{
    pub a:FaceKey,pub b:FaceKey,pub relation_kind:String,
    pub values:[f64;8],
}
#[derive(Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FeatureBatch{
    pub document_key:String,pub feature_schema:String,pub feature_names:[String;8],
    pub reference_length_mm:f64,pub rows:Vec<FeatureRow>,
}
#[derive(Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinearRanker{
    pub feature_schema:String,
    pub model_id:String,
    pub training_data_id:String,
    pub reference_length_mm:f64,
    pub weights:[f64;8],
    pub intercept:f64,
    /// Raw score cutoff picked by model owner; not calibrated probability.
    pub abstain_below_score:f64,
}
#[derive(Debug,Serialize)]
pub struct RankedRelation{
    pub candidate:FeatureRow,pub raw_score:f64,
    pub abstained:bool,pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct RankReport{
    pub document_key:String,pub model_id:String,pub training_data_id:String,
    pub score_semantics:&'static str,pub candidates:Vec<RankedRelation>,
}
/// Shared schema gate for exported features, imported training rows and
/// inference. A valid shape does not authenticate a caller-provided label.
pub(crate) fn validate_row(row:&FeatureRow)->Result<(),String>{
    let v=row.values;
    let kind_valid=match row.relation_kind.as_str(){
        "finite_planar_contact"=>v[0]==1.&&v[1]==0.&&v[2]>0.&&v[3]==0.&&v[5]==0.,
        "finite_cylindrical_fit_hole_then_shaft"=>v[0]==0.&&v[1]==1.&&v[2]==0.&&v[3]>0.,
        _=>false,
    };
    if !kind_valid||row.a.occurrence_key.trim().is_empty()||row.b.occurrence_key.trim().is_empty()||
        row.a.occurrence_key==row.b.occurrence_key||v[4]<0.||v[6]<0.||v[7]!=1.||
        !v.iter().all(|x|x.is_finite()&&x.abs()<=1e12){
        return Err("invalid analytic relation feature".into())
    }
    Ok(())
}
pub(crate) fn validate_batch(batch:&FeatureBatch)->Result<(),String>{
    if batch.document_key.trim().is_empty()||batch.feature_schema!=FEATURE_SCHEMA||
        batch.feature_names.iter().map(String::as_str).ne(FEATURE_NAMES)||
        !batch.reference_length_mm.is_finite()||batch.reference_length_mm<=0.||
        !(batch.reference_length_mm*batch.reference_length_mm).is_finite()||batch.rows.len()>200_000{
        return Err("invalid analytic feature batch metadata or budget".into())
    }
    let mut pairs=BTreeSet::new();
    for row in &batch.rows{
        validate_row(row)?;
        let pair=((&row.a).min(&row.b),(&row.a).max(&row.b));
        if !pairs.insert(pair){return Err("duplicate analytic relation feature pair".into())}
    }
    Ok(())
}
pub fn features(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,reference_length_mm:f64)->Result<FeatureBatch,String>{
    let p=contact::discover(scene,planes,ContactPolicy::default())?;
    features_with_contacts(scene,cylinders,reference_length_mm,&p)
}
pub(crate) fn features_with_contacts(scene:&ValidatedScene,cylinders:&CylinderTrimInput,reference_length_mm:f64,p:&contact::ContactReport)->Result<FeatureBatch,String>{
    let c=fit::discover(scene,cylinders,FitPolicy::default())?;
    features_with_relations(scene,reference_length_mm,p,&c)
}
pub(crate) fn features_with_relations(scene:&ValidatedScene,reference_length_mm:f64,p:&contact::ContactReport,c:&fit::FitReport)->Result<FeatureBatch,String>{
    if !reference_length_mm.is_finite()||reference_length_mm<=0.||!(reference_length_mm*reference_length_mm).is_finite(){
        return Err("invalid feature reference length".into())
    }
    let l=reference_length_mm;
    if p.truncated||c.truncated{return Err("incomplete relation search cannot generate complete feature batch".into())}
    let errors:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f.geometric_error_mm)).collect();
    let error=|a:&FaceKey,b:&FaceKey|->Result<f64,String>{
        Ok((errors.get(a).ok_or("missing face")?+errors.get(b).ok_or("missing face")?)/l)
    };
    let mut rows=Vec::new();
    for x in &p.candidates{
        let v=[1.,0.,x.projected_overlap_mm2/l/l,0.,x.max_absolute_separation_mm/l,0.,error(&x.a,&x.b)?,1.];
        rows.push(FeatureRow{a:x.a.clone(),b:x.b.clone(),relation_kind:"finite_planar_contact".into(),values:v})
    }
    for x in &c.candidates{
        let v=[0.,1.,0.,x.axial_overlap_mm/l,x.maximum_axis_offset_mm/l,x.nominal_radial_clearance_mm/l,error(&x.hole,&x.shaft)?,1.];
        rows.push(FeatureRow{a:x.hole.clone(),b:x.shaft.clone(),relation_kind:"finite_cylindrical_fit_hole_then_shaft".into(),values:v})
    }
    if rows.iter().any(|r|r.values.iter().any(|v|!v.is_finite())){return Err("feature arithmetic overflow".into())}
    rows.sort_by(|a,b|a.relation_kind.cmp(&b.relation_kind).then(a.a.cmp(&b.a)).then(a.b.cmp(&b.b)));
    let batch=FeatureBatch{document_key:scene.document_key.clone(),feature_schema:FEATURE_SCHEMA.into(),feature_names:FEATURE_NAMES.map(str::to_owned),reference_length_mm,rows};
    validate_batch(&batch)?;
    Ok(batch)
}
pub fn rank(batch:FeatureBatch,model:&LinearRanker)->Result<RankReport,String>{
    validate_batch(&batch)?;
    if model.feature_schema!=FEATURE_SCHEMA||model.reference_length_mm!=batch.reference_length_mm||
        model.model_id.trim().is_empty()||model.training_data_id.trim().is_empty()||
        !model.weights.iter().all(|v|v.is_finite())||!model.intercept.is_finite()||!model.abstain_below_score.is_finite(){
        return Err("incompatible or invalid semantic model".into())
    }
    let mut candidates=Vec::with_capacity(batch.rows.len());
    for row in batch.rows{
        let score=model.intercept+row.values.iter().zip(model.weights).map(|(a,b)|a*b).sum::<f64>();
        if !score.is_finite(){return Err("nonfinite semantic score".into())}
        candidates.push(RankedRelation{candidate:row,raw_score:score,abstained:score<model.abstain_below_score,requires_engineering_confirmation:true})
    }
    candidates.sort_by(|a,b|b.raw_score.total_cmp(&a.raw_score).then(a.candidate.relation_kind.cmp(&b.candidate.relation_kind)).then(a.candidate.a.cmp(&b.candidate.a)).then(a.candidate.b.cmp(&b.candidate.b)));
    Ok(RankReport{document_key:batch.document_key,model_id:model.model_id.clone(),training_data_id:model.training_data_id.clone(),
        score_semantics:"uncalibrated_linear_relevance_not_probability_or_design_intent",candidates})
}
