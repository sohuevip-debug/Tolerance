//! Deterministic supervised baseline for candidate ranking. No pretrained model.
//! Explicit assembly-family holdout prevents obvious revision leakage; the
//! caller must curate family identifiers and engineering labels.
use crate::semantic::{FeatureBatch,LinearRanker,FEATURE_NAMES,FEATURE_SCHEMA};
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dataset {
    pub dataset_id:String,
    pub model_id:String,
    pub reference_length_mm:f64,
    pub train:Vec<LabeledAssembly>,
    pub test:Vec<LabeledAssembly>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LabeledAssembly {
    pub family_id:String,
    pub label_source:String,
    pub batch:FeatureBatch,
    /// Exactly one engineering label per row in the serialized feature batch.
    pub labels:Vec<bool>,
}
#[derive(Debug,Serialize)]
pub struct Metrics {
    pub true_positive:usize,pub false_positive:usize,
    pub true_negative:usize,pub false_negative:usize,
    pub precision:Option<f64>,pub recall:Option<f64>,pub f1:Option<f64>,
}
#[derive(Debug,Serialize)]
pub struct TrainingReport {
    pub model:LinearRanker,
    pub training_rows:usize,
    pub held_out_rows:usize,
    pub training_families:usize,
    pub held_out_families:usize,
    pub held_out:Metrics,
    pub status:&'static str,
}
fn load_rows<'a>(groups:&'a [LabeledAssembly],scale:f64,docs:&mut BTreeSet<&'a str>,
    families:&mut BTreeSet<&'a str>)->Result<Vec<([f64;8],bool)>,String>{
    let mut rows=Vec::new();
    for g in groups{
        let b=&g.batch;
        if g.family_id.trim().is_empty()||g.label_source.trim().is_empty()||b.document_key.trim().is_empty()||
            !docs.insert(b.document_key.as_str())||b.feature_schema!=FEATURE_SCHEMA||
            b.feature_names.iter().map(String::as_str).ne(FEATURE_NAMES)||
            b.reference_length_mm!=scale||b.rows.is_empty()||b.rows.len()!=g.labels.len(){
            return Err("invalid labeled assembly metadata, schema, duplicate document or label count".into())
        }
        families.insert(g.family_id.as_str());
        let mut pairs=BTreeSet::new();
        for (r,&label) in b.rows.iter().zip(&g.labels){
            let v=r.values;
            let kind_valid=match r.relation_kind.as_str(){
                "finite_planar_contact"=>v[0]==1.&&v[1]==0.&&v[2]>0.&&v[3]==0.&&v[5]==0.,
                "finite_cylindrical_fit_hole_then_shaft"=>v[0]==0.&&v[1]==1.&&v[2]==0.&&v[3]>0.,
                _=>false,
            };
            let pair=if r.a<r.b{(&r.a,&r.b)}else{(&r.b,&r.a)};
            if !kind_valid||r.a.occurrence_key.trim().is_empty()||r.b.occurrence_key.trim().is_empty()||
                r.a.occurrence_key==r.b.occurrence_key||!pairs.insert(pair)||
                v[4]<0.||v[6]<0.||v[7]!=1.||!v.iter().all(|x|x.is_finite()&&x.abs()<=1e12){
                return Err("invalid or duplicate labeled relation feature".into())
            }
            if rows.len()>=100_000{return Err("training row budget exceeded".into())}
            rows.push((v,label));
        }
    }
    if !rows.iter().any(|r|r.1)||!rows.iter().any(|r|!r.1){
        return Err("both classes required in each split".into())
    }
    Ok(rows)
}
fn sigmoid(x:f64)->f64{if x>=0.{1./(1.+(-x).exp())}else{let e=x.exp();e/(1.+e)}}
fn ratio(n:usize,d:usize)->Option<f64>{(d>0).then(||n as f64/d as f64)}
pub fn train(data:&Dataset)->Result<TrainingReport,String>{
    if data.dataset_id.trim().is_empty()||data.model_id.trim().is_empty()||
        !data.reference_length_mm.is_finite()||data.reference_length_mm<=0.||
        !(data.reference_length_mm*data.reference_length_mm).is_finite(){
        return Err("invalid training metadata".into())
    }
    let mut docs=BTreeSet::new();let mut tf=BTreeSet::new();let mut hf=BTreeSet::new();
    let train=load_rows(&data.train,data.reference_length_mm,&mut docs,&mut tf)?;
    let test=load_rows(&data.test,data.reference_length_mm,&mut docs,&mut hf)?;
    if !tf.is_disjoint(&hf){return Err("assembly-family leakage across splits".into())}
    // Train-only max magnitude scaling, converted back to the inference contract.
    let mut scale=[1.0_f64;8];
    for (v,_) in &train{for j in 0..8{scale[j]=scale[j].max(v[j].abs())}}
    let mut w=[0.;8];let mut b=0.;
    let n=train.len() as f64;
    // Fixed algorithm/hyperparameters reproducible independently of test data.
    for _ in 0..300{
        let mut grad=[0.;8];let mut bias=0.;
        for (v,y) in &train{
            let z=b+(0..8).map(|j|w[j]*v[j]/scale[j]).sum::<f64>();
            let delta=sigmoid(z)-if *y{1.}else{0.};
            bias+=delta;
            for j in 0..8{grad[j]+=delta*v[j]/scale[j]}
        }
        for j in 0..8{w[j]-=0.2*(grad[j]/n+0.001*w[j]);}
        b-=0.2*bias/n;
    }
    for j in 0..8{w[j]/=scale[j]}
    if !w.iter().all(|x|x.is_finite())||!b.is_finite(){return Err("training overflow".into())}
    let model=LinearRanker{feature_schema:FEATURE_SCHEMA.into(),model_id:data.model_id.clone(),
        training_data_id:data.dataset_id.clone(),reference_length_mm:data.reference_length_mm,
        weights:w,intercept:b,abstain_below_score:0.};
    let (mut tp,mut fp,mut tn,mut fn_)=(0,0,0,0);
    for (v,y) in &test{
        let z=b+v.iter().zip(w).map(|(x,q)|x*q).sum::<f64>();
        match(z>=0.,*y){(true,true)=>tp+=1,(true,false)=>fp+=1,(false,false)=>tn+=1,(false,true)=>fn_+=1}
    }
    Ok(TrainingReport{model,training_rows:train.len(),held_out_rows:test.len(),training_families:tf.len(),held_out_families:hf.len(),
        held_out:Metrics{true_positive:tp,false_positive:fp,true_negative:tn,false_negative:fn_,
            precision:ratio(tp,tp+fp),recall:ratio(tp,tp+fn_),f1:ratio(2*tp,2*tp+fp+fn_)},
        status:"supervised_baseline_uncalibrated_candidate_ranking_not_geometry_recall"})
}
#[cfg(test)]
mod tests{
    use super::*;
    use crate::semantic::{FeatureRow,rank};
    use tolerance_drafton_bridge::exchange::FaceKey;
    fn group(doc:&str,family:&str)->LabeledAssembly{
        let row=|id,values,kind:&str|FeatureRow{a:FaceKey{occurrence_key:"A".into(),geometry_id:1,topology_id:id},
            b:FaceKey{occurrence_key:"B".into(),geometry_id:2,topology_id:id},
            relation_kind:kind.into(),values};
        LabeledAssembly{family_id:family.into(),label_source:"synthetic".into(),batch:FeatureBatch{document_key:doc.into(),
            feature_schema:FEATURE_SCHEMA.into(),feature_names:FEATURE_NAMES.map(str::to_owned),reference_length_mm:10.,
            rows:vec![row(1,[1.,0.,1.,0.,0.,0.,0.,1.],"finite_planar_contact"),
            row(2,[0.,1.,0.,1.,0.,0.,0.,1.],"finite_cylindrical_fit_hole_then_shaft")]},labels:vec![true,false]}
    }
    fn data()->Dataset{Dataset{dataset_id:"synthetic".into(),model_id:"test".into(),reference_length_mm:10.,
        train:vec![group("train-doc","family-a")],test:vec![group("test-doc","family-b")]}}
    #[test]fn train_and_infer_reproducibly(){
        let d=data();let r=train(&d).unwrap();let again=train(&d).unwrap();
        assert_eq!(r.model.weights,again.model.weights);assert_eq!(r.held_out.f1,Some(1.));
        let ranked=rank(group("test-doc","family-b").batch,&r.model).unwrap();
        assert!(!ranked.candidates[0].abstained);assert!(ranked.candidates[1].abstained);
    }
    #[test]fn reject_document_and_family_leakage(){
        let mut d=data();d.test[0].family_id="family-a".into();assert!(train(&d).is_err());
        d.test[0].family_id="family-b".into();d.test[0].batch.document_key="train-doc".into();assert!(train(&d).is_err());
    }
    #[test]fn reject_invalid_labels_and_features(){
        let mut d=data();d.test[0].labels.pop();assert!(train(&d).is_err());
        let mut d=data();d.test[0].batch.rows[0].values[2]=-1.;assert!(train(&d).is_err());
    }
}
