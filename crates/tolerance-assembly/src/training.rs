//! Deterministic supervised baseline for candidate ranking. No pretrained model.
//! Explicit assembly-family holdout prevents obvious revision leakage; the
//! caller must curate family identifiers and engineering labels.
use crate::semantic::{self,FeatureBatch,LinearRanker,FEATURE_SCHEMA};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use crate::{contact::TrimInput,fit::CylinderTrimInput};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,Exchange,FaceKey};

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
    pub held_out_by_relation:BTreeMap<String,Metrics>,
    pub held_out_by_family:BTreeMap<String,Metrics>,
    pub relation_label_coverage:Vec<RelationCoverage>,
    #[serde(skip_serializing_if="Option::is_none")]
    pub reviewed_data:Option<Vec<ReviewedAudit>>,
    pub status:&'static str,
}
fn load_rows<'a>(groups:&'a [LabeledAssembly],scale:f64,docs:&mut BTreeSet<&'a str>,
    families:&mut BTreeSet<&'a str>)->Result<Vec<([f64;8],bool)>,String>{
    let mut rows=Vec::new();
    for g in groups{
        let b=&g.batch;
        if g.family_id.trim().is_empty()||g.label_source.trim().is_empty()||b.document_key.trim().is_empty()||
            !docs.insert(b.document_key.as_str())||
            b.reference_length_mm!=scale||b.rows.is_empty()||b.rows.len()!=g.labels.len(){
            return Err("invalid labeled assembly metadata, schema, duplicate document or label count".into())
        }
        semantic::validate_batch(b)?;
        families.insert(g.family_id.as_str());
        for (r,&label) in b.rows.iter().zip(&g.labels){
            let v=r.values;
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
#[derive(Default)]
struct Counts{tp:usize,fp:usize,tn:usize,fn_:usize}
impl Counts{
    fn add(&mut self,predicted:bool,actual:bool){
        match(predicted,actual){(true,true)=>self.tp+=1,(true,false)=>self.fp+=1,(false,false)=>self.tn+=1,(false,true)=>self.fn_+=1}
    }
    fn metrics(self)->Metrics{
        let Self{tp,fp,tn,fn_}=self;
        Metrics{true_positive:tp,false_positive:fp,true_negative:tn,false_negative:fn_,
            precision:ratio(tp,tp+fp),recall:ratio(tp,tp+fn_),f1:ratio(2*tp,2*tp+fp+fn_)}
    }
}
#[derive(Debug,Serialize)]
pub struct RelationCoverage{
    pub relation_kind:String,pub training_positive:usize,pub training_negative:usize,
    pub held_out_positive:usize,pub held_out_negative:usize,pub both_training_classes_present:bool,
    pub both_held_out_classes_present:bool,
}
fn label_counts(groups:&[LabeledAssembly],kind:&str)->[usize;2]{
    let mut n=[0;2];
    for group in groups{for (row,&label) in group.batch.rows.iter().zip(&group.labels){
        if row.relation_kind==kind{n[if label{1}else{0}]+=1;}
    }}
    n
}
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
    let mut all=Counts::default();
    let mut by_relation=BTreeMap::<String,Counts>::new();
    let mut by_family=BTreeMap::<String,Counts>::new();
    for group in &data.test{
        for (row,&y) in group.batch.rows.iter().zip(&group.labels){
            let z=b+row.values.iter().zip(w).map(|(x,q)|x*q).sum::<f64>();
            if !z.is_finite(){return Err("held-out ranking arithmetic overflow".into())}
            let predicted=z>=model.abstain_below_score;
            all.add(predicted,y);
            by_relation.entry(row.relation_kind.clone()).or_default().add(predicted,y);
            by_family.entry(group.family_id.clone()).or_default().add(predicted,y);
        }
    }
    let relation_label_coverage=["finite_planar_contact","finite_cylindrical_fit_hole_then_shaft"].into_iter().map(|kind|{
        let [tn,tp]=label_counts(&data.train,kind);let [hn,hp]=label_counts(&data.test,kind);
        RelationCoverage{relation_kind:kind.into(),training_positive:tp,training_negative:tn,
            held_out_positive:hp,held_out_negative:hn,both_training_classes_present:tp>0&&tn>0,both_held_out_classes_present:hp>0&&hn>0}
    }).collect();
    Ok(TrainingReport{model,training_rows:train.len(),held_out_rows:test.len(),training_families:tf.len(),held_out_families:hf.len(),
        held_out:all.metrics(),held_out_by_relation:by_relation.into_iter().map(|(k,v)|(k,v.metrics())).collect(),
        held_out_by_family:by_family.into_iter().map(|(k,v)|(k,v.metrics())).collect(),relation_label_coverage,
        reviewed_data:None,status:"supervised_baseline_uncalibrated_candidate_ranking_not_geometry_recall"})
}
/// Optional strict input to the existing semantic training command. Unlike
/// legacy positional feature batches, every decision is matched against a
/// freshly generated exact analytic candidate in its original revision.
pub const REVIEWED_SCHEMA:&str="tolerance.analytic_reviewed_training.v1";
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReviewedDataset{
    pub schema:String,pub dataset_id:String,pub model_id:String,pub reference_length_mm:f64,
    pub train:Vec<ReviewedAssembly>,pub test:Vec<ReviewedAssembly>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReviewedAssembly{
    pub document_key:String,pub family_id:String,pub family_assignment_evidence:String,pub reviewer:String,pub source:String,
    pub exchange:Exchange,pub planar_trim:TrimInput,pub cylinder_trim:CylinderTrimInput,
    pub decisions:Vec<ReviewedDecision>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReviewedDecision{
    pub a:FaceKey,pub b:FaceKey,pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub relation_kind:String,pub expected_features:[f64;8],
    /// None is deferred. Missing decisions are also unlabeled, not negatives.
    pub confirmed_relation:Option<bool>,pub engineering_evidence:String,
}
#[derive(Debug,Serialize)]
pub struct ReviewedAudit{
    pub split:&'static str,pub document_key:String,pub family_id:String,pub family_assignment_evidence:String,
    pub reviewer:String,pub source:String,pub geometry_candidate_count:usize,pub confirmed_positive:usize,
    pub confirmed_negative:usize,pub deferred:usize,pub unlabeled:usize,
}
fn rebuild_reviewed(group:&ReviewedAssembly,scale:f64,split:&'static str)->Result<(LabeledAssembly,ReviewedAudit),String>{
    if group.document_key!=group.exchange.document_key||[&group.family_id,&group.family_assignment_evidence,&group.reviewer,&group.source].iter().any(|s|s.trim().is_empty())||
        group.decisions.is_empty()||group.decisions.len()>100_000{return Err("invalid reviewed training provenance or decision budget".into())}
    let scene=group.exchange.validate().map_err(|e|format!("invalid native exchange: {e:?}"))?;
    let batch=semantic::features(&scene,&group.planar_trim,&group.cylinder_trim,scale)?;
    let witnesses:BTreeMap<_,_>=scene.faces.iter().map(|f|{
        let w=match &f.surface{AnalyticSurface::Plane(p)=>&p.witness,AnalyticSurface::Cylinder(c)=>&c.witness};
        (&f.key,w.occt_tshape_id)
    }).collect();
    let mut decisions=BTreeMap::new();
    for d in &group.decisions{
        if d.engineering_evidence.trim().is_empty()||decisions.insert((d.a.clone(),d.b.clone()),d).is_some(){
            return Err("duplicate reviewed pair or missing engineering evidence".into())
        }
    }
    let mut rows=Vec::new();let mut labels=Vec::new();let mut deferred=0usize;let mut unlabeled=0usize;
    let geometry_candidate_count=batch.rows.len();
    for row in batch.rows{
        let Some(d)=decisions.remove(&(row.a.clone(),row.b.clone()))else{unlabeled+=1;continue};
        if d.relation_kind!=row.relation_kind||d.expected_features!=row.values||
            witnesses.get(&row.a).copied().flatten()!=Some(d.a_occt_tshape_id)||
            witnesses.get(&row.b).copied().flatten()!=Some(d.b_occt_tshape_id){
            return Err("reviewed relation identity, native face or feature snapshot mismatch".into())
        }
        if let Some(label)=d.confirmed_relation{rows.push(row);labels.push(label);}else{deferred+=1;}
    }
    if !decisions.is_empty(){return Err("reviewed relation no longer exists in current native candidate set".into())}
    if rows.is_empty(){return Err("reviewed assembly has no confirmed labels".into())}
    let positive=labels.iter().filter(|&&y|y).count();
    let audit=ReviewedAudit{split,document_key:scene.document_key.clone(),family_id:group.family_id.clone(),
        family_assignment_evidence:group.family_assignment_evidence.clone(),reviewer:group.reviewer.clone(),source:group.source.clone(),
        geometry_candidate_count,confirmed_positive:positive,confirmed_negative:labels.len()-positive,deferred,unlabeled};
    let labeled=LabeledAssembly{family_id:group.family_id.clone(),label_source:group.source.clone(),
        batch:FeatureBatch{document_key:batch.document_key,feature_schema:batch.feature_schema,feature_names:batch.feature_names,
            reference_length_mm:batch.reference_length_mm,rows},labels};
    Ok((labeled,audit))
}
pub fn train_reviewed(input:&ReviewedDataset)->Result<TrainingReport,String>{
    if input.schema!=REVIEWED_SCHEMA||input.train.is_empty()||input.test.is_empty()||
        input.train.len().saturating_add(input.test.len())>256{
        return Err("invalid reviewed dataset schema or assembly budget".into())
    }
    let mut docs=BTreeSet::new();let train_families:BTreeSet<_>=input.train.iter().map(|g|&g.family_id).collect();
    if input.test.iter().any(|g|train_families.contains(&g.family_id))||input.train.iter().chain(&input.test).any(|g|!docs.insert(&g.document_key)){
        return Err("reviewed dataset document or assembly-family leakage".into())
    }
    let mut audit=Vec::new();let mut train_rows=Vec::new();let mut test_rows=Vec::new();
    for (split,groups,out) in [("train",&input.train,&mut train_rows),("held_out",&input.test,&mut test_rows)]{
        let mut count=0usize;
        for group in groups{
            let (labeled,record)=rebuild_reviewed(group,input.reference_length_mm,split)?;
            count+=labeled.labels.len();if count>100_000{return Err("reviewed split label budget exceeded".into())}
            out.push(labeled);audit.push(record);
        }
    }
    let mut report=train(&Dataset{dataset_id:input.dataset_id.clone(),model_id:input.model_id.clone(),
        reference_length_mm:input.reference_length_mm,train:train_rows,test:test_rows})?;
    report.reviewed_data=Some(audit);
    Ok(report)
}
#[cfg(test)]
mod tests{
    use super::*;
    use crate::semantic::{FeatureRow,rank,FEATURE_NAMES};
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
