//! Rebuild native geometry features before accepting engineering labels.
//! No AI guess, unselected contact or solver outcome becomes a training label.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{parametric_semantic as ai,parametric_contact::Pair};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FeaturePolicy{
    pub reference_length_mm:f64,pub max_gap_mm:f64,pub max_opposition_error_rad:f64,
    pub target_cell_radius_mm:f64,pub max_depth:u8,pub max_pairs:usize,pub max_visits:usize,
    pub max_candidates_per_pair:usize,pub explicit_pair_scope:bool,
}
impl FeaturePolicy{
    fn from_request(r:&ai::Request)->Self{
        let c=&r.contact;
        Self{reference_length_mm:r.reference_length_mm,max_gap_mm:c.max_gap_mm,
            max_opposition_error_rad:c.max_opposition_error_rad,target_cell_radius_mm:c.target_cell_radius_mm,
            max_depth:c.max_depth,max_pairs:c.max_pairs,max_visits:c.max_visits,
            max_candidates_per_pair:c.max_candidates_per_pair,explicit_pair_scope:!c.pairs.is_empty()}
    }
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Decision{
    pub pair:Pair,pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub a_uv:[f64;2],pub b_uv:[f64;2],
    pub expected_a_point_mm:V,pub expected_b_point_mm:V,
    pub expected_a_normal:V,pub expected_b_normal:V,
    pub expected_features:[f64;ai::N],
    /// None is explicitly deferred, not a negative label.
    pub confirmed_role:Option<ai::Role>,
    pub engineering_evidence:String,
    /// Required if the bounded geometry evidence is incomplete or unresolved.
    pub incomplete_geometry_review_evidence:Option<String>,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Feedback{
    pub document_key:String,pub family_id:String,pub family_assignment_evidence:String,
    pub reviewer:String,pub source:String,pub decisions:Vec<Decision>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Audit{
    pub pair:Pair,pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub a_uv:[f64;2],pub b_uv:[f64;2],pub confirmed_role:Option<ai::Role>,
    pub engineering_evidence:String,pub incomplete_geometry_review_evidence:Option<String>,
    pub search_incomplete:bool,pub representative_boundary_or_unverified:bool,pub representative_resolved:bool,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Archive{
    pub schema:String,pub policy:FeaturePolicy,pub document_key:String,pub family_id:String,
    pub family_assignment_evidence:String,pub reviewer:String,pub source:String,
    pub search_incomplete:bool,pub omitted_pairs:usize,pub unreviewed_retained_pairs:usize,
    pub decisions:Vec<Audit>,pub labels:Vec<ai::Label>,
}
fn present(s:&str)->bool{!s.trim().is_empty()}
fn snapshot<const N:usize>(a:[f64;N],b:[f64;N],tol:f64)->bool{
    a.iter().zip(b).all(|(x,y)|x.is_finite()&&y.is_finite()&&(*x-y).abs()<=tol)
}
fn feature_snapshot(a:[f64;ai::N],b:[f64;ai::N])->bool{
    a.iter().zip(b).all(|(x,y)|x.is_finite()&&y.is_finite()&&(*x-y).abs()<=1e-12*x.abs().max(y.abs()).max(1.0))
}
fn canonical(p:&Pair)->(FaceKey,FaceKey){if p.a<=p.b{(p.a.clone(),p.b.clone())}else{(p.b.clone(),p.a.clone())}}
pub fn capture(exchange:&Exchange,request:&ai::Request,feedback:&Feedback)->Result<Archive,String>{
    if feedback.document_key!=exchange.document_key||!present(&feedback.family_id)||!present(&feedback.family_assignment_evidence)||
        !present(&feedback.reviewer)||!present(&feedback.source)||feedback.decisions.is_empty()||feedback.decisions.len()>4096{
        return Err("invalid semantic feedback provenance".into())
    }
    let batch=ai::features(exchange,request)?;
    capture_batch(request,feedback,&batch)
}
/// Shared archive capture for a freshly generated batch, not user-supplied features.
pub(crate) fn capture_batch(request:&ai::Request,feedback:&Feedback,batch:&ai::Batch)->Result<Archive,String>{
    if feedback.document_key!=batch.document_key||batch.schema!=ai::SCHEMA||batch.reference_length_mm!=request.reference_length_mm||
        !present(&feedback.family_id)||!present(&feedback.family_assignment_evidence)||!present(&feedback.reviewer)||!present(&feedback.source)||feedback.decisions.is_empty()||feedback.decisions.len()>4096{
        return Err("invalid semantic feedback batch or provenance".into())
    }
    let mut used=BTreeSet::new();let mut decisions=Vec::new();let mut labels=Vec::new();
    for d in &feedback.decisions{
        if !present(&d.engineering_evidence)||!used.insert(canonical(&d.pair)){return Err("duplicate or undocumented semantic decision".into())}
        let f=batch.rows.iter().find(|q|q.pair.a==d.pair.a&&q.pair.b==d.pair.b&&q.a_occt_tshape_id==d.a_occt_tshape_id&&
            q.b_occt_tshape_id==d.b_occt_tshape_id&&q.witness.a_center_uv==d.a_uv&&q.witness.b_center_uv==d.b_uv)
            .ok_or("feedback native pair or UV no longer matches feature search")?;
        let w=&f.witness;
        if !snapshot(w.a_point_mm,d.expected_a_point_mm,1e-8)||!snapshot(w.b_point_mm,d.expected_b_point_mm,1e-8)||
            !snapshot(w.a_normal,d.expected_a_normal,1e-10)||!snapshot(w.b_normal,d.expected_b_normal,1e-10)||
            !feature_snapshot(f.values,d.expected_features){
            return Err("semantic geometry or feature snapshot changed".into())
        }
        let boundary=w.a_boundary_or_unverified||w.b_boundary_or_unverified;
        if d.confirmed_role.is_some()&&(f.search_incomplete||boundary||!w.resolution_reached)&&
            !d.incomplete_geometry_review_evidence.as_deref().is_some_and(present){
            return Err("labeling incomplete geometry requires independently reviewed evidence".into())
        }
        if let Some(role)=d.confirmed_role{
            labels.push(ai::Label{family_id:feedback.family_id.clone(),document_key:feedback.document_key.clone(),
                pair:f.pair.clone(),values:f.values,role,engineering_evidence:format!(
                    "reviewer: {}; source: {}; role evidence: {}; incomplete review: {}",
                    feedback.reviewer,feedback.source,d.engineering_evidence,
                    d.incomplete_geometry_review_evidence.as_deref().unwrap_or("not supplied"))});
        }
        decisions.push(Audit{pair:f.pair.clone(),a_occt_tshape_id:f.a_occt_tshape_id,b_occt_tshape_id:f.b_occt_tshape_id,
            a_uv:w.a_center_uv,b_uv:w.b_center_uv,confirmed_role:d.confirmed_role,engineering_evidence:d.engineering_evidence.clone(),
            incomplete_geometry_review_evidence:d.incomplete_geometry_review_evidence.clone(),
            search_incomplete:f.search_incomplete,representative_boundary_or_unverified:boundary,representative_resolved:w.resolution_reached});
    }
    Ok(Archive{schema:ai::SCHEMA.into(),policy:FeaturePolicy::from_request(request),document_key:feedback.document_key.clone(),
        family_id:feedback.family_id.clone(),family_assignment_evidence:feedback.family_assignment_evidence.clone(),
        reviewer:feedback.reviewer.clone(),source:feedback.source.clone(),search_incomplete:batch.search_incomplete,
        omitted_pairs:batch.omitted_pairs,unreviewed_retained_pairs:batch.rows.len()-decisions.len(),decisions,labels})
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Merge{
    pub model_id:String,pub training_data_id:String,pub epochs:usize,pub learning_rate:f64,pub l2:f64,
    /// Explicit entire geometry/assembly families reserved for later evaluation.
    pub holdout_family_ids:Vec<String>,pub archives:Vec<Archive>,
}
#[derive(Debug,Serialize)]
pub struct Manifest{
    pub feature_policy:FeaturePolicy,pub train_documents:Vec<String>,pub holdout_documents:Vec<String>,
    pub train_families:Vec<String>,pub holdout_families:Vec<String>,pub train_role_counts:[usize;4],
    pub holdout_role_counts:[usize;4],pub deferred_decisions:usize,pub unreviewed_retained_pairs:usize,
    pub dataset:ai::Dataset,pub holdout_labels:Vec<ai::Label>,pub basis:&'static str,
}
pub fn merge(m:&Merge)->Result<Manifest,String>{
    if !present(&m.model_id)||!present(&m.training_data_id)||!(1..=2000).contains(&m.epochs)||
        !m.learning_rate.is_finite()||m.learning_rate<=0.0||m.learning_rate>1.0||!m.l2.is_finite()||
        !(0.0..=1.0).contains(&m.l2)||m.archives.is_empty()||m.archives.len()>4096{
        return Err("invalid semantic dataset merge policy".into())
    }
    let policy=m.archives[0].policy.clone();
    if !policy.reference_length_mm.is_finite()||policy.reference_length_mm<=0.0||
        !policy.max_gap_mm.is_finite()||policy.max_gap_mm<0.0||!policy.max_opposition_error_rad.is_finite()||
        !(0.0..=std::f64::consts::PI).contains(&policy.max_opposition_error_rad)||
        !policy.target_cell_radius_mm.is_finite()||policy.target_cell_radius_mm<=0.0||policy.max_depth>32||
        !(1..=4096).contains(&policy.max_pairs)||!(1..=1_000_000).contains(&policy.max_visits)||
        !(1..=256).contains(&policy.max_candidates_per_pair){return Err("invalid archive search policy".into())}
    let reserved:BTreeSet<_>=m.holdout_family_ids.iter().cloned().collect();
    if reserved.len()!=m.holdout_family_ids.len()||reserved.iter().any(|s|!present(s)){return Err("duplicate or empty holdout family".into())}
    let mut document_families=BTreeMap::new();let mut seen_pairs=BTreeSet::new();
    let mut train_docs=BTreeSet::new();let mut hold_docs=BTreeSet::new();let mut train_fam=BTreeSet::new();let mut hold_fam=BTreeSet::new();
    let mut train=Vec::new();let mut holdout=Vec::new();let mut train_counts=[0usize;4];let mut hold_counts=[0usize;4];
    let mut deferred=0usize;let mut unreviewed=0usize;
    for a in &m.archives{
        if a.schema!=ai::SCHEMA||a.policy!=policy||!present(&a.document_key)||!present(&a.family_id)||
            !present(&a.family_assignment_evidence)||!present(&a.reviewer)||!present(&a.source)||a.decisions.len()>4096||
            a.labels.len()>a.decisions.len(){return Err("incompatible semantic feedback archive".into())}
        if let Some(f)=document_families.insert(a.document_key.clone(),a.family_id.clone()){
            if f!=a.family_id{return Err("document assigned to conflicting assembly families".into())}
        }
        let mut confirmed=BTreeMap::new();
        for d in &a.decisions{
            let key=canonical(&d.pair);
            if !present(&d.engineering_evidence)||d.pair.a.occurrence_key==d.pair.b.occurrence_key||!seen_pairs.insert((a.document_key.clone(),key.clone())){
                return Err("duplicate archived pair decision, reconcile explicitly".into())
            }
            if let Some(role)=d.confirmed_role{
                if (d.search_incomplete||d.representative_boundary_or_unverified||!d.representative_resolved)&&
                    !d.incomplete_geometry_review_evidence.as_deref().is_some_and(present){return Err("missing archived geometry review evidence".into())}
                confirmed.insert(key,role);
            }else{deferred+=1;}
        }
        unreviewed=unreviewed.saturating_add(a.unreviewed_retained_pairs);
        let is_hold=reserved.contains(&a.family_id);
        for l in &a.labels{
            if l.document_key!=a.document_key||l.family_id!=a.family_id||!present(&l.engineering_evidence)||
                l.values.iter().any(|v|!v.is_finite()||*v<0.0)||
                confirmed.remove(&canonical(&l.pair))!=Some(l.role){return Err("archive label and audit mismatch".into())}
            let k=ai::ROLES.iter().position(|q|*q==l.role).ok_or("invalid role")?;
            if is_hold{hold_docs.insert(a.document_key.clone());hold_fam.insert(a.family_id.clone());hold_counts[k]+=1;holdout.push(l.clone());}
            else{train_docs.insert(a.document_key.clone());train_fam.insert(a.family_id.clone());train_counts[k]+=1;train.push(l.clone());}
            if train.len()+holdout.len()>100_000{return Err("merged semantic dataset row budget exceeded".into())}
        }
        if !confirmed.is_empty(){return Err("confirmed decision missing corresponding training label".into())}
    }
    if hold_fam!=reserved||train_counts.contains(&0)||train.len().saturating_mul(m.epochs)>2_000_000{
        return Err("missing holdout family labels, training role coverage or training budget".into())
    }
    Ok(Manifest{feature_policy:policy.clone(),train_documents:train_docs.into_iter().collect(),holdout_documents:hold_docs.into_iter().collect(),
        train_families:train_fam.into_iter().collect(),holdout_families:hold_fam.into_iter().collect(),train_role_counts:train_counts,
        holdout_role_counts:hold_counts,deferred_decisions:deferred,unreviewed_retained_pairs:unreviewed,
        dataset:ai::Dataset{schema:ai::SCHEMA.into(),model_id:m.model_id.clone(),training_data_id:m.training_data_id.clone(),
            reference_length_mm:policy.reference_length_mm,epochs:m.epochs,learning_rate:m.learning_rate,l2:m.l2,labels:train},
        holdout_labels:holdout,basis:"Explicit native feature review archives; separate complete declared families, no inferred negatives; archive provenance is not cryptographic authenticity, and no training or evaluation is run."})
}
