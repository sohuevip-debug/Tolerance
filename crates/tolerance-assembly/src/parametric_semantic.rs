//! Trainable pair-level engineering semantic hypotheses over native parametric
//! B-Rep candidate evidence. Scores are not calibrated probabilities or mates.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::{exchange::Exchange,parametric::{self,Surface}};
use crate::parametric_contact::{self as contact,Candidate,Pair};

pub const SCHEMA:&str="parametric-role-v1";
pub const N:usize=16;
pub const FEATURES:[&str;N]=[
    "cone_fraction","sphere_fraction","torus_fraction","nurbs_fraction",
    "center_distance_over_ref","abs_signed_gap_over_ref","distance_lower_over_ref",
    "distance_upper_over_ref","opposition_lower","opposition_upper",
    "geometry_error_over_ref","representative_boundary","representative_resolved",
    "retained_boundary_fraction","retained_resolved_fraction","pair_incomplete",
];
#[derive(Clone,Copy,Debug,Deserialize,Serialize,PartialEq,Eq)]
#[serde(rename_all="snake_case")]
pub enum Role{NotFunctional,UnilateralSupport,BilateralLocator,SlidingInterface}
pub const ROLES:[Role;4]=[Role::NotFunctional,Role::UnilateralSupport,Role::BilateralLocator,Role::SlidingInterface];
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub contact:contact::Request,
    pub reference_length_mm:f64,
    /// Score margin is an abstention policy, not a calibrated confidence threshold.
    pub minimum_score_margin:f64,
}
#[derive(Clone,Debug,Serialize)]
pub struct FeatureRow{
    pub pair:Pair,pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub witness:Candidate,pub retained_candidates:usize,pub omitted_candidates:usize,
    pub unresolved_leaves:usize,pub search_incomplete:bool,pub values:[f64;N],
}
#[derive(Debug,Serialize)]
pub struct Batch{
    pub document_key:String,pub schema:&'static str,pub feature_names:[&'static str;N],
    pub reference_length_mm:f64,pub search_incomplete:bool,pub omitted_pairs:usize,
    pub pairs_without_retained_candidates:usize,pub root_pruned_pairs:usize,pub eligible_pairs:usize,pub rows:Vec<FeatureRow>,
}
fn finite_positive(x:f64)->bool{x.is_finite()&&x>0.0}
fn family(s:&Surface)->usize{match s{Surface::Cone{..}=>0,Surface::Sphere{..}=>1,Surface::Torus{..}=>2,Surface::Nurbs{..}=>3}}
pub fn features(exchange:&Exchange,r:&Request)->Result<Batch,String>{
    if !finite_positive(r.reference_length_mm)||!r.minimum_score_margin.is_finite()||
        !(0.0..=1.0).contains(&r.minimum_score_margin){return Err("invalid parametric semantic policy".into())}
    let report=contact::discover(exchange,&r.contact)?;
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let mut rows=Vec::new();let mut empty=0;
    let scale=r.reference_length_mm;
    for p in report.pairs{
        let Some(w)=p.candidates.first() else {empty+=1;continue};
        let a=patches.iter().find(|f|f.key==p.pair.a&&f.occt_tshape_id==p.a_occt_tshape_id).ok_or("semantic face A missing")?;
        let b=patches.iter().find(|f|f.key==p.pair.b&&f.occt_tshape_id==p.b_occt_tshape_id).ok_or("semantic face B missing")?;
        let mut x=[0.0;N];x[family(&a.patch.surface)]+=0.5;x[family(&b.patch.surface)]+=0.5;
        let boundary=|c:&Candidate|c.a_boundary_or_unverified||c.b_boundary_or_unverified;
        let incomplete=p.incomplete||p.omitted_candidates>0||p.unresolved_leaves>0;
        let n=p.candidates.len() as f64;
        x[4]=w.center_distance_mm/scale;x[5]=w.signed_center_gap_mm.abs()/scale;
        x[6]=w.distance_bound_mm[0]/scale;x[7]=w.distance_bound_mm[1]/scale;
        x[8]=w.opposition_chord_bound[0];x[9]=w.opposition_chord_bound[1];
        x[10]=(a.geometric_error_mm+b.geometric_error_mm)/scale;
        x[11]=u8::from(boundary(w)) as f64;x[12]=u8::from(w.resolution_reached) as f64;
        x[13]=p.candidates.iter().filter(|c|boundary(c)).count() as f64/n;
        x[14]=p.candidates.iter().filter(|c|c.resolution_reached).count() as f64/n;
        x[15]=u8::from(incomplete) as f64;
        if x.iter().any(|q|!q.is_finite()){return Err("nonfinite semantic features".into())}
        rows.push(FeatureRow{pair:p.pair,a_occt_tshape_id:p.a_occt_tshape_id,b_occt_tshape_id:p.b_occt_tshape_id,
            witness:w.clone(),retained_candidates:p.candidates.len(),omitted_candidates:p.omitted_candidates,
            unresolved_leaves:p.unresolved_leaves,search_incomplete:incomplete,values:x});
    }
    Ok(Batch{document_key:report.document_key,schema:SCHEMA,feature_names:FEATURES,reference_length_mm:scale,
        search_incomplete:report.incomplete,omitted_pairs:report.omitted_pairs,pairs_without_retained_candidates:empty,root_pruned_pairs:report.root_pruned_pairs,eligible_pairs:report.eligible_pairs,rows})
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Model{
    pub schema:String,pub model_id:String,pub training_data_id:String,pub reference_length_mm:f64,
    pub mean:[f64;N],pub scale:[f64;N],pub weights:[[f64;N];4],pub bias:[f64;4],
}
impl Model{
    fn validate(&self)->Result<(),String>{
        if self.schema!=SCHEMA||self.model_id.trim().is_empty()||self.training_data_id.trim().is_empty()||
            !finite_positive(self.reference_length_mm)||self.mean.iter().any(|x|!x.is_finite())||
            self.scale.iter().any(|x|!finite_positive(*x))||self.weights.iter().flatten().chain(&self.bias).any(|x|!x.is_finite()){
            return Err("invalid parametric semantic model".into())
        }Ok(())
    }
    fn standardized(&self,x:&[f64;N])->Result<[f64;N],String>{
        let z=std::array::from_fn(|i|(x[i]-self.mean[i])/self.scale[i]);
        if z.iter().any(|v:&f64|!v.is_finite()){return Err("nonfinite standardized features".into())}Ok(z)
    }
    fn scores(&self,z:&[f64;N])->Result<[f64;4],String>{
        let mut q:[f64;4]=std::array::from_fn(|k|self.bias[k]+self.weights[k].iter().zip(z).map(|(w,x)|w*x).sum::<f64>());
        if q.iter().any(|v|!v.is_finite()){return Err("nonfinite role logits".into())}
        let m=q.iter().copied().fold(f64::NEG_INFINITY,f64::max);
        for x in &mut q{*x=(*x-m).exp()}
        let s=q.iter().sum::<f64>();for x in &mut q{*x/=s}Ok(q)
    }
}
#[derive(Debug,Serialize)]
pub struct RankedRow{
    pub feature:FeatureRow,pub scores:[f64;4],pub top_role:Role,pub margin:f64,
    pub abstained:bool,pub abstention_reasons:Vec<&'static str>,
    pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct Ranking{
    pub document_key:String,pub schema:&'static str,pub model_id:String,pub training_data_id:String,
    pub role_order:[Role;4],pub search_incomplete:bool,pub omitted_pairs:usize,
    pub pairs_without_retained_candidates:usize,pub root_pruned_pairs:usize,pub eligible_pairs:usize,pub rows:Vec<RankedRow>,
}
pub fn rank(exchange:&Exchange,r:&Request,m:&Model)->Result<Ranking,String>{
    m.validate()?;
    if m.reference_length_mm!=r.reference_length_mm{return Err("semantic feature reference length differs from training model".into())}
    let batch=features(exchange,r)?;
    rank_batch(batch,r,m)
}
/// Rank a freshly generated feature batch without repeating native search.
pub(crate) fn rank_batch(batch:Batch,r:&Request,m:&Model)->Result<Ranking,String>{
    m.validate()?;
    if m.reference_length_mm!=r.reference_length_mm||batch.reference_length_mm!=r.reference_length_mm||batch.schema!=SCHEMA{return Err("semantic batch policy mismatch".into())}
    let mut rows=Vec::new();
    for feature in batch.rows{
        let scores=m.scores(&m.standardized(&feature.values)?)?;
        let mut order=[0usize,1,2,3];order.sort_by(|a,b|scores[*b].total_cmp(&scores[*a]).then(a.cmp(b)));
        let margin=scores[order[0]]-scores[order[1]];let mut reasons=Vec::new();
        if margin<=r.minimum_score_margin{reasons.push("low_or_tied_score_margin")}
        if feature.search_incomplete{reasons.push("incomplete_pair_search")}
        if feature.witness.a_boundary_or_unverified||feature.witness.b_boundary_or_unverified{reasons.push("trim_membership_unverified")}
        if !feature.witness.resolution_reached{reasons.push("unresolved_witness")}
        rows.push(RankedRow{feature,scores,top_role:ROLES[order[0]],margin,abstained:!reasons.is_empty(),
            abstention_reasons:reasons,requires_engineering_confirmation:true});
    }
    Ok(Ranking{document_key:batch.document_key,schema:SCHEMA,model_id:m.model_id.clone(),training_data_id:m.training_data_id.clone(),
        role_order:ROLES,search_incomplete:batch.search_incomplete,omitted_pairs:batch.omitted_pairs,
        pairs_without_retained_candidates:batch.pairs_without_retained_candidates,root_pruned_pairs:batch.root_pruned_pairs,eligible_pairs:batch.eligible_pairs,rows})
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Label{
    pub family_id:String,pub document_key:String,pub pair:Pair,pub values:[f64;N],
    pub role:Role,pub engineering_evidence:String,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Dataset{
    pub schema:String,pub model_id:String,pub training_data_id:String,pub reference_length_mm:f64,
    pub epochs:usize,pub learning_rate:f64,pub l2:f64,pub labels:Vec<Label>,
}
#[derive(Debug,Serialize)]
pub struct TrainingReport{
    pub model:Model,pub training_rows:usize,pub training_families:usize,
    pub role_order:[Role;4],pub class_counts:[usize;4],pub final_training_cross_entropy:f64,
    pub evaluation_status:&'static str,
}
/// Deterministic full-batch supervised softmax fit. No embedded weights or synthetic labels.
pub fn train(d:&Dataset)->Result<TrainingReport,String>{
    let n=d.labels.len();
    if d.schema!=SCHEMA||n<4||n>100_000||d.epochs==0||d.epochs>2000||
        n.saturating_mul(d.epochs)>2_000_000||!finite_positive(d.learning_rate)||d.learning_rate>1.0||
        !d.l2.is_finite()||!(0.0..=1.0).contains(&d.l2){return Err("invalid semantic training policy".into())}
    let mut m=Model{schema:d.schema.clone(),model_id:d.model_id.clone(),training_data_id:d.training_data_id.clone(),
        reference_length_mm:d.reference_length_mm,mean:[0.0;N],scale:[1.0;N],weights:[[0.0;N];4],bias:[0.0;4]};
    m.validate()?;
    let mut counts=[0usize;4];let mut families=BTreeSet::new();let mut identities=BTreeSet::new();
    for l in &d.labels{
        if l.family_id.trim().is_empty()||l.document_key.trim().is_empty()||l.engineering_evidence.trim().is_empty()||
            l.values.iter().any(|x|!x.is_finite()||*x<0.0)||l.pair.a.occurrence_key==l.pair.b.occurrence_key{
            return Err("invalid semantic training label or evidence".into())
        }
        let (a,b)=if l.pair.a<=l.pair.b{(&l.pair.a,&l.pair.b)}else{(&l.pair.b,&l.pair.a)};
        if !identities.insert((&l.document_key,a,b)){return Err("duplicate labeled native face pair".into())}
        families.insert(&l.family_id);
        counts[ROLES.iter().position(|r|*r==l.role).ok_or("unknown role")?]+=1;
        for i in 0..N{m.mean[i]+=l.values[i]/n as f64;}
    }
    if counts.contains(&0){return Err("each engineering role needs explicit training labels".into())}
    let mut v=[0.0;N];for l in &d.labels{for i in 0..N{v[i]+=(l.values[i]-m.mean[i]).powi(2)/n as f64;}}
    for i in 0..N{m.scale[i]=v[i].sqrt().max(1e-9)}
    m.validate()?;
    let rows=d.labels.iter().map(|l|Ok((m.standardized(&l.values)?,ROLES.iter().position(|r|*r==l.role).ok_or("unknown role")?))).collect::<Result<Vec<_>,String>>()?;
    for _ in 0..d.epochs{
        let mut dw=[[0.0;N];4];let mut db=[0.0;4];
        for (z,y) in &rows{let q=m.scores(z)?;for k in 0..4{
            let e=(q[k]-u8::from(k==*y) as f64)/n as f64;db[k]+=e;
            for i in 0..N{dw[k][i]+=e*z[i]}
        }}
        for k in 0..4{m.bias[k]-=d.learning_rate*db[k];for i in 0..N{
            m.weights[k][i]-=d.learning_rate*(dw[k][i]+d.l2*m.weights[k][i]);
        }}
        m.validate()?;
    }
    let mut loss=0.0;for (z,y) in &rows{loss-=m.scores(z)?[*y].max(f64::MIN_POSITIVE).ln()/n as f64}
    Ok(TrainingReport{model:m,training_rows:n,training_families:families.len(),role_order:ROLES,class_counts:counts,
        final_training_cross_entropy:loss,evaluation_status:"training loss only; no independent generalization or calibration claim"})
}
