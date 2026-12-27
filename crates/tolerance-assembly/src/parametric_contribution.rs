//! Conditional first-order covariance contribution from recomputed local
//! nonlinear parameter sensitivities and aligned joint process records.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::process_records::{self,Covariance,Metadata};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{parametric_sensitivity as sensitivity,parametric_quality::ProcessInput};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub sensitivity:sensitivity::Scenario,pub process:ProcessInput,
    pub minimum_in_box_records:usize,pub maximum_outside_fraction:f64,
    /// Explicit review of process scale relative to derivative steps.
    pub local_linearization_evidence:String,
}
#[derive(Clone,Debug,Serialize)]
pub struct LinkedFace{pub face:FaceKey,pub occt_tshape_id:u64}
#[derive(Debug,Serialize)]
pub struct VariableContribution{
    pub variable_id:String,pub unit:String,pub slope_mm_per_unit:Option<f64>,
    pub signed_variance_mm2:Option<f64>,pub signed_share:Option<f64>,
    pub associated_faces:Vec<LinkedFace>,pub slope_status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct FaceIndicator{
    pub face:FaceKey,pub occt_tshape_id:u64,pub associated_variable_ids:Vec<String>,
    /// Maximum absolute signed share of a linked variable, never a sum or
    /// per-face allocation of a shared variable.
    pub max_abs_linked_share:Option<f64>,pub dominant_linked_variable_id:Option<String>,
    pub dominant_signed_share:Option<f64>,
}
#[derive(Debug,Serialize)]
pub struct TargetContribution{
    pub measurement_id:String,pub linearized_variance_mm2:Option<f64>,pub linearized_sigma_mm:Option<f64>,
    pub contributions:Vec<VariableContribution>,pub face_indicators:Vec<FaceIndicator>,
    pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub process:Metadata,
    pub variable_order:Vec<String>,pub in_box_records:usize,pub outside_records:usize,
    pub outside_fraction:f64,pub covariance_in_box:Option<Vec<Vec<f64>>>,
    pub local_linearization_evidence:String,pub sensitivity:sensitivity::Report,
    pub targets:Vec<TargetContribution>,
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let s=&r.sensitivity.model;let n=s.variables.len();let m=s.measurements.len();
    if n==0||n>48||m==0||m>32||!(2..=4096).contains(&r.minimum_in_box_records)||
        !r.maximum_outside_fraction.is_finite()||!(0.0..=1.0).contains(&r.maximum_outside_fraction)||
        r.local_linearization_evidence.trim().is_empty(){return Err("invalid contribution policy or missing evidence".into())}
    let meta=r.process.metadata()?;
    if meta.records>4096||meta.records.saturating_mul(n).saturating_mul(n)>10_000_000{
        return Err("contribution covariance budget exceeded".into())
    }
    let ids:Vec<_>=s.variables.iter().map(|v|v.id.clone()).collect();
    let mut cov=Covariance::new(n)?;let mut outside=0usize;
    let metadata=r.process.visit(&ids,4096,|x|{
        if x.len()!=n||x.iter().any(|x|!x.is_finite()){return Err("invalid contribution process row".into())}
        if x.iter().zip(&s.variables).any(|(x,v)|*x<v.lower||*x>v.upper){outside+=1}
        else{cov.add(x)?}Ok(())
    })?;
    let count=cov.count();
    if count+outside!=metadata.records||metadata.records!=meta.records{return Err("contribution record accounting mismatch".into())}
    let outside_fraction=outside as f64/metadata.records as f64;
    let matrix=cov.sample_matrix();
    let covariance_usable=count>=r.minimum_in_box_records&&outside_fraction<=r.maximum_outside_fraction&&matrix.is_some();
    let sr=sensitivity::evaluate(exchange,&r.sensitivity)?;
    let mut links:BTreeMap<&str,BTreeSet<(FaceKey,u64)>>=BTreeMap::new();
    for b in &s.bindings{links.entry(b.variable_id.as_str()).or_default().insert((b.face.clone(),b.occt_tshape_id));}
    let mut targets=Vec::new();
    for q in &s.measurements{
        let mut all_slopes=true;let mut beta=Vec::new();let mut vc=Vec::new();
        for v in &s.variables{
            let slope=sr.variables.iter().find(|t|t.variable_id==v.id)
                .and_then(|t|t.slopes.iter().find(|x|x.measurement_id==q.id));
            let usable=slope.filter(|x|x.scale_and_side_consistent==Some(true)&&!x.contact_window_state_changed)
                .and_then(|x|x.fine_mm_per_unit).filter(|x|x.is_finite());
            if usable.is_none(){all_slopes=false;}
            // Placeholder never enters covariance attribution if any slope is missing.
            beta.push(usable.unwrap_or(0.0));
            let associated_faces=links.get(v.id.as_str()).into_iter().flatten().map(|(f,id)|LinkedFace{face:f.clone(),occt_tshape_id:*id}).collect();
            vc.push(VariableContribution{variable_id:v.id.clone(),unit:v.unit.clone(),slope_mm_per_unit:usable,
                signed_variance_mm2:None,signed_share:None,associated_faces,
                slope_status:if usable.is_some(){"consistent_local_slope"}else if slope.is_some(){"unresolved_or_inconsistent_local_slope"}else{"not_perturbed"}});
        }
        let attr=if all_slopes&&covariance_usable{
            Some(process_records::signed_attribution(&beta,matrix.as_ref().ok_or("missing covariance")?)?)
        }else{None};
        if let Some(a)=&attr{for (i,v) in vc.iter_mut().enumerate(){
            v.signed_variance_mm2=Some(a.signed_variance_terms[i]);v.signed_share=a.signed_shares.as_ref().map(|s|s[i]);
        }}
        let mut indicators:BTreeMap<(FaceKey,u64),FaceIndicator>=BTreeMap::new();
        for v in &vc{for f in &v.associated_faces{
            let i=indicators.entry((f.face.clone(),f.occt_tshape_id)).or_insert_with(||FaceIndicator{
                face:f.face.clone(),occt_tshape_id:f.occt_tshape_id,associated_variable_ids:Vec::new(),
                max_abs_linked_share:None,dominant_linked_variable_id:None,dominant_signed_share:None});
            i.associated_variable_ids.push(v.variable_id.clone());
            if let Some(share)=v.signed_share{
                if i.max_abs_linked_share.is_none_or(|old|share.abs()>old){
                    i.max_abs_linked_share=Some(share.abs());i.dominant_signed_share=Some(share);
                    i.dominant_linked_variable_id=Some(v.variable_id.clone());
                }
            }
        }}
        let var=attr.as_ref().map(|a|a.linearized_variance);
        let status=if !all_slopes{"incomplete_or_unstable_slopes_no_attribution"}
            else if !covariance_usable{"inadequate_in_box_process_covariance"}
            else if attr.as_ref().is_some_and(|a|a.signed_shares.is_none()){"variance_near_zero_signed_shares_undefined"}
            else{"conditional_first_order_signed_contributions"};
        targets.push(TargetContribution{measurement_id:q.id.clone(),linearized_variance_mm2:var,linearized_sigma_mm:var.map(f64::sqrt),
            contributions:vc,face_indicators:indicators.into_values().collect(),status});
    }
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Re-solved consistent two-scale derivatives, covariance of aligned in-domain process records, local beta_i*(Sigma beta)_i signed variance allocation. Compensating correlations may yield negative shares or shares above one; missing variable slopes suppress attribution. Face values are maximum linked-variable shares, not additive face contributions, displacement fields or nonlinear variance certification.",
        process:metadata,variable_order:ids,in_box_records:count,outside_records:outside,outside_fraction,covariance_in_box:matrix,
        local_linearization_evidence:r.local_linearization_evidence.clone(),sensitivity:sr,targets})
}
