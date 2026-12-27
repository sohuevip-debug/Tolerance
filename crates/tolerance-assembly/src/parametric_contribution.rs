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
pub struct PairTerm{
    pub a_variable_id:String,pub b_variable_id:String,pub signed_cross_term_mm2:f64,
}
#[derive(Debug,Serialize)]
pub struct CovarianceBreakdown{
    pub diagonal_variance_mm2:f64,pub positive_cross_sum_mm2:f64,pub negative_cross_sum_mm2:f64,
    pub reconstructed_variance_mm2:f64,pub reconstruction_minus_attributed_variance_mm2:f64,
    pub nonzero_cross_pair_count:usize,pub omitted_cross_pair_count:usize,
    pub largest_absolute_cross_terms:Vec<PairTerm>,
}
#[derive(Debug,Serialize)]
pub struct TargetContribution{
    pub measurement_id:String,pub linearized_variance_mm2:Option<f64>,pub linearized_sigma_mm:Option<f64>,
    pub contributions:Vec<VariableContribution>,pub face_indicators:Vec<FaceIndicator>,
    pub covariance_breakdown:Option<CovarianceBreakdown>,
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
// Same beta and covariance used by signed_attribution. This is an audit
// of the diagonal and pair terms, not an independent variance model.
fn breakdown(beta:&[f64],cov:&[Vec<f64>],ids:&[String],variance:f64)->Result<CovarianceBreakdown,String>{
    let mut diagonal=0.0;let mut positive=0.0;let mut negative=0.0;
    let mut pairs=Vec::new();
    for i in 0..beta.len(){
        diagonal+=beta[i]*(cov[i][i]*beta[i]);
        for j in i+1..beta.len(){
            let term=2.0*(beta[i]*(cov[i][j]*beta[j]));
            if !term.is_finite(){return Err("covariance pair term overflow".into())}
            if term==0.0{continue}
            if term>0.0{positive+=term;}else{negative+=term;}
            pairs.push(PairTerm{a_variable_id:ids[i].clone(),b_variable_id:ids[j].clone(),signed_cross_term_mm2:term});
        }
    }
    let reconstructed=diagonal+positive+negative;let difference=reconstructed-variance;
    if [diagonal,positive,negative,reconstructed,difference].iter().any(|x|!x.is_finite()){
        return Err("covariance decomposition overflow".into());
    }
    pairs.sort_by(|a,b|b.signed_cross_term_mm2.abs().total_cmp(&a.signed_cross_term_mm2.abs())
        .then(a.a_variable_id.cmp(&b.a_variable_id)).then(a.b_variable_id.cmp(&b.b_variable_id)));
    let count=pairs.len();pairs.truncate(16);
    Ok(CovarianceBreakdown{diagonal_variance_mm2:diagonal,positive_cross_sum_mm2:positive,negative_cross_sum_mm2:negative,
        reconstructed_variance_mm2:reconstructed,reconstruction_minus_attributed_variance_mm2:difference,
        nonzero_cross_pair_count:count,omitted_cross_pair_count:count-pairs.len(),largest_absolute_cross_terms:pairs})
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
            let fixed=v.lower==0.0&&v.upper==0.0;
            let usable=slope.and_then(sensitivity::Slope::qualified_local_slope);
            if !fixed&&usable.is_none(){all_slopes=false;}
            // Fixed coordinates have no variation in any in-box record.
            // Zero effective coefficient is bookkeeping, not a measured derivative.
            // Other missing slopes still suppress covariance attribution.
            beta.push(if fixed{0.0}else{usable.unwrap_or(0.0)});
            let associated_faces=links.get(v.id.as_str()).into_iter().flatten().map(|(f,id)|LinkedFace{face:f.clone(),occt_tshape_id:*id}).collect();
            vc.push(VariableContribution{variable_id:v.id.clone(),unit:v.unit.clone(),slope_mm_per_unit:if fixed{None}else{usable},
                signed_variance_mm2:None,signed_share:None,associated_faces,
                slope_status:if fixed{"fixed_zero_interval_no_derivative_required"}else if usable.is_some()&&slope.is_some_and(|q|q.one_sided_scale_consistent==Some(true)){"consistent_one_sided_local_slope"}else if usable.is_some(){"consistent_local_slope"}else if slope.is_some(){"unresolved_or_inconsistent_local_slope"}else{"not_perturbed"}});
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
        let covariance_breakdown=if let Some(variance)=var{
            Some(breakdown(&beta,matrix.as_ref().ok_or("missing covariance for decomposition")?,&ids,variance)?)
        }else{None};
        let status=if !all_slopes{"incomplete_or_unstable_slopes_no_attribution"}
            else if !covariance_usable{"inadequate_in_box_process_covariance"}
            else if attr.as_ref().is_some_and(|a|a.signed_shares.is_none()){"variance_near_zero_signed_shares_undefined"}
            else{"conditional_first_order_signed_contributions"};
        targets.push(TargetContribution{measurement_id:q.id.clone(),linearized_variance_mm2:var,linearized_sigma_mm:var.map(f64::sqrt),
            contributions:vc,face_indicators:indicators.into_values().collect(),covariance_breakdown,status});
    }
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Re-solved consistent symmetric or admissible one-sided local estimates, covariance of aligned in-domain process records, local beta_i*(Sigma beta)_i signed variance allocation. Compensating correlations may yield negative shares or shares above one; missing nonfixed variable slopes suppress attribution; fixed zero intervals need no physical derivative. Diagonal and signed pair terms expose covariance amplification or cancellation, not causal contributions. Face values are maximum linked-variable shares, not additive face contributions, displacement fields or nonlinear variance certification.",
        process:metadata,variable_order:ids,in_box_records:count,outside_records:outside,outside_fraction,covariance_in_box:matrix,
        local_linearization_evidence:r.local_linearization_evidence.clone(),sensitivity:sr,targets})
}
