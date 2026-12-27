//! Explicit engineering review of a freshly regenerated no-PMI draft.
//! Review promotes only matching native witnesses; no AI score is approval.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::Exchange;
use tolerance_core::sdt::Variable;
use crate::{parametric_model_draft as draft,parametric_semantic as ai,parametric_pose as pose,
    parametric_propagation as propagation,parametric_constraints::ContactKind,rigid_contact::Part};
type V=[f64;3];
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContactReview{
    pub mate:pose::Mate,
    pub confirmed_role:ai::Role,
    /// Mandatory when changing a hypothesis or overriding abstention.
    pub override_evidence:Option<String>,
    pub expected_a_point_mm:V,pub expected_b_point_mm:V,
    pub expected_a_normal:V,pub expected_b_normal:V,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManufacturingReview{
    pub variables:Vec<Variable>,pub bindings:Vec<propagation::Binding>,
    pub measurements:Vec<propagation::Measurement>,
    #[serde(default)] pub cases:Vec<propagation::Case>,
    #[serde(default)] pub continuation:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Review{
    pub document_key:String,pub model_id:String,pub training_data_id:String,
    pub reviewer:String,pub source:String,pub scope_evidence:String,
    /// Explicit acceptance of the selected model scope, not omitted geometry.
    pub acknowledge_partial_search:bool,
    pub parts:Vec<Part>,pub contacts:Vec<ContactReview>,
    pub rotation_scale_mm:f64,pub residual_mm:f64,pub max_iterations:usize,
    pub manufacturing:Option<ManufacturingReview>,
}
#[derive(Debug,Serialize)]
pub struct Trace{
    pub mate_id:String,pub original_role:ai::Role,pub confirmed_role:ai::Role,
    pub role_scores:[f64;4],pub score_margin:f64,pub original_abstention:bool,
    pub override_evidence:Option<String>,
    pub ranked_candidate_index:usize,pub a:crate::parametric_constraints::Witness,pub b:crate::parametric_constraints::Witness,
    pub verified_a_point_mm:V,pub verified_b_point_mm:V,pub verified_a_normal:V,pub verified_b_normal:V,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub status:&'static str,pub document_key:String,pub model_id:String,pub training_data_id:String,
    pub reviewer:String,pub source:String,pub scope_evidence:String,
    pub candidate_search_incomplete:bool,pub omitted_search_pairs:usize,
    pub unselected_ranked_pairs:usize,pub unselected_occurrences:Vec<String>,
    pub traces:Vec<Trace>,pub pose_scenario:pose::Scenario,
    pub propagation_scenario:Option<propagation::Scenario>,
    pub structural_audit:Option<crate::parametric_chain_graph::Report>,
    pub requires_scalar_conflict_resolution_before_use:bool,pub scope_coverage_gaps_reported:bool,
    pub omitted_draft_contacts:usize,pub pairs_without_retained_candidates:usize,
}
fn present(v:&str)->bool{!v.trim().is_empty()}
fn matches_snapshot(a:V,b:V,tol:f64)->bool{
    a.iter().zip(b).all(|(x,y)|x.is_finite()&&y.is_finite()&&(x-y).abs()<=tol)
}
pub fn approve(exchange:&Exchange,request:&draft::Request,model:&ai::Model,r:&Review)->Result<Report,String>{
    if r.document_key!=exchange.document_key||r.model_id!=model.model_id||r.training_data_id!=model.training_data_id||
        !present(&r.reviewer)||!present(&r.source)||!present(&r.scope_evidence)||
        r.contacts.is_empty()||r.contacts.len()>128||!(2..=16).contains(&r.parts.len()){
        return Err("invalid reviewed parametric draft provenance or scope".into())
    }
    let d=draft::build(exchange,request,model)?;
    let partial=d.search_incomplete||d.omitted_search_pairs>0||d.omitted_draft_contacts>0;
    if partial&&!r.acknowledge_partial_search{return Err("partial candidate search requires explicit acknowledgement".into())}
    let part_keys:BTreeSet<_>=r.parts.iter().map(|p|p.occurrence_key.as_str()).collect();
    let omitted_occurrences:Vec<_>=d.bodies.iter().filter(|b|!part_keys.contains(b.occurrence_key.as_str()))
        .map(|b|b.occurrence_key.clone()).collect();
    if let Some(reference)=&d.explicit_reference{
        let p=r.parts.iter().find(|p|&p.occurrence_key==reference).ok_or("review omitted explicitly selected reference")?;
        if p.translation_bounds_mm!=[[0.0;3];2]||p.rotation_bounds_rad!=[[0.0;3];2]{
            return Err("explicit draft reference must be fixed at nominal pose".into())
        }
    }
    let mut selected=BTreeSet::new();let mut traces=Vec::new();let mut mates=Vec::new();
    for c in &r.contacts{
        let m=&c.mate;
        let (i,q)=d.review_queue.iter().enumerate().find(|(_,q)|{
            let f=&q.feature;let w=&f.witness;
            m.a.face==f.pair.a&&m.b.face==f.pair.b&&m.a.occt_tshape_id==f.a_occt_tshape_id&&
            m.b.occt_tshape_id==f.b_occt_tshape_id&&m.a.uv==w.a_center_uv&&m.b.uv==w.b_center_uv
        }).ok_or("review witness is not a current ranked native pair")?;
        if !selected.insert(i){return Err("duplicate reviewed candidate".into())}
        let w=&q.feature.witness;
        if !matches_snapshot(c.expected_a_point_mm,w.a_point_mm,1e-8)||!matches_snapshot(c.expected_b_point_mm,w.b_point_mm,1e-8)||
            !matches_snapshot(c.expected_a_normal,w.a_normal,1e-10)||!matches_snapshot(c.expected_b_normal,w.b_normal,1e-10){
            return Err("reviewed geometry snapshot changed; regenerate review".into())
        }
        if (q.abstained||q.top_role!=c.confirmed_role)&&!c.override_evidence.as_deref().is_some_and(present){
            return Err("changed or abstained AI hypothesis requires explicit engineering override".into())
        }
        let slides=m.a_sliding.is_some()||m.b_sliding.is_some();
        match c.confirmed_role{
            ai::Role::UnilateralSupport if !slides&&matches!(&m.kind,ContactKind::Unilateral{..})=>{},
            ai::Role::BilateralLocator if !slides&&matches!(&m.kind,ContactKind::Bilateral{..})=>{},
            ai::Role::SlidingInterface if slides=>{},
            _=>return Err("confirmed functional role and contact kind/window disagree".into())
        }
        traces.push(Trace{mate_id:m.id.clone(),original_role:q.top_role,confirmed_role:c.confirmed_role,
            role_scores:q.scores,score_margin:q.margin,original_abstention:q.abstained,override_evidence:c.override_evidence.clone(),
            ranked_candidate_index:i,a:m.a.clone(),b:m.b.clone(),verified_a_point_mm:w.a_point_mm,verified_b_point_mm:w.b_point_mm,
            verified_a_normal:w.a_normal,verified_b_normal:w.b_normal});
        mates.push(m.clone());
    }
    let s=pose::Scenario{document_key:r.document_key.clone(),reviewer:r.reviewer.clone(),source:r.source.clone(),
        parts:r.parts.clone(),mates,rotation_scale_mm:r.rotation_scale_mm,residual_mm:r.residual_mm,max_iterations:r.max_iterations};
    pose::validate_scenario(exchange,&s)?;
    let (propagation_scenario,structural_audit)=if let Some(m)=&r.manufacturing{
        let p=propagation::Scenario{assembly:s.clone(),variables:m.variables.clone(),bindings:m.bindings.clone(),
            measurements:m.measurements.clone(),cases:m.cases.clone(),continuation:m.continuation};
        // Reuse the structural audit's existing model validator, never solve.
        let audit=crate::parametric_chain_graph::analyze(exchange,&p)?;
        (Some(p),Some(audit))
    }else{(None,None)};
    let requires_scalar_conflict_resolution_before_use=structural_audit.as_ref().is_some_and(|a|
        a.exact_scalar_limit_conflict_count>0||a.fixed_contact_gap_groups.iter().any(|g|g.residual_relaxed_conflict)||
        a.fixed_contact_target_checks.iter().any(|g|g.residual_relaxed_disjoint));
    let scope_coverage_gaps_reported=partial||!omitted_occurrences.is_empty()||
        d.review_queue.len()>selected.len()||d.pairs_without_retained_candidates>0;
    let status=if requires_scalar_conflict_resolution_before_use{"reviewed_scenario_prepared_scalar_conflicts_require_resolution_not_solved"}
        else{"reviewed_scenario_prepared_not_solved"};
    Ok(Report{status,document_key:r.document_key.clone(),model_id:r.model_id.clone(),
        training_data_id:r.training_data_id.clone(),reviewer:r.reviewer.clone(),source:r.source.clone(),scope_evidence:r.scope_evidence.clone(),
        candidate_search_incomplete:partial,omitted_search_pairs:d.omitted_search_pairs,
        unselected_ranked_pairs:d.review_queue.len()-selected.len(),unselected_occurrences:omitted_occurrences,
        traces,pose_scenario:s,propagation_scenario,structural_audit,requires_scalar_conflict_resolution_before_use,
        scope_coverage_gaps_reported,omitted_draft_contacts:d.omitted_draft_contacts,pairs_without_retained_candidates:d.pairs_without_retained_candidates})
}
