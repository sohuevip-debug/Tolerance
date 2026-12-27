//! Explicit human-review round for no-PMI role hypotheses.
//! Reuses native feature extraction, ranking, draft and feedback archive.
//! Neither a priority score nor a correction is an approved assembly mate.
use serde::{Deserialize,Serialize};
use std::collections::BTreeMap;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_model_draft as draft,parametric_semantic as ai,parametric_semantic_feedback as fb,parametric_contact::Pair};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Prepare{
    pub draft:draft::Request,pub max_review_rows:usize,pub include_not_functional:bool,
}
#[derive(Debug,Serialize)]
pub struct QueueItem{
    pub pair:Pair,pub predicted_role:ai::Role,pub score_margin:f64,pub abstained:bool,
    pub priority_reason:&'static str,pub abstention_reasons:Vec<&'static str>,
    pub decision_template:fb::Decision,
    pub occurrence_pair:[String;2],pub within_pair_priority_position:usize,
}
#[derive(Default,Debug,Serialize)]
pub struct ReviewCounts{
    pub eligible_geometry_review:usize,pub eligible_abstained_review:usize,pub eligible_ranked_review:usize,
    pub selected_geometry_review:usize,pub selected_abstained_review:usize,pub selected_ranked_review:usize,
    pub excluded_not_functional:usize,
}
impl ReviewCounts{
    fn eligible(&mut self,p:u8){match p{0=>self.eligible_geometry_review+=1,1=>self.eligible_abstained_review+=1,_=>self.eligible_ranked_review+=1}}
    fn selected(&mut self,p:u8){match p{0=>self.selected_geometry_review+=1,1=>self.selected_abstained_review+=1,_=>self.selected_ranked_review+=1}}
}
#[derive(Debug,Serialize)]
pub struct PairCoverage{
    pub occurrence_pair:[String;2],pub counts:ReviewCounts,
}
#[derive(Debug,Serialize)]
pub struct Packet{
    pub document_key:String,pub model_id:String,pub training_data_id:String,pub basis:&'static str,
    pub total_ranked_rows:usize,pub omitted_review_rows:usize,pub excluded_not_functional:usize,
    pub review_queue:Vec<QueueItem>,pub draft:draft::Draft,pub feedback_template:fb::Feedback,
    pub occurrence_pair_coverage:Vec<PairCoverage>,pub eligible_pairs_without_selected_review:usize,
    pub eligible_abstention_reason_counts:BTreeMap<&'static str,usize>,pub selected_abstention_reason_counts:BTreeMap<&'static str,usize>,
}
fn geometry_issue(q:&ai::RankedRow)->bool{
    q.feature.search_incomplete||q.feature.witness.a_boundary_or_unverified||
        q.feature.witness.b_boundary_or_unverified||!q.feature.witness.resolution_reached
}
fn priority(q:&ai::RankedRow)->u8{
    if geometry_issue(q){0}else if q.abstained{1}else{2}
}
fn occurrence_pair(q:&ai::RankedRow)->[String;2]{
    let a=&q.feature.pair.a.occurrence_key;let b=&q.feature.pair.b.occurrence_key;
    if a<=b{[a.clone(),b.clone()]}else{[b.clone(),a.clone()]}
}
fn decision(q:&ai::RankedRow)->fb::Decision{
    let f=&q.feature;let w=&f.witness;
    fb::Decision{pair:f.pair.clone(),a_occt_tshape_id:f.a_occt_tshape_id,b_occt_tshape_id:f.b_occt_tshape_id,
        a_uv:w.a_center_uv,b_uv:w.b_center_uv,expected_a_point_mm:w.a_point_mm,expected_b_point_mm:w.b_point_mm,
        expected_a_normal:w.a_normal,expected_b_normal:w.b_normal,expected_features:f.values,
        confirmed_role:None,engineering_evidence:String::new(),incomplete_geometry_review_evidence:None}
}
pub fn prepare(exchange:&Exchange,r:&Prepare,m:&ai::Model)->Result<Packet,String>{
    if !(1..=256).contains(&r.max_review_rows){return Err("invalid review packet row budget".into())}
    let d=draft::build(exchange,&r.draft,m)?;
    let total=d.review_queue.len();
    let mut rows:Vec<_>=d.review_queue.iter().filter(|q|r.include_not_functional||q.abstained||q.top_role!=ai::Role::NotFunctional).collect();
    let excluded=total-rows.len();
    rows.sort_by(|a,b|priority(a).cmp(&priority(b)).then(a.margin.total_cmp(&b.margin))
        .then(a.feature.pair.a.cmp(&b.feature.pair.a)).then(a.feature.pair.b.cmp(&b.feature.pair.b)));
    let omitted=rows.len().saturating_sub(r.max_review_rows);
    let mut groups=BTreeMap::<[String;2],ReviewCounts>::new();
    let mut eligible_abstention_reason_counts=BTreeMap::new();let mut selected_abstention_reason_counts=BTreeMap::new();
    for q in &d.review_queue{
        let counts=groups.entry(occurrence_pair(q)).or_default();
        if !r.include_not_functional&&!q.abstained&&q.top_role==ai::Role::NotFunctional{
            counts.excluded_not_functional+=1;
        }else{
            counts.eligible(priority(q));
            for &reason in &q.abstention_reasons{*eligible_abstention_reason_counts.entry(reason).or_insert(0)+=1;}
        }
    }
    // Preserve the geometry/abstention/ranked priority tiers. Within each
    // tier, rotate across occurrence pairs before repeating a pair, using
    // the original margin and exact face ordering to break ties.
    let mut pair_positions=BTreeMap::<(u8,[String;2]),usize>::new();
    let mut ordered=Vec::new();
    for (original,q) in rows.into_iter().enumerate(){
        let key=occurrence_pair(q);let p=priority(q);
        let position=pair_positions.entry((p,key.clone())).or_insert(0);
        ordered.push((p,*position,original,key,q));*position+=1;
    }
    ordered.sort_by_key(|x|(x.0,x.1,x.2));
    let mut review_queue=Vec::new();
    for (p,position,_,key,q) in ordered.into_iter().take(r.max_review_rows){
        groups.entry(key.clone()).or_default().selected(p);
        for &reason in &q.abstention_reasons{*selected_abstention_reason_counts.entry(reason).or_insert(0)+=1;}
        review_queue.push(QueueItem{
            pair:q.feature.pair.clone(),predicted_role:q.top_role,score_margin:q.margin,abstained:q.abstained,
            priority_reason:if geometry_issue(q){"geometry_review_required"}else if q.abstained{"low_margin_review"}else{"ranked_role_check"},
            abstention_reasons:q.abstention_reasons.clone(),decision_template:decision(q),
            occurrence_pair:key,within_pair_priority_position:position,
        });
    }
    let eligible_pairs_without_selected_review=groups.values().filter(|c|
        c.eligible_geometry_review+c.eligible_abstained_review+c.eligible_ranked_review>0&&
        c.selected_geometry_review+c.selected_abstained_review+c.selected_ranked_review==0).count();
    let occurrence_pair_coverage=groups.into_iter().map(|(occurrence_pair,counts)|PairCoverage{occurrence_pair,counts}).collect();
    let feedback_template=fb::Feedback{document_key:exchange.document_key.clone(),family_id:String::new(),family_assignment_evidence:String::new(),
        reviewer:String::new(),source:String::new(),decisions:review_queue.iter().map(|q|q.decision_template.clone()).collect()};
    Ok(Packet{document_key:exchange.document_key.clone(),model_id:m.model_id.clone(),training_data_id:m.training_data_id.clone(),
        basis:"Review priority is geometry incompleteness first, then abstention, then ranked roles. Within each tier occurrence pairs receive coverage before repeat rows; original score margin breaks ties. Scores are not calibrated probabilities. Templates contain exact regenerated snapshots but no role labels or evidence; omitted/deferred rows are not negatives.",
        total_ranked_rows:total,omitted_review_rows:omitted,excluded_not_functional:excluded,review_queue,draft:d,feedback_template,occurrence_pair_coverage,eligible_pairs_without_selected_review,
        eligible_abstention_reason_counts,selected_abstention_reason_counts})
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Capture{
    pub semantic:ai::Request,pub expected_model_id:String,pub expected_training_data_id:String,pub feedback:fb::Feedback,
}
#[derive(Debug,Serialize)]
pub struct Comparison{
    pub pair:Pair,pub predicted_role:ai::Role,pub confirmed_role:Option<ai::Role>,
    pub scores:[f64;4],pub score_margin:f64,pub abstained:bool,pub status:&'static str,
    pub geometry_review_required:bool,pub abstention_reasons:Vec<&'static str>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub model_id:String,pub training_data_id:String,pub basis:&'static str,
    pub reviewed_confirmations:usize,pub reviewed_corrections:usize,pub reviewed_abstention_resolutions:usize,
    pub deferred:usize,pub selected_role_confusion_counts:[[usize;4];4],
    pub comparisons:Vec<Comparison>,pub archive:fb::Archive,
}
pub fn capture(exchange:&Exchange,r:&Capture,m:&ai::Model)->Result<Report,String>{
    if r.expected_model_id!=m.model_id||r.expected_training_data_id!=m.training_data_id||
        r.feedback.document_key!=exchange.document_key{return Err("review round model or geometry revision mismatch".into())}
    // One native search; feedback validation and model comparison use the
    // identical regenerated feature rows. Never learn from model predictions.
    let batch=ai::features(exchange,&r.semantic)?;
    let archive=fb::capture_batch(&r.semantic,&r.feedback,&batch)?;
    let ranking=ai::rank_batch(batch,&r.semantic,m)?;
    let mut confirmations=0;let mut corrections=0;let mut abstentions=0;let mut deferred=0;let mut matrix=[[0usize;4];4];
    let role_index=|r:ai::Role|ai::ROLES.iter().position(|x|*x==r).ok_or("unknown semantic role");
    let mut comparisons=Vec::new();
    for d in &archive.decisions{
        let q=ranking.rows.iter().find(|q|q.feature.pair.a==d.pair.a&&q.feature.pair.b==d.pair.b&&
            q.feature.a_occt_tshape_id==d.a_occt_tshape_id&&q.feature.b_occt_tshape_id==d.b_occt_tshape_id)
            .ok_or("feedback ranked pair identity mismatch")?;
        let status=if let Some(role)=d.confirmed_role{
            matrix[role_index(q.top_role)?][role_index(role)?]+=1;
            if q.abstained{abstentions+=1;"reviewed_abstention_resolution"}
            else if q.top_role!=role{corrections+=1;"reviewed_role_correction"}
            else{confirmations+=1;"reviewed_role_confirmation"}
        }else{deferred+=1;"deferred_no_training_label"};
        comparisons.push(Comparison{pair:d.pair.clone(),predicted_role:q.top_role,confirmed_role:d.confirmed_role,
            scores:q.scores,score_margin:q.margin,abstained:q.abstained,status,
            geometry_review_required:geometry_issue(q),abstention_reasons:q.abstention_reasons.clone()});
    }
    Ok(Report{document_key:exchange.document_key.clone(),model_id:m.model_id.clone(),training_data_id:m.training_data_id.clone(),
        basis:"Selected engineer-reviewed decisions only, not held-out model accuracy or calibration. Archive labels originate exclusively from reviewed current native snapshots and explicit evidence. Abstentions and corrections are not automatically authorized mates. No training performed.",
        reviewed_confirmations:confirmations,reviewed_corrections:corrections,reviewed_abstention_resolutions:abstentions,
        deferred,selected_role_confusion_counts:matrix,comparisons,archive})
}
