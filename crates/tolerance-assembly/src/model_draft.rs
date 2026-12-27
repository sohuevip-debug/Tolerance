//! Revision-bound draft generation, not PMI reconstruction or automatic approval.
use crate::{catalog::{self,Catalog,Context},contact::{self,TrimInput,ContactPolicy},fit::CylinderTrimInput,proposal::{self,Target},semantic::{self,LinearRanker}};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeSet,BTreeMap};
use tolerance_drafton_bridge::exchange::ValidatedScene;

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub document_key:String,
    pub targets:Vec<FunctionalTarget>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FunctionalTarget{
    pub id:String,
    pub source:String,
    pub target:Target,
    pub acceptance_limits_mm:Option<[f64;2]>,
}
/// Identification of repeated draft edges is not a decision to share an
/// actual process variable. The approved shared-stackup path revalidates all
/// signed bounds, origins and identities independently.
#[derive(Serialize)]
struct SharedDraftUse{
    target_id:String,
    edge_index:usize,
    coefficient:f64,
    kind:&'static str,
    canonical_nominal_mm:f64,
    canonical_deviation_mm:Option<[f64;2]>,
    origin:Value,
    semantic_blocked:bool,
}
const MAX_SHARED_DRAFT_IDENTITIES:usize=4096;
pub fn build(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,request:&Request,model:&LinearRanker,rules:&Catalog,ctx:&Context)->Result<Value,String>{
    let contacts=contact::discover(scene,planes,ContactPolicy::default())?;
    let ranked=semantic::rank(semantic::features_with_contacts(scene,cylinders,model.reference_length_mm,&contacts)?,model)?;
    build_with_contacts(scene,request,&ranked,rules,ctx,&contacts)
}
pub(crate) fn build_ranked(scene:&ValidatedScene,planes:&TrimInput,request:&Request,ranked:&semantic::RankReport,rules:&Catalog,ctx:&Context)->Result<Value,String>{
    let contacts=contact::discover(scene,planes,ContactPolicy::default())?;
    build_with_contacts(scene,request,ranked,rules,ctx,&contacts)
}
pub(crate) fn build_with_contacts(scene:&ValidatedScene,request:&Request,ranked:&semantic::RankReport,rules:&Catalog,ctx:&Context,contacts:&contact::ContactReport)->Result<Value,String>{
    if contacts.truncated{return Err("incomplete planar contact graph".into())}
    if request.document_key!=scene.document_key||ctx.document_key!=scene.document_key||request.targets.is_empty()||request.targets.len()>100{
        return Err("invalid draft revision or target count".into())
    }
    rules.validate()?;
    let mut ids=BTreeSet::new();
    for t in &request.targets{
        if t.id.trim().is_empty()||t.source.trim().is_empty()||!ids.insert(&t.id)||
            t.acceptance_limits_mm.is_some_and(|x|!x[0].is_finite()||!x[1].is_finite()||x[0]>x[1]){
            return Err("invalid functional target metadata or limits".into())
        }
    }
    if ranked.document_key!=scene.document_key{return Err("rank revision mismatch".into())}
    let links:BTreeMap<_,_>=ranked.candidates.iter().filter(|r|r.candidate.relation_kind=="finite_planar_contact")
        .map(|r|{let a=&r.candidate.a;let b=&r.candidate.b;((a.min(b),a.max(b)),r)}).collect();
    let mut outputs=Vec::new();
    let mut shared=BTreeMap::<crate::shared_stackup::Identity,([f64;3],Vec<SharedDraftUse>)>::new();
    let mut omitted_shared_uses=0usize;
    for t in &request.targets{
        let path=match proposal::ranked_with_contacts(scene,&t.target,ranked,contacts){
            Ok(p)=>p,Err(e)=>{outputs.push(json!({"id":t.id,"source":t.source,"target":t.target,"status":"unresolved_path","reason":e}));continue}
        };
        let suggestions=catalog::suggest(&path,rules,ctx)?;
        let mut review=Vec::new();let mut edges=Vec::new();let mut blocked=0;let mut missing=0;
        if path.edges.len()!=suggestions.edges.len(){return Err("catalog suggestion count mismatch".into())}
        for (edge_index,(e,s)) in path.edges.iter().zip(&suggestions.edges).enumerate(){
            if e.from!=s.from||e.to!=s.to||e.nominal_mm!=s.nominal_mm{return Err("catalog suggestion identity mismatch".into())}
            let contact=e.kind=="finite_planar_contact_candidate";
            let rank=if contact{links.get(&((&e.from).min(&e.to),(&e.from).max(&e.to))).copied()}else{None};
            let semantic_block=contact&&rank.map_or(true,|r|r.abstained);
            if semantic_block{blocked+=1;}
            if s.lower_deviation_mm.is_none()||s.upper_deviation_mm.is_none(){missing+=1;}
            let origin=match (&s.rule_id,&s.source){
                (Some(id),Some(source))=>json!({"kind":"catalog","rule_id":id,"source":source}),
                _=>json!({"kind":"manual","source":""}),
            };
            let (identity,axis,sign)=crate::shared_stackup::canonical(&e.from,&e.to,t.target.direction)?;
            if shared.contains_key(&identity)||shared.len()<MAX_SHARED_DRAFT_IDENTITIES{
                let bounds=s.lower_deviation_mm.zip(s.upper_deviation_mm)
                    .map(|(lo,hi)|if sign>0.{[lo,hi]}else{[-hi,-lo]});
                shared.entry(identity).or_insert_with(||(axis,Vec::new())).1.push(SharedDraftUse{
                    target_id:t.id.clone(),edge_index,coefficient:sign,kind:e.kind,
                    canonical_nominal_mm:sign*e.nominal_mm,canonical_deviation_mm:bounds,origin:origin.clone(),semantic_blocked:semantic_block,
                });
            }else{omitted_shared_uses+=1;}
            review.push(json!({"from":e.from,"to":e.to,"kind":e.kind,"nominal_mm":e.nominal_mm,
                "semantic_score":rank.map(|r|r.raw_score),"semantic_abstained":semantic_block,"tolerance_status":s.status}));
            edges.push(json!({"from":e.from,"to":e.to,"nominal_mm":e.nominal_mm,"confirmed":false,
                "lower_deviation_mm":s.lower_deviation_mm,"upper_deviation_mm":s.upper_deviation_mm,"origin":origin}));
        }
        outputs.push(json!({"id":t.id,"source":t.source,"target":t.target,"nominal_mm":path.nominal_mm,
            "status":if blocked>0{"semantic_review_blocked"}else{"pending_engineering_review"},
            "semantic_blocked_edges":blocked,"missing_deviation_edges":missing,
            "missing_functional_limits":t.acceptance_limits_mm.is_none(),"review":review,
            "approval_template":{"document_key":scene.document_key,"catalog_id":rules.catalog_id,"catalog_revision":rules.revision,
                "reviewer":"","direction":t.target.direction,"acceptance_limits_mm":t.acceptance_limits_mm,"edges":edges}}));
    }
    let indexed_identity_count=shared.len();
    let mut shared_groups=Vec::new();
    for (identity,(axis,uses)) in shared{
        if uses.len()<2{continue}
        let first=&uses[0];
        let conflict=uses.iter().skip(1).any(|u|u.kind!=first.kind||
            u.canonical_nominal_mm!=first.canonical_nominal_mm||
            u.canonical_deviation_mm!=first.canonical_deviation_mm||u.origin!=first.origin);
        let missing=uses.iter().any(|u|u.canonical_deviation_mm.is_none());
        let blocked=uses.iter().any(|u|u.semantic_blocked);
        let status=if conflict{"conflicting_draft_evidence"}else if blocked{"semantic_review_blocked"}
            else if missing{"requires_deviation_evidence"}else{"matching_draft_evidence_requires_review"};
        shared_groups.push(json!({"candidate_id":format!("shared-draft-{}",shared_groups.len()+1),
            "identity":identity,"canonical_axis":axis,"uses":uses,"status":status,
            "requires_engineering_confirmation":true}));
    }
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"status":"unapproved_draft_only",
        "score_semantics":ranked.score_semantics,"model_id":ranked.model_id,"training_data_id":ranked.training_data_id,
        "path_policy":"positive_cost_dijkstra_excluding_abstained_contact_links",
        "targets":outputs,"shared_dimension_hypotheses":{"status":"unapproved_candidate_identities_only","indexed_identity_count":indexed_identity_count,"omitted_edge_uses":omitted_shared_uses,"index_incomplete":omitted_shared_uses>0,"groups":shared_groups},"requires_engineering_confirmation":true}))
}
