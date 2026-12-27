//! Nominal functional-gap hypotheses from exact, opposed finite planar patches.
//! A positive separation is not a proven unobstructed gap or a design requirement.
use crate::{contact::{self,TrimInput,ContactPolicy},fit::CylinderTrimInput,proposal::{self,Target},relations::{dot,sub,norm},semantic::{self,LinearRanker}};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub document_key:String,pub min_gap_mm:f64,pub max_gap_mm:f64,pub min_overlap_mm2:f64,
    pub max_pair_checks:usize,pub max_path_checks:usize,pub max_targets:usize,
}
#[derive(Debug,Serialize)]
struct Candidate{
    target:Target,nominal_gap_mm:f64,projected_overlap_mm2:f64,
    separation_interval_mm:[f64;2],geometry_error_sum_mm:f64,
}
fn unit(v:[f64;3])->[f64;3]{let n=norm(v);v.map(|x|x/n)}
pub fn discover(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,model:&LinearRanker,p:&Policy)->Result<Value,String>{
    let contacts=contact::discover(scene,planes,ContactPolicy::default())?;
    let ranked=semantic::rank(semantic::features_with_contacts(scene,cylinders,model.reference_length_mm,&contacts)?,model)?;
    discover_with_contacts(scene,planes,&ranked,p,&contacts)
}
pub(crate) fn discover_ranked(scene:&ValidatedScene,planes:&TrimInput,ranked:&semantic::RankReport,p:&Policy)->Result<Value,String>{
    let contacts=contact::discover(scene,planes,ContactPolicy::default())?;
    discover_with_contacts(scene,planes,ranked,p,&contacts)
}
pub(crate) fn discover_with_contacts(scene:&ValidatedScene,planes:&TrimInput,ranked:&semantic::RankReport,p:&Policy,contacts:&contact::ContactReport)->Result<Value,String>{
    if p.document_key!=scene.document_key||!p.min_gap_mm.is_finite()||!p.max_gap_mm.is_finite()||
        p.min_gap_mm<=0.||p.max_gap_mm<=p.min_gap_mm||!p.min_overlap_mm2.is_finite()||p.min_overlap_mm2<=0.||
        p.max_pair_checks==0||p.max_pair_checks>200_000||p.max_path_checks==0||p.max_path_checks>128||
        p.max_targets==0||p.max_targets>100||p.max_targets>p.max_path_checks{
        return Err("invalid functional target discovery policy".into())
    }
    // Existing trim/identity validation; never use unsupported mesh faces.
    if contacts.truncated{return Err("incomplete planar contact graph".into())}
    if ranked.document_key!=scene.document_key{return Err("rank revision mismatch".into())}
    let faces:BTreeMap<&FaceKey,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut patches:Vec<_>=planes.planar_patches.iter().filter(|x|x.exact_single_convex_loop).collect();
    patches.sort_by(|a,b|a.face.cmp(&b.face));
    let contact_pairs:BTreeSet<_>=contacts.candidates.iter().map(|c|((&c.a).min(&c.b),(&c.a).max(&c.b))).collect();
    let mut candidates=Vec::new();let mut checked=0;let mut truncated=false;let mut contact_pair_exclusions=0usize;
    'pairs:for (i,a) in patches.iter().enumerate(){for b in &patches[i+1..]{
        if checked==p.max_pair_checks{truncated=true;break 'pairs}checked+=1;
        if a.face.occurrence_key==b.face.occurrence_key{continue}
        // A pair already retained by the finite-contact policy is not an
        // independently inferred open functional gap. Explicit targets and
        // confirmed contact tolerances remain available in the existing jobs.
        if contact_pairs.contains(&((&a.face).min(&b.face),(&a.face).max(&b.face))){
            contact_pair_exclusions+=1;continue
        }
        let n=unit(a.outward_normal);let m=unit(b.outward_normal);
        if dot(n,m)>=0.||norm(std::array::from_fn(|j|n[j]+m[j]))>1e-10{continue}
        let delta=sub(b.vertices_mm[0],a.vertices_mm[0]);
        let nominal=dot(n,delta);
        if nominal<=0.||!nominal.is_finite(){continue}
        let mut lo=f64::INFINITY;let mut hi=f64::NEG_INFINITY;
        for v in b.vertices_mm.iter().map(|v|dot(n,sub(*v,a.vertices_mm[0])))
            .chain(a.vertices_mm.iter().map(|v|dot(m,sub(*v,b.vertices_mm[0])))){
            if !v.is_finite(){return Err("functional gap arithmetic overflow".into())}
            lo=lo.min(v);hi=hi.max(v);
        }
        let error=faces.get(&a.face).ok_or("missing patch face")?.geometric_error_mm+
            faces.get(&b.face).ok_or("missing patch face")?.geometric_error_mm;
        if lo-error<p.min_gap_mm||hi+error>p.max_gap_mm{continue}
        let (u,v)=contact::basis(n).ok_or("invalid functional gap basis")?;
        let pa=contact::checked_polygon(contact::project(&a.vertices_mm,a.vertices_mm[0],u,v))?;
        let pb=contact::checked_polygon(contact::project(&b.vertices_mm,a.vertices_mm[0],u,v))?;
        let area=contact::overlap(pa,&pb)?;
        if area<p.min_overlap_mm2{continue}
        candidates.push(Candidate{target:Target{start:a.face.clone(),end:b.face.clone(),direction:n},
            nominal_gap_mm:nominal,projected_overlap_mm2:area,separation_interval_mm:[lo,hi],geometry_error_sum_mm:error});
    }}
    candidates.sort_by(|a,b|b.projected_overlap_mm2.total_cmp(&a.projected_overlap_mm2)
        .then_with(||a.nominal_gap_mm.total_cmp(&b.nominal_gap_mm)).then_with(||a.target.start.cmp(&b.target.start)).then_with(||a.target.end.cmp(&b.target.end)));
    let candidate_count=candidates.len();let mut reviewed=0;let mut rejections=Vec::new();let mut output=Vec::new();let mut targets=Vec::new();
    for c in candidates.iter().take(p.max_path_checks){
        if output.len()>=p.max_targets{break}reviewed+=1;
        let path=match proposal::ranked_with_contacts(scene,&c.target,ranked,contacts){
            Ok(v)=>v,Err(reason)=>{rejections.push(json!({"target":c.target,"reason":"unresolved_ranked_path","detail":reason}));continue}
        };
        if !path.edges.iter().any(|e|e.kind=="finite_planar_contact_candidate")||
            !path.edges.iter().any(|e|e.kind=="same_occurrence_dimension"){
            rejections.push(json!({"target":c.target,"reason":"no_combined_dimension_and_contact_route"}));continue
        }
        // Support-plane anchors may be remote from the finite trimmed gap.
        // The projected path must be consistent with the gap witnesses, not
        // merely telescope to the same remote endpoint coordinates.
        let margin=c.geometry_error_sum_mm+2e-9;
        let [lo,hi]=c.separation_interval_mm;
        if !margin.is_finite()||!((lo-margin).is_finite()&&(hi+margin).is_finite())||
            path.nominal_mm<=0.||path.nominal_mm<lo-margin||path.nominal_mm>hi+margin{
            rejections.push(json!({"target":c.target,"reason":"support_path_inconsistent_with_finite_gap",
                "path_nominal_mm":path.nominal_mm,"finite_separation_interval_mm":[lo,hi],"comparison_margin_mm":margin}));continue
        }
        let id=format!("gap-{}",output.len()+1);
        targets.push(json!({"id":id,"source":"inferred opposed finite planar gap; engineering review required","target":c.target,"acceptance_limits_mm":null}));
        output.push(json!({"id":id,"geometry":c,"ranked_nominal_path":path,"requires_engineering_confirmation":true}));
    }
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"model_id":ranked.model_id,
        "status":"functional_gap_hypotheses_only","pair_checks":checked,"pair_search_truncated":truncated,
        "geometric_candidate_count":candidate_count,"path_checks":reviewed,"path_rejections":rejections.len(),"path_rejection_details":rejections,"existing_contact_pair_exclusions":contact_pair_exclusions,
        "candidate_selection_incomplete":truncated||reviewed<candidate_count,
        "candidates":output,"draft_request":{"document_key":scene.document_key,"targets":targets},
        "limitations":"planar gaps only; no obstruction check, requirement inference, acceptance limits or automated approval"}))
}
