//! No-PMI assembly model drafts: role-ranked evidence, graph and independent
//! normal-row choices. Drafts are deliberately not solver scenarios.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,Surface}};
use crate::{parametric_semantic::{self as ai,Role,RankedRow},parametric_contact::{sub,norm,add},mobility::{cross,rank}};
type V=[f64;3];
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub semantic:ai::Request,
    /// Only an explicitly selected reference is used for global row diagnostics.
    pub reference_occurrence:Option<String>,
    pub reference_origin_mm:V,
    pub max_draft_contacts:usize,
}
#[derive(Debug,Serialize)]
pub struct WitnessDraft{
    pub face:FaceKey,pub occt_tshape_id:u64,pub uv:[f64;2],
    pub point_mm:V,pub normal:V,
    pub native_trim_material_evidence:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct ContactDraft{
    pub id:String,pub a:WitnessDraft,pub b:WitnessDraft,pub role:Role,
    pub role_scores:[f64;4],pub score_margin:f64,
    pub nominal_signed_gap_mm:f64,pub nominal_center_distance_mm:f64,
    pub nominal_opposition_rad:f64,
    pub allowed_gap_mm:Option<[f64;2]>,pub minimum_gap_mm:Option<f64>,
    pub max_tangential_mm:Option<f64>,pub max_pair_distance_mm:Option<f64>,
    pub max_opposition_rad:Option<f64>,
    pub a_sliding_window:Option<crate::parametric_pose::SlidingWindow>,
    pub b_sliding_window:Option<crate::parametric_pose::SlidingWindow>,
    pub engineering_evidence:Option<String>,
    pub required_decisions:Vec<&'static str>,
}
#[derive(Debug,Serialize)]
pub struct ReferenceCandidate{
    pub occurrence_key:String,pub distinct_neighbors:usize,pub proposed_contact_count:usize,
}
#[derive(Debug,Serialize)]
pub struct BodyDraft{
    pub occurrence_key:String,
    /// No fixed status is inferred from candidate degree.
    pub explicitly_selected_reference:bool,
    pub translation_bounds_mm:Option<[[f64;2];3]>,pub rotation_bounds_rad:Option<[[f64;2];3]>,
    pub pivot_mm:Option<V>,
}
#[derive(Debug,Serialize)]
pub struct DatumHypothesis{
    pub occurrence_key:String,pub independent_locator_contact_ids:Vec<String>,
    pub local_normal_row_rank:usize,pub remaining_local_twist_dimensions:usize,
    pub caveat:&'static str,
}
#[derive(Debug,Serialize)]
pub struct TargetDraft{
    pub contact_id:String,pub a:FaceKey,pub b:FaceKey,
    pub kind:&'static str,pub nominal_mm:f64,
    pub lower_limit_mm:Option<f64>,pub upper_limit_mm:Option<f64>,pub functional_requirement:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct ToleranceDraft{
    pub face:FaceKey,pub occt_tshape_id:u64,pub category_hypotheses:Vec<&'static str>,
    pub magnitude_mm:Option<f64>,pub datum_system_id:Option<String>,
    pub process_distribution:Option<String>,pub engineering_evidence:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct GraphDiagnostics{
    pub components:Vec<Vec<String>>,pub cycle_rank:usize,
    pub bilateral_normal_row_rank:Option<usize>,pub free_twist_dimensions:Option<usize>,
    pub remaining_bilateral_twist_dimensions:Option<usize>,
    pub rank_basis:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Draft{
    pub document_key:String,pub format:&'static str,pub model_id:String,pub training_data_id:String,
    pub reference_origin_mm:V,pub reference_length_mm:f64,pub explicit_reference:Option<String>,
    pub search_incomplete:bool,pub omitted_search_pairs:usize,pub pairs_without_retained_candidates:usize,pub root_pruned_pairs:usize,pub eligible_search_pairs:usize,
    pub omitted_draft_contacts:usize,pub role_order:[Role;4],
    pub requires_engineering_confirmation:bool,pub reviewer:Option<String>,pub source:Option<String>,
    pub reference_candidates:Vec<ReferenceCandidate>,pub bodies:Vec<BodyDraft>,
    pub proposed_contacts:Vec<ContactDraft>,pub review_queue:Vec<RankedRow>,
    pub datum_hypotheses:Vec<DatumHypothesis>,pub targets:Vec<TargetDraft>,
    pub tolerance_hypotheses:Vec<ToleranceDraft>,pub graph:GraphDiagnostics,
}
fn row(c:&ContactDraft,origin:V,scale:f64)->[f64;6]{
    // Same signed normal-gap derivative as parametric_constraints, about
    // a common reference. Translation coordinate is normalized by scale.
    let n=c.a.normal;let m=cross(sub(c.b.point_mm,origin),n);
    [n[0]*scale,n[1]*scale,n[2]*scale,m[0],m[1],m[2]]
}
fn make_contact(r:&RankedRow,id:String)->ContactDraft{
    let f=&r.feature;let w=&f.witness;
    let mut required=vec!["confirm_native_trim_and_material_side","confirm_functional_role","assign_gap_requirement",
        "assign_contact_correspondence_limits","record_engineering_evidence"];
    if r.top_role==Role::SlidingInterface{required.push("review_entire_sliding_uv_windows_and_gap_kind")}
    ContactDraft{id,a:WitnessDraft{face:f.pair.a.clone(),occt_tshape_id:f.a_occt_tshape_id,
        uv:w.a_center_uv,point_mm:w.a_point_mm,normal:w.a_normal,native_trim_material_evidence:None},
        b:WitnessDraft{face:f.pair.b.clone(),occt_tshape_id:f.b_occt_tshape_id,
        uv:w.b_center_uv,point_mm:w.b_point_mm,normal:w.b_normal,native_trim_material_evidence:None},
        role:r.top_role,role_scores:r.scores,score_margin:r.margin,
        nominal_signed_gap_mm:w.signed_center_gap_mm,nominal_center_distance_mm:w.center_distance_mm,
        nominal_opposition_rad:2.0*(0.5*norm(add(w.a_normal,w.b_normal))).clamp(0.0,1.0).asin(),
        allowed_gap_mm:None,minimum_gap_mm:None,max_tangential_mm:None,max_pair_distance_mm:None,max_opposition_rad:None,
        a_sliding_window:None,b_sliding_window:None,engineering_evidence:None,required_decisions:required}
}
pub fn build(exchange:&Exchange,r:&Request,m:&ai::Model)->Result<Draft,String>{
    if !(1..=256).contains(&r.max_draft_contacts)||r.reference_origin_mm.iter().any(|x|!x.is_finite()){
        return Err("invalid parametric model draft policy".into())
    }
    let ranking=ai::rank(exchange,&r.semantic,m)?;
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let keys:BTreeSet<String>=patches.iter().map(|p|p.key.occurrence_key.clone()).collect();
    if r.reference_occurrence.as_ref().is_some_and(|k|!keys.contains(k)){return Err("explicit reference not present in parametric patch catalog".into())}
    let scale=r.semantic.reference_length_mm;
    let mut ordered=ranking.rows;
    ordered.sort_by(|a,b|a.abstained.cmp(&b.abstained).then(b.margin.total_cmp(&a.margin))
        .then(a.feature.pair.a.cmp(&b.feature.pair.a)).then(a.feature.pair.b.cmp(&b.feature.pair.b)));
    let mut contacts=Vec::new();let mut omitted=0;let mut review_queue=Vec::new();
    for rr in ordered{
        if !rr.abstained&&rr.top_role!=Role::NotFunctional{
            if contacts.len()<r.max_draft_contacts{
                contacts.push(make_contact(&rr,format!("parametric-contact-{}",contacts.len()+1)));
            }else{omitted+=1;}
        }
        // Keep every score and native witness, including no-role and abstained rows.
        review_queue.push(rr);
    }
    let mut adjacency:BTreeMap<String,BTreeSet<String>>=keys.iter().map(|k|(k.clone(),BTreeSet::new())).collect();
    let mut counts:BTreeMap<String,usize>=keys.iter().map(|k|(k.clone(),0)).collect();
    for c in &contacts{
        let a=&c.a.face.occurrence_key;let b=&c.b.face.occurrence_key;
        adjacency.get_mut(a).ok_or("unknown draft occurrence")?.insert(b.clone());
        adjacency.get_mut(b).ok_or("unknown draft occurrence")?.insert(a.clone());
        *counts.get_mut(a).ok_or("unknown draft occurrence")?+=1;
        *counts.get_mut(b).ok_or("unknown draft occurrence")?+=1;
    }
    let mut remaining=keys.clone();let mut components=Vec::new();
    while let Some(start)=remaining.iter().next().cloned(){
        remaining.remove(&start);let mut stack=vec![start];let mut component=Vec::new();
        while let Some(k)=stack.pop(){for n in &adjacency[&k]{if remaining.remove(n){stack.push(n.clone())}}component.push(k)}
        component.sort();components.push(component);
    }
    let cycle_rank=(contacts.len()+components.len()).saturating_sub(keys.len());
    let mut refs:Vec<_>=keys.iter().map(|k|ReferenceCandidate{occurrence_key:k.clone(),distinct_neighbors:adjacency[k].len(),
        proposed_contact_count:counts[k]}).collect();
    refs.sort_by(|a,b|b.distinct_neighbors.cmp(&a.distinct_neighbors).then(b.proposed_contact_count.cmp(&a.proposed_contact_count))
        .then(a.occurrence_key.cmp(&b.occurrence_key)));
    let bodies=keys.iter().map(|k|BodyDraft{occurrence_key:k.clone(),explicitly_selected_reference:r.reference_occurrence.as_ref()==Some(k),
        translation_bounds_mm:None,rotation_bounds_rad:None,pivot_mm:None}).collect();
    // Local independent rows, treating other bodies as fixed solely for this
    // diagnostic. Unilateral and sliding hypotheses never count as bilateral.
    let mut datums=Vec::new();
    for k in &keys{
        let mut basis:Vec<Vec<f64>>=Vec::new();let mut ids=Vec::new();let mut old_rank=0;
        for c in contacts.iter().filter(|c|c.role==Role::BilateralLocator){
            if &c.a.face.occurrence_key!=k && &c.b.face.occurrence_key!=k{continue}
            basis.push(row(c,r.reference_origin_mm,scale).to_vec());
            let next=rank(&basis)?;
            if next>old_rank{ids.push(c.id.clone());old_rank=next;}else{basis.pop();}
        }
        datums.push(DatumHypothesis{occurrence_key:k.clone(),independent_locator_contact_ids:ids,
            local_normal_row_rank:old_rank,remaining_local_twist_dimensions:6-old_rank,
            caveat:"local bilateral candidate row independence with other bodies held fixed; not a datum reference frame or actual mobility"});
    }
    let (global,dof)=if let Some(fixed)=&r.reference_occurrence{
        let free:BTreeMap<_,_>=keys.iter().filter(|k|*k!=fixed).enumerate().map(|(i,k)|(k.clone(),i)).collect();
        if free.len()>32{(None,None)}else{
            let d=6*free.len();let mut rows=Vec::new();
            for c in contacts.iter().filter(|c|c.role==Role::BilateralLocator){
                let v=row(c,r.reference_origin_mm,scale);let mut j=vec![0.0;d];
                for (key,sign) in [(&c.a.face.occurrence_key,-1.0),(&c.b.face.occurrence_key,1.0)]{
                    if let Some(&i)=free.get(key){for k in 0..6{j[6*i+k]=sign*v[k]}}
                }rows.push(j);
            }(Some(rank(&rows)?),Some(d))
        }
    }else{(None,None)};
    let mut targets=Vec::new();let mut faces=BTreeSet::new();
    for c in &contacts{
        targets.push(TargetDraft{contact_id:c.id.clone(),a:c.a.face.clone(),b:c.b.face.clone(),
            kind:"fixed_uv_signed_normal_gap_hypothesis",nominal_mm:c.nominal_signed_gap_mm,
            lower_limit_mm:None,upper_limit_mm:None,functional_requirement:None});
        faces.insert((c.a.face.clone(),c.a.occt_tshape_id));faces.insert((c.b.face.clone(),c.b.occt_tshape_id));
    }
    let mut tolerances=Vec::new();
    for (face,id) in faces{
        let p=patches.iter().find(|p|p.key==face&&p.occt_tshape_id==id).ok_or("draft tolerance face not found")?;
        let mut categories=vec!["surface_profile"];
        match &p.patch.surface{Surface::Cone{..}=>categories.extend(["cone_size_or_angle","orientation"]),
            Surface::Sphere{..}=>categories.push("sphere_size"),
            Surface::Torus{..}=>categories.push("torus_radii"),Surface::Nurbs{..}=>{}}
        tolerances.push(ToleranceDraft{face,occt_tshape_id:id,category_hypotheses:categories,
            magnitude_mm:None,datum_system_id:None,process_distribution:None,engineering_evidence:None});
    }
    Ok(Draft{document_key:ranking.document_key,format:"parametric_no_pmi_draft_v1",model_id:ranking.model_id,
        training_data_id:ranking.training_data_id,reference_origin_mm:r.reference_origin_mm,reference_length_mm:scale,
        explicit_reference:r.reference_occurrence.clone(),search_incomplete:ranking.search_incomplete,
        omitted_search_pairs:ranking.omitted_pairs,pairs_without_retained_candidates:ranking.pairs_without_retained_candidates,root_pruned_pairs:ranking.root_pruned_pairs,eligible_search_pairs:ranking.eligible_pairs,
        omitted_draft_contacts:omitted,role_order:ai::ROLES,requires_engineering_confirmation:true,reviewer:None,source:None,
        reference_candidates:refs,bodies,proposed_contacts:contacts,review_queue,datum_hypotheses:datums,targets,
        tolerance_hypotheses:tolerances,graph:GraphDiagnostics{components,cycle_rank,bilateral_normal_row_rank:global,
            free_twist_dimensions:dof,remaining_bilateral_twist_dimensions:dof.zip(global).map(|(d,r)|d-r),
            rank_basis:"only non-abstained bilateral point-normal hypotheses; global rank requires explicit fixed occurrence and at most 32 free bodies; not verified mobility"}})
}
