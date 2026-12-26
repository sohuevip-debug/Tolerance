//! Candidate datum precedence and nominal GD&T applicability from ranked, finite
//! planar contacts. Geometry establishes compatibility, not design intent.
use crate::{gdt::{self,Datum,DatumSpec},mobility::cross,relations::dot,semantic::RankReport};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};

#[derive(Clone)]
struct Evidence{score:f64,matched:BTreeSet<FaceKey>}
const FACE_BUDGET:usize=16;
const FRAME_BUDGET:usize=128;
const ZONE_BUDGET:usize=64;
const ORTHO:f64=1e-10;

/// Each occurrence is considered independently. Primary/secondary ordering
/// is a heuristic based on rank and contact evidence; normal signs only
/// establish a right-handed coordinate frame.
pub fn build(scene:&ValidatedScene,rank:&RankReport)->Result<Value,String>{
    if rank.document_key!=scene.document_key{return Err("datum draft revision mismatch".into())}
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut groups=BTreeMap::<String,BTreeMap<FaceKey,Evidence>>::new();
    for r in &rank.candidates{
        if r.abstained||r.candidate.relation_kind!="finite_planar_contact"{continue}
        if !r.raw_score.is_finite(){return Err("nonfinite datum evidence score".into())}
        for (a,b) in [(&r.candidate.a,&r.candidate.b),(&r.candidate.b,&r.candidate.a)]{
            let f=faces.get(a).ok_or("unknown datum candidate")?;
            if !matches!(&f.surface,AnalyticSurface::Plane(_)){return Err("nonplanar contact datum".into())}
            let e=groups.entry(a.occurrence_key.clone()).or_default().entry(a.clone())
                .or_insert_with(||Evidence{score:r.raw_score,matched:BTreeSet::new()});
            e.score=e.score.max(r.raw_score);e.matched.insert(b.clone());
        }
    }
    let mut occurrence_faces=BTreeMap::<&str,Vec<_>>::new();
    for f in &scene.faces{occurrence_faces.entry(f.key.occurrence_key.as_str()).or_default().push(f);}
    let mut candidates=Vec::new();let mut uncovered=Vec::new();let mut omitted_faces=0;let mut omitted_frames=0;
    let mut checked_triples=0usize;
    let direction=|key:&FaceKey|->Result<[f64;3],String>{
        let f=faces.get(key).ok_or("unknown plane")?;
        match &f.surface{AnalyticSurface::Plane(p)=>Ok(p.normal),_=>Err("not plane".into())}
    };
    for (occ,entries) in &groups{
        let mut rows:Vec<_>=entries.iter().collect();
        rows.sort_by(|a,b|b.1.score.total_cmp(&a.1.score).then(b.1.matched.len().cmp(&a.1.matched.len())).then(a.0.cmp(b.0)));
        omitted_faces+=rows.len().saturating_sub(FACE_BUDGET);rows.truncate(FACE_BUDGET);
        let mut triples=Vec::new();
        // Sorted evidence defines only one of the possible datum precedences.
        for i in 0..rows.len(){for j in i+1..rows.len(){for k in j+1..rows.len(){
            checked_triples+=1;
            let(z,x,y)=(direction(rows[i].0)?,direction(rows[j].0)?,direction(rows[k].0)?);
            if dot(z,x).abs()>ORTHO||dot(z,y).abs()>ORTHO||dot(x,y).abs()>ORTHO{continue}
            let score=rows[i].1.score/3.+rows[j].1.score/3.+rows[k].1.score/3.;
            if !score.is_finite(){return Err("datum score overflow".into())}
            triples.push((score,i,j,k,dot(cross(z,x),y)<0.));
        }}}
        triples.sort_by(|a,b|b.0.total_cmp(&a.0).then((a.1,a.2,a.3).cmp(&(b.1,b.2,b.3))));
        if triples.is_empty(){uncovered.push(json!({"occurrence_key":occ,"reason":"no_strict_orthogonal_contact_triple_in_search_budget"}));continue}
        for (local_index,(score,i,j,k,reverse)) in triples.into_iter().enumerate(){
            if local_index>=3||candidates.len()>=FRAME_BUDGET{omitted_frames+=1;continue}
            let spec=DatumSpec{primary:Datum{face:rows[i].0.clone(),reverse_normal:false},
                secondary:Datum{face:rows[j].0.clone(),reverse_normal:false},
                tertiary:Datum{face:rows[k].0.clone(),reverse_normal:reverse}};
            let frame=gdt::nominal_frame(scene,&spec)?;
            let axes=[("x",frame.x),("y",frame.y),("z",frame.z)];
            let mut zones=Vec::new();let mut omitted_zones=0usize;
            if let Some(fs)=occurrence_faces.get(occ.as_str()){for f in fs{
                if [&spec.primary.face,&spec.secondary.face,&spec.tertiary.face].contains(&&f.key){continue}
                let zone=match &f.surface{
                    AnalyticSurface::Plane(p)=>axes.iter().find(|(_,n)|dot(*n,p.normal).abs()>=1.-ORTHO).map(|(axis,_)|
                        json!({"feature":f.key,"kind":"parallel_slab","alternative_zone":"plane_profile_fixed","datum_axis":axis,"tolerance_mm":null,"observations_required":true})),
                    AnalyticSurface::Cylinder(p)=>axes.iter().find(|(_,n)|dot(*n,p.axis_direction).abs()>=1.-ORTHO).map(|(axis,_)|
                        json!({"feature":f.key,"kind":"axis_position","alternative_zone":"axis_parallelism","nominal_axis_parallel_to":axis,"tolerance_mm":null,"observations_required":true})),
                    _=>None,
                };
                if let Some(z)=zone{if zones.len()<ZONE_BUDGET{zones.push(z)}else{omitted_zones+=1}}
            }}
            let evidence=[i,j,k].map(|q|json!({"face":rows[q].0,"best_relation_score":rows[q].1.score,"matched_faces":rows[q].1.matched}));
            candidates.push(json!({"occurrence_key":occ,"mean_relation_score":score,"datum":spec,"frame":frame,"evidence":evidence,
                "nominal_zone_candidates":zones,"omitted_zone_candidates":omitted_zones,
                "gdt_template":{"document_key":scene.document_key,"reviewer":"","datum":spec,"checks":[]},
                "requires_engineering_confirmation":true}));
        }
    }
    for occ in occurrence_faces.keys(){if !groups.contains_key(*occ){uncovered.push(json!({"occurrence_key":occ,"reason":"no_nonabstained_finite_planar_contact"}))}}
    Ok(json!({"document_key":scene.document_key,"candidates":candidates,"uncovered_occurrences":uncovered,
        "checked_triples":checked_triples,"omitted_contact_faces":omitted_faces,"omitted_frames":omitted_frames,
        "model_id":rank.model_id,"status":"nominal_datum_and_zone_hypotheses_not_confirmed_gdt",
        "limitations":"Strict orthogonal planar triples only; order and zone choice heuristic; no datum simulator, inferred tolerance, observation or inspection result"}))
}
