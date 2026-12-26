//! Confirmed axial stack-up. Geometry generates nominal signed dimensions;
//! the engineer supplies measurement edges, contact assumptions and tolerance
//! limits. No inferred zero tolerance or inferred functional specification.
use super::{Datum, DatumGraph, DimensionalEdge};
use crate::relations::{aligned,dot,norm,sub};
use serde::Deserialize;
use std::collections::{BTreeMap,HashSet};
use tolerance_core::{analyze,AnalysisResult,Deviation,EvidenceSource};
use tolerance_drafton_bridge::{WorldPlane,exchange::{AnalyticSurface,FaceKey,ValidatedScene}};

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxialScenario {
    pub document_key: String,
    pub start: FaceKey,
    pub end: FaceKey,
    pub direction: [f64;3],
    pub edges: Vec<ConfirmedEdge>,
    pub acceptance_limits_mm: Option<(f64,f64)>,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConfirmedEdge {
    pub id: String,
    pub from: FaceKey,
    pub to: FaceKey,
    /// Explicit engineering decision: a cross-occurrence link is not
    /// approved simply because supporting surfaces are coplanar.
    pub confirmed_assembly_link: bool,
    pub lower_deviation_mm: f64,
    pub upper_deviation_mm: f64,
    pub independent_normal_sigma_mm: Option<f64>,
}
#[derive(Debug)]
pub struct AxialResult {
    pub chains: Vec<(super::ChainCandidate,AnalysisResult)>,
}
pub fn evaluate(scene:&ValidatedScene,s:&AxialScenario)->Result<AxialResult,String> {
    if s.document_key!=scene.document_key {return Err("scenario document key mismatch".into())}
    let n=norm(s.direction);
    if !n.is_finite()||n<1e-14||s.edges.is_empty()||s.edges.len()>10_000 {return Err("invalid axial scenario".into())}
    let axis=s.direction.map(|v|v/n);
    let mut plane_map:BTreeMap<FaceKey,(&WorldPlane,String)>=BTreeMap::new();
    let mut graph=DatumGraph::new();
    for (i,f) in scene.faces.iter().enumerate() {
        let AnalyticSurface::Plane(p)=&f.surface else {continue};
        if !aligned(p.normal,axis,1e-8) {continue}
        let id=format!("face-{i}");
        graph.insert_datum(Datum{id:id.clone(),occurrence_key:f.key.occurrence_key.clone(),geometry_id:f.key.geometry_id,topology_id:Some(f.key.topology_id)}).map_err(|e|format!("{e:?}"))?;
        plane_map.insert(f.key.clone(),(p,id));
    }
    let get=|key:&FaceKey| plane_map.get(key).ok_or_else(||format!("missing exact axial plane: {key:?}"));
    let (start,start_id)=get(&s.start)?;
    let (end,end_id)=get(&s.end)?;
    let mut unique_pairs=HashSet::new();
    for e in &s.edges {
        let (a,a_id)=get(&e.from)?;
        let (b,b_id)=get(&e.to)?;
        let pair=if e.from<e.to {(&e.from,&e.to)} else {(&e.to,&e.from)};
        if !unique_pairs.insert(pair) {return Err("duplicate physical edge".into())}
        if e.from.occurrence_key!=e.to.occurrence_key&&!e.confirmed_assembly_link {return Err(format!("unconfirmed assembly link: {}",e.id))}
        graph.insert_edge(DimensionalEdge{id:e.id.clone(),from:a_id.clone(),to:b_id.clone(),
            nominal_mm:dot(axis,sub(b.point_mm,a.point_mm)),
            deviation:Deviation{lower_mm:e.lower_deviation_mm,upper_mm:e.upper_deviation_mm},
            evidence:EvidenceSource::UserConfirmed,independent_normal_sigma_mm:e.independent_normal_sigma_mm}).map_err(|e|format!("{e:?}"))?;
    }
    let target=dot(axis,sub(end.point_mm,start.point_mm));
    let mut chains=vec![];
    // Candidate paths are bounded, not an exhaustive graph proof.
    for mut candidate in graph.chains(start_id,end_id,128,32).map_err(|e|format!("{e:?}"))? {
        if !graph.validate_candidate(&candidate) {return Err("candidate witness mismatch".into())}
        candidate.stackup.acceptance_limits_mm=s.acceptance_limits_mm;
        let result=analyze(&candidate.stackup).map_err(|e|format!("{e:?}"))?;
        if (result.nominal_mm-target).abs()>1e-8*(1.+target.abs()) {return Err("nominal path closure failed".into())}
        chains.push((candidate,result));
    }
    if chains.is_empty() {return Err("no confirmed chain to selected target".into())}
    Ok(AxialResult{chains})
}
