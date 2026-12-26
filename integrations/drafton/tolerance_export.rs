//! Drafton-side source adapter for exchange v1. Install as a module in
//! Drafton, NOT in the Tolerance workspace. No parser or OCCT re-read.
//! Requires the already imported Document, ConsumedScene and canonical
//! ExactGeometryBundle from the same document revision.
use cad_ir::{Document,GeometryData,topology::SurfaceGeometry};
use cad_ir_consumer::{ConsumedScene,ConsumedModelRef};
use crate::exact_geometry::ExactGeometryBundle;
use serde_json::{json,Value};
use std::collections::HashSet;

pub fn build_exchange(document_key:&str,doc:&Document,scene:&ConsumedScene,bundle:&ExactGeometryBundle)->Result<Value,String>{
    if document_key.trim().is_empty(){return Err("document revision key required".into())}
    let mut rows=Vec::new();
    let mut diagnostics=scene.diagnostics.clone();
    diagnostics.extend(bundle.notes.iter().cloned());
    let mut occurrence_keys=HashSet::new();
    for placed in &scene.exact_geometries {
        // Stable document-scoped instance key. Definitions are not instances.
        let key=match placed.identity {
            ConsumedModelRef::Node{node_id,..}=>format!("node/{}",node_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,..}=>format!("occurrence/{}",occurrence_id.0),
        };
        let key=format!("{key}/geometry/{}",placed.geometry_id.0);
        if !occurrence_keys.insert(key.clone()){return Err(format!("duplicate placed record {key}"))}
        if placed.viewport_model_index.and_then(|idx|scene.models.get(idx)).is_some_and(|model|model.suppressed){
            diagnostics.push(format!("{key}: suppressed occurrence skipped"));continue
        }
        let Some(entry)=bundle.entries.get(&placed.geometry_id) else {
            diagnostics.push(format!("{key}: exact geometry unavailable"));continue
        };
        if !entry.capabilities.exact_solid||!entry.capabilities.complete_topology||!entry.capabilities.face_identity_map||
            entry.capabilities.display_mesh_only {
            diagnostics.push(format!("{key}: exact solid/topology mapping unavailable"));continue
        }
        let Some(geometry)=doc.geometries.get(&placed.geometry_id) else {return Err(format!("{key}: missing geometry"))};
        let brep=match &geometry.data {
            GeometryData::BRep(brep)|GeometryData::Hybrid{brep,..}=>brep,
            _=>{diagnostics.push(format!("{key}: no canonical B-Rep descriptors"));continue}
        };
        if !placed.world_transform.is_affine(){return Err(format!("{key}: invalid placement"))}
        let mut ids=HashSet::new();
        let mut faces=Vec::new();
        for face in &brep.faces {
            let Some(&occt_id)=entry.occt_face_ids.get(&face.id) else {return Err(format!("{key}: missing face witness {}",face.id.0))};
            if !ids.insert(occt_id){return Err(format!("{key}: ambiguous reverse face mapping"))}
            let surface=match &face.surface {
                SurfaceGeometry::Plane{origin,normal}=>json!({"kind":"plane","point":origin.0,"normal":normal.0}),
                SurfaceGeometry::Cylinder{origin,axis,radius}=>json!({"kind":"cylinder","axis_point":origin.0,"axis":axis.0,"radius":radius}),
                _=>continue,
            };
            faces.push(json!({"topology_id":face.id.0,"occt_tshape_id":occt_id,"geometry_tolerance":face.tolerance,"surface":surface}));
        }
        rows.push(json!({"occurrence_key":key,"geometry_id":placed.geometry_id.0,
            "scale_to_mm":placed.unit_scale_to_mm,"world_from_local":placed.world_transform.matrix,
            "exact_solid":true,"complete_topology":true,"faces":faces}));
    }
    Ok(json!({"schema_version":1,"document_key":document_key,"producer":"Drafton canonical CAD-IR + verified exact bundle",
        "occurrences":rows,"diagnostics":diagnostics}))
}
