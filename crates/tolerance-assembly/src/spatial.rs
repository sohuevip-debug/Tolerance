//! Bind explicit SDT measurement points to verified analytic B-Rep support faces.
//! Support-surface membership is NOT trimmed-face or mechanical-contact evidence.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::sdt;
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
use crate::relations::{dot,sub,norm};
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Binding{
    pub measurement_id:String,pub a:FaceKey,pub b:FaceKey,pub confirmed:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub bindings:Vec<Binding>,pub model:sdt::Scenario,
}
pub fn evaluate(scene:&ValidatedScene,s:&Scenario)->Result<sdt::Report,String>{
    if scene.document_key!=s.document_key||s.reviewer.trim().is_empty()||s.bindings.len()!=s.model.measurements.len(){
        return Err("stale spatial scenario or incomplete binding".into())
    }
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let measurements:BTreeMap<_,_>=s.model.measurements.iter().map(|m|(m.id.as_str(),m)).collect();
    let mut ids=BTreeSet::new();
    for b in &s.bindings{
        if !b.confirmed||b.a==b.b||!ids.insert(&b.measurement_id){return Err("unconfirmed or duplicate spatial binding".into())}
        let m=measurements.get(b.measurement_id.as_str()).ok_or("unknown bound measurement")?;
        for (key,p) in [(&b.a,m.point_a_mm),(&b.b,m.point_b_mm)]{
            let f=faces.get(key).ok_or("unknown exact spatial face")?;
            let distance=match &f.surface{
                AnalyticSurface::Plane(q)=>dot(sub(p,q.point_mm),q.normal).abs(),
                AnalyticSurface::Cylinder(q)=>{
                    let delta=sub(p,q.axis_point_mm);let axial=dot(delta,q.axis_direction);
                    (norm(std::array::from_fn(|j|delta[j]-axial*q.axis_direction[j]))-q.radius_mm).abs()
                }
            };
            if !distance.is_finite()||distance>f.geometric_error_mm.max(1e-9){return Err("measurement point not on exact support surface".into())}
        }
    }
    sdt::evaluate(&s.model)
}
