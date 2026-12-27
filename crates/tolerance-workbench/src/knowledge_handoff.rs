//! Link supplied standard/process rules to exact reviewed native faces; no
//! rule, characteristic, process/material/grade, or design limit is invented.
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::BTreeSet;
use tolerance_assembly::{parametric_propagation as prop,parametric_knowledge as knowledge};
pub(crate) fn fields(model:Value)->Result<(Value,Value),String>{
    let m:prop::Scenario=serde_json::from_value(model).map_err(|e|e.to_string())?;
    let mut keys=BTreeSet::new();
    for b in &m.bindings{keys.insert((b.face.clone(),b.occt_tshape_id));}
    for t in &m.measurements{
        keys.insert((t.a.face.clone(),t.a.occt_tshape_id));keys.insert((t.b.face.clone(),t.b.occt_tshape_id));
    }
    if keys.is_empty()||keys.len()>4096{return Err("invalid native knowledge query scope".into())}
    let mut occurrences=BTreeSet::new();let mut faces=Vec::new();let mut queries=Vec::new();
    for (i,(face,id)) in keys.into_iter().enumerate(){
        occurrences.insert(face.occurrence_key.clone());
        faces.push(json!({"face":face,"occt_tshape_id":id}));
        queries.push(json!({"face_index":i,"id":"","characteristic":null}));
    }
    let contexts:Vec<_>=occurrences.into_iter().map(|id|json!({"occurrence_key":id,"process":"","material":"","grade":""})).collect();
    Ok((json!({"document_key":m.assembly.document_key,"native_scope":faces}),
        json!({"catalog":{"id":"","revision":"","standard_rules":[],"process_rules":[]},"occurrences":contexts,"queries":queries})))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Query{face_index:usize,id:String,characteristic:knowledge::Characteristic}
pub(crate) fn compile(mut v:Value)->Result<Value,String>{
    let doc=v["document_key"].as_str().ok_or("missing knowledge revision")?.to_owned();
    let scope=v["native_scope"].as_array().ok_or("missing native query scope")?;
    let q:Vec<Query>=serde_json::from_value(v["queries"].clone()).map_err(|e|e.to_string())?;
    if !(1..=4096).contains(&q.len()){return Err("select explicit native characteristic queries".into())}
    let allowed:BTreeSet<_>=scope.iter().filter_map(|f|f["face"]["occurrence_key"].as_str()).collect();
    let mut seen=BTreeSet::new();
    let contexts=v["occurrences"].as_array().ok_or("missing process/material context")?;
    for c in contexts{
        let id=c["occurrence_key"].as_str().ok_or("missing occurrence identity")?;
        if !allowed.contains(id)||!seen.insert(id){return Err("context occurrence outside locked scope or duplicate".into())}
    }
    let mut queries=Vec::new();
    for q in q{
        let f=scope.get(q.face_index).ok_or("query face outside locked native scope")?;
        queries.push(json!({"id":q.id,"face":f["face"],"occt_tshape_id":f["occt_tshape_id"],"characteristic":q.characteristic}));
    }
    let context=json!({"document_key":doc,"occurrences":contexts});
    let m=v.as_object_mut().ok_or("invalid knowledge contract")?;
    m.remove("native_scope");m.remove("occurrences");m.insert("context".into(),context);m.insert("queries".into(),json!(queries));
    let _:knowledge::Request=serde_json::from_value(v.clone()).map_err(|e|e.to_string())?;Ok(v)
}
