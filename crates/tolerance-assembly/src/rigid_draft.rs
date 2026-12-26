//! Component-wise nonlinear assembly request drafts from the existing ranked
//! graph. Retain all non-abstained relation hypotheses in each supported
//! component, including graph chords; do not select a spanning tree as mates.
use serde_json::{json,Value};
use std::collections::BTreeMap;
pub fn build(document:&str,network:&Value)->Result<Value,String>{
    if network["document_key"].as_str()!=Some(document){return Err("rigid draft revision mismatch".into())}
    let nodes=network["nodes"].as_array().ok_or("missing network nodes")?;
    let edges=network["edges"].as_array().ok_or("missing network edges")?;
    let mut index=BTreeMap::<&str,u64>::new();let mut groups=BTreeMap::<u64,Vec<&str>>::new();
    for n in nodes{
        let name=n["occurrence_key"].as_str().ok_or("unknown occurrence")?;
        let id=n["component"].as_u64().ok_or("unknown component")?;
        if index.insert(name,id).is_some(){return Err("duplicate occurrence".into())}
        groups.entry(id).or_default().push(name);
    }
    let mut links=BTreeMap::<u64,Vec<&Value>>::new();
    for e in edges{
        if e["abstained"].as_bool()!=Some(false){continue}
        let a=e["a"]["occurrence_key"].as_str().ok_or("missing edge endpoint")?;
        let b=e["b"]["occurrence_key"].as_str().ok_or("missing edge endpoint")?;
        let id=*index.get(a).ok_or("unknown source occurrence")?;
        if index.get(b)!=Some(&id){return Err("network component disagreement".into())}
        links.entry(id).or_default().push(e);
    }
    let mut candidates=Vec::new();let mut omitted=Vec::new();
    for (id,parts) in groups{
        let relations=links.remove(&id).unwrap_or_default();
        if relations.is_empty(){continue}
        if parts.len()>16||relations.len()>128||candidates.len()>=32{
            omitted.push(json!({"component":id,"parts":parts.len(),"relations":relations.len(),"reason":"rigid solver component or output budget"}));continue
        }
        let mut mates=Vec::new();
        for e in &relations{
            let m=match e["kind"].as_str(){
                Some("finite_planar_contact")=>json!({"kind":"planar","a":e["a"],"b":e["b"],"gap_limits_mm":null,"min_projected_overlap_mm2":null}),
                Some("finite_cylindrical_fit_hole_then_shaft")=>json!({"kind":"cylinder","hole":e["a"],"shaft":e["b"],
                    "hole_radius_delta_mm":null,"shaft_radius_delta_mm":null,"min_radial_clearance_mm":null,"min_axial_overlap_mm":null}),
                _=>return Err("unknown rigid relation type".into()),
            };mates.push(m);
        }
        let draft_parts:Vec<_>=parts.iter().map(|p|json!({"occurrence_key":p,"pivot_mm":null,"initial_translation_mm":[0.,0.,0.],
            "initial_rotation_rad":[0.,0.,0.],"translation_bounds_mm":null,"rotation_bounds_rad":null})).collect();
        let template=json!({"document_key":document,"reviewer":"","source":"","parts":draft_parts,"mates":mates,
                "rotation_scale_mm":null,"residual_mm":null,"parallel_tolerance_rad":null,"max_iterations":null});
        let quality=json!({"assembly":template,"variables":[],"bindings":[],"measurements":[],"process":null,"sensitivity_steps":null});
        candidates.push(json!({"component":id,"occurrences":parts,"relations":relations,"requires_engineering_confirmation":true,
            "rigid_template":template,"quality_template":quality,
            "optimization_template":{"quality":quality,"policy":{"reviewer":"","cost_model_source":"","currency":"","confirmed_additive_costs":false,
                "confirmed_affine_process_assumption":false,"screen_outside_manufacturing_interval":false,"fixed_cost_per_attempt":null,
                "reject_disposition_cost_per_attempt":null,"minimum_verified_pass_fraction":null,"maximum_combinations":null,"variables":[]}}}));
    }
    Ok(json!({"document_key":document,"candidates":candidates,"omitted_components":omitted,
        "status":"unconfirmed_rigid_contact_component_drafts",
        "limitations":"All non-abstained component links are hypotheses; the reviewer must remove invalid mates, assign at least one fixed occurrence, set real size deviations and bounds, and confirm source. No automatic physical constraints or collision verdict."}))
}
