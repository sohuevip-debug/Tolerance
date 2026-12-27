//! Workbench contracts for existing dimensional allocation engines.
//! No alternative solver and no conversion of process scales into tolerances.
use super::Report;
use serde_json::{json,Value};
use tolerance_assembly::{parametric_propagation as prop,parametric_allocation as allocation,
    parametric_continuous_allocation as continuous,parametric_allocation_compare as compare};

fn parse<T:serde::de::DeserializeOwned>(v:&Value)->Result<T,String>{
    serde_json::from_value(v.clone()).map_err(|e|e.to_string())
}
pub(crate) fn fields(mut model:Value,process:Option<Value>,continuous:bool)->Result<(Value,Value),String>{
    let m:prop::Scenario=parse(&model)?;
    if m.variables.is_empty()||m.measurements.is_empty(){return Err("allocation requires reviewed manufacturing variables and dimensional targets".into())}
    let targets:Vec<_>=m.measurements.iter().map(|t|json!({"measurement_id":t.id,"minimum_pass_fraction":null})).collect();
    let mut editable=json!({"policy":{"cost_unit":"","minimum_joint_pass_fraction":null,"max_unknown_fraction":null,
        "targets":targets,"max_combinations":null,"max_records":null,"nominal_warm_start":null}});
    // Existing optimizers use independent records with an optional common
    // nominal seed; old explicit cases are never reused as observations.
    model["cases"]=json!([]);model["continuation"]=json!(false);
    let mut locked=json!({"model":model});
    if let Some(p)=process{locked["process"]=p;}else{editable["process"]=Value::Null;}
    if continuous{
        let curves:Vec<_>=m.variables.iter().map(|v|json!({"variable_id":v.id,"engineering_evidence":"","knots":[{"offset_scale":1.0,"cost_per_unit":null}]})).collect();
        editable["curves"]=json!(curves);editable["initial_step_fraction"]=Value::Null;editable["minimum_step_fraction"]=Value::Null;editable["max_rounds"]=Value::Null;
    }else{
        let catalogs:Vec<_>=m.variables.iter().map(|v|json!({"variable_id":v.id,"levels":[{"id":"","offset_scale":1.0,"cost_per_unit":null,"engineering_evidence":""}]})).collect();
        editable["catalogs"]=json!(catalogs);
    }
    Ok((locked,editable))
}
pub(crate) fn comparison_fields(source:Value,report:&Report,is_continuous:bool)->Result<(Value,Value),String>{
    if is_continuous{let _:continuous::Request=parse(&source)?;}else{let _:allocation::Request=parse(&source)?;}
    let rows=report.payload[if is_continuous{"evaluations"}else{"alternatives"}].as_array().ok_or("missing allocation alternatives")?;
    let baseline=report.payload["baseline_index"].as_u64().ok_or("missing baseline index")?;
    if rows.len()<2||rows.len()>256{return Err("no bounded allocation comparison inventory".into())}
    let mut choices=Vec::new();let mut seen=std::collections::BTreeSet::new();
    for r in rows{
        let index=r["index"].as_u64().ok_or("missing option identity")?;
        if !seen.insert(index){return Err("duplicate allocation alternative".into())}
        let levels=r["choices"].as_array().ok_or("missing evaluated offset choices")?;
        choices.push(json!({"index":index,"choices":levels,"meets_sample_policy":r["meets_sample_policy"],
            "joint_pass_fraction_bounds":r["joint_pass_fraction_bounds"],"total_cost_per_unit":r["total_cost_per_unit"]}));
    }
    if !seen.contains(&baseline){return Err("baseline not present in allocation report".into())}
    Ok((json!({"model":source["model"],"process":source["process"],"policy":source["policy"],"baseline_index":baseline,
        "evaluated_choices":choices}),json!({"candidate_index":null,"comparison_id":"","reviewer":"","evidence":"","max_transition_examples":null})))
}
/// Construct a paired comparison using only the selected evaluated choices.
pub(crate) fn compile_comparison(mut v:Value)->Result<Value,String>{
    let baseline=v["baseline_index"].as_u64().ok_or("missing baseline")?;
    let candidate=v["candidate_index"].as_u64().ok_or("explicitly select an evaluated allocation candidate index")?;
    if baseline==candidate{return Err("select a distinct alternative for paired comparison".into())}
    let rows=v["evaluated_choices"].as_array().ok_or("missing evaluated choices")?;
    let get=|i|rows.iter().find(|r|r["index"].as_u64()==Some(i)).and_then(|r|r["choices"].as_array()).ok_or("unknown evaluated candidate");
    let a=get(baseline)?;let b=get(candidate)?;
    if a.len()!=b.len()||a.is_empty(){return Err("allocation choice inventory mismatch".into())}
    let mut changes=Vec::new();
    for (x,y) in a.iter().zip(b){
        if x["variable_id"]!=y["variable_id"]||x["reviewed_domain"]!=y["reviewed_domain"]{return Err("allocation variable/domain mismatch".into())}
        changes.push(json!({"variable_id":x["variable_id"],"before":x["level"],"after":y["level"]}));
    }
    let m=v.as_object_mut().ok_or("invalid comparison contract")?;
    m.remove("baseline_index");m.remove("candidate_index");m.remove("evaluated_choices");
    m.insert("changes".into(),json!(changes));
    let _:compare::Request=parse(&v)?;Ok(v)
}
pub(crate) fn review_fields(source:Value)->Result<(Value,Value),String>{
    let r:compare::Request=parse(&source)?;
    let rows:Vec<_>=r.changes.iter().map(|c|json!({"variable_id":c.variable_id,
        "expected_before_level_id":c.before.id,"expected_after_level_id":c.after.id,
        "expected_before_scale":c.before.offset_scale,"expected_after_scale":c.after.offset_scale,
        "expected_before_cost_per_unit":c.before.cost_per_unit,"expected_after_cost_per_unit":c.after.cost_per_unit,"evidence":""})).collect();
    Ok((json!({"comparison":source}),json!({"review":{"expected_document_key":r.model.assembly.document_key,
        "expected_comparison_id":r.comparison_id,"reviewer":"","source":"","decisions":rows,
        "maximum_after_cost_per_unit":null,"minimum_paired_joint_pass_change":null,"maximum_observed_joint_regressions":null,
        "acknowledge_sample_only":false,"requested_revision":null}})))
}
