//! Contracts between existing dimensional quality, risk, uncertainty and
//! replay engines. No new statistical model, failure classifier or tolerance.
use serde_json::{json,Value};
use tolerance_assembly::{parametric_propagation as prop,parametric_quality as quality,
    parametric_risk as risk,parametric_process_uncertainty as uncertainty};
fn parse<T:serde::de::DeserializeOwned>(v:&Value)->Result<T,String>{serde_json::from_value(v.clone()).map_err(|e|e.to_string())}
pub(crate) fn fields(mut model:Value)->Result<(Value,Value),String>{
    let m:prop::Scenario=parse(&model)?;
    if m.variables.is_empty()||m.measurements.is_empty(){return Err("quality requires reviewed manufacturing variables and functional dimensions".into())}
    model["cases"]=json!([]);model["continuation"]=json!(false);
    Ok((json!({"model":model}),json!({"process":null,"nominal_warm_start":null,"max_trace_records":null})))
}
pub(crate) fn risk_fields(source:Value)->Result<(Value,Value),String>{
    let q:quality::Scenario=parse(&source)?;
    let targets:Vec<_>=q.model.measurements.iter().map(|m|json!({"measurement_id":m.id,"minimum_pass_fraction":null,"minimum_measured_cpk":null})).collect();
    Ok((json!({"quality":source}),json!({"targets":targets,"minimum_joint_pass_fraction":null,"maximum_unknown_fraction":null,"capability_data":[]})))
}
pub(crate) fn uncertainty_fields(source:Value)->Result<(Value,Value),String>{
    let q:quality::Scenario=parse(&source)?;
    let mut model=source["model"].clone();model["cases"]=json!([]);model["continuation"]=json!(false);
    let targets:Vec<_>=q.model.measurements.iter().map(|m|json!({"measurement_id":m.id,"minimum_pass_fraction":null})).collect();
    Ok((json!({"model":model,"source_process":source["process"],"nominal_warm_start":q.nominal_warm_start}),
        json!({"source_process_evidence":"","alternatives":[{"id":"","engineering_evidence":"","process":null}],
        "targets":targets,"minimum_joint_pass_fraction":null,"max_unknown_fraction":null,"max_trace_records_per_model":null,"max_total_records":null})))
}
pub(crate) fn compile_uncertainty(mut value:Value)->Result<Value,String>{
    let evidence=value["source_process_evidence"].as_str().filter(|s|!s.trim().is_empty()).ok_or("document the original process hypothesis")?;
    let mut alternatives=value["alternatives"].as_array().cloned().ok_or("provide separately sourced alternative process hypotheses")?;
    if !(1..=15).contains(&alternatives.len())||alternatives.iter().any(|a|a["id"].as_str()==Some("source-process")){
        return Err("provide 1–15 distinct additional process hypotheses; source-process is reserved".into())
    }
    alternatives.insert(0,json!({"id":"source-process","engineering_evidence":evidence,"process":value["source_process"]}));
    let m=value.as_object_mut().ok_or("invalid uncertainty contract")?;
    m.remove("source_process_evidence");m.remove("source_process");m.insert("alternatives".into(),json!(alternatives));
    let _:uncertainty::Request=parse(&value)?;Ok(value)
}
/// Exact trace population from an existing report, retaining omitted and
/// out-of-domain evidence counts. No synthetic failure records.
fn replay_rows(q:&Value,model:&prop::Scenario)->Result<Value,String>{
    let traces=q["traces"].as_array().ok_or("missing retained process traces")?;
    let order=q["variable_order"].as_array().ok_or("missing quality variable order")?;
    if order.len()!=model.variables.len()||order.iter().zip(&model.variables).any(|(id,v)|id.as_str()!=Some(v.id.as_str())){
        return Err("trace variable order differs from reviewed model".into())
    }
    let limit=q["process"]["records"].as_u64().ok_or("missing process record count")?;
    let mut retained=Vec::new();let mut outside=0;let mut seen=std::collections::BTreeSet::new();
    for t in traces{
        let i=t["record_index"].as_u64().ok_or("missing trace record index")?;
        if i>=limit||!seen.insert(i){return Err("invalid or duplicate trace record index".into())}
        let values=t["values"].as_array().ok_or("missing signed trace values")?;
        if values.len()!=model.variables.len(){return Err("trace offset vector size mismatch".into())}
        let inside=values.iter().zip(&model.variables).all(|(x,v)|x.as_f64().is_some_and(|x|x.is_finite()&&x>=v.lower&&x<=v.upper));
        if !inside{outside+=1;continue}
        if t["classification"].as_str()==Some("outside_reviewed_manufacturing_domain"){return Err("trace domain classification mismatch".into())}
        retained.push(t.clone());
    }
    Ok(json!({"eligible_traces":retained,"retained_outside_domain":outside,"omitted_trace_records":q["omitted_trace_records"],"record_count":limit}))
}
pub(crate) fn replay_fields(source:Value,payload:&Value,kind:&str)->Result<(Value,Value),String>{
    let (model,warm,populations)=match kind{
        "quality"|"risk"=>{
            let (quality,report)=if kind=="risk"{let _:risk::Request=parse(&source)?;(&source["quality"],&payload["quality"])}
                else{(&source,payload)};
            let q:quality::Scenario=parse(quality)?;
            let mut p=replay_rows(report,&q.model)?;p["id"]=json!("source-process");
            (quality["model"].clone(),q.nominal_warm_start,vec![p])
        }
        "uncertainty"=>{
            let r:uncertainty::Request=parse(&source)?;
            let rows=payload["alternatives"].as_array().ok_or("missing uncertainty population reports")?;
            let mut p=Vec::new();
            if rows.len()!=r.alternatives.len(){return Err("uncertainty population inventory changed".into())}
            for a in &r.alternatives{
                let report=rows.iter().find(|q|q["id"].as_str()==Some(a.id.as_str())).ok_or("unknown uncertainty alternative")?;
                let mut row=replay_rows(&report["quality"],&r.model)?;row["id"]=json!(a.id);p.push(row);
            }
            (source["model"].clone(),r.nominal_warm_start,p)
        }
        _=>return Err("unsupported process review replay".into()),
    };
    if !populations.iter().any(|p|p["eligible_traces"].as_array().is_some_and(|a|!a.is_empty())){
        return Err("no retained in-domain diagnostic trace; outside-domain records cannot be replayed without independent model revision".into())
    }
    Ok((json!({"model":model,"nominal_warm_start":warm,"populations":populations}),
        json!({"population_id":if kind=="uncertainty"{""}else{"source-process"},"record_index":null,"replay_id":"","engineering_source":"","expected":[]})))
}
pub(crate) fn compile_replay(mut value:Value)->Result<Value,String>{
    let id=value["population_id"].as_str().ok_or("select the process population")?;
    let index=value["record_index"].as_u64().ok_or("select a retained diagnostic record index")?;
    let row=value["populations"].as_array().and_then(|a|a.iter().find(|v|v["id"].as_str()==Some(id)))
        .and_then(|p|p["eligible_traces"].as_array()).and_then(|a|a.iter().find(|t|t["record_index"].as_u64()==Some(index)))
        .ok_or("unknown, omitted or outside-domain record cannot be replayed")?;
    let offsets=row["values"].clone();let case_id=format!("quality/{id}/{index}");
    let m=value.as_object_mut().ok_or("invalid replay contract")?;
    m.remove("populations");m.remove("population_id");m.remove("record_index");
    m.insert("case_id".into(),json!(case_id));m.insert("values".into(),offsets);
    let _:tolerance_assembly::parametric_replay::Request=parse(&value)?;Ok(value)
}
