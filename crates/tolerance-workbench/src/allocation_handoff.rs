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

/// Bridge a dimensional catalog screening into a new GD&T acquisition plan.
/// The reviewed joint/pattern definitions are a separate stamped source;
/// previous point/axis observations are not transferred to new records.
pub(crate) fn gdt_plan_fields(project:&super::Project,allocation_report:&Report,source:Value,support_job:super::Job)->Result<(Value,Value),String>{
    use crate::gdt_handoff::{self,Evidence};
    use tolerance_assembly::{parametric_joint_gdt as joint,parametric_joint_pattern as pattern};
    let a:allocation::Request=parse(&source)?;
    let support=gdt_handoff::current(project,support_job)?;
    if allocation_report.document_key!=support.document_key||allocation_report.executable!=support.executable||
        allocation_report.inputs.get(..3)!=support.inputs.get(..3){return Err("allocation and GD&T source geometry or executable differs".into())}
    let mut request=gdt_handoff::source_request(support)?;
    let pattern_mode=support_job==super::Job::ParametricJointPattern;
    if pattern_mode{let _:pattern::Request=parse(&request)?;}else{let _:joint::Request=parse(&request)?;}
    let j=if pattern_mode{&mut request["analysis"]}else{&mut request};
    j["model"]["cases"]=json!([]);j["model"]["continuation"]=json!(false);j["observations"]=json!([]);
    if j["model"]!=source["model"]{return Err("allocation and GD&T dimensional models differ after removal of old cases; re-establish the same reviewed model".into())}
    let joint:joint::Request=parse(j)?;
    let mut targets:Vec<_>=joint.model.measurements.iter().map(|m|json!({"kind":"dimension","id":m.id,"minimum_pass_fraction":null})).collect();
    targets.extend(joint.checks.iter().map(|c|json!({"kind":"zone","id":c.id,"minimum_pass_fraction":null})));
    if pattern_mode{
        let p:pattern::Request=parse(&request)?;
        targets.extend(p.patterns.iter().map(|g|json!({"kind":"pattern","id":g.id,"minimum_pass_fraction":null})));
    }
    let rows=allocation_report.payload["alternatives"].as_array().ok_or("missing discrete alternatives")?;
    let baseline=allocation_report.payload["baseline_index"].as_u64().ok_or("missing allocation baseline")?;
    if !(2..=256).contains(&rows.len()){return Err("need at least two evaluated discrete configurations".into())}
    let mut options=Vec::new();let mut seen=std::collections::BTreeSet::new();
    for row in rows{
        let idx=row["index"].as_u64().ok_or("invalid allocation option index")?;
        let choices=row["choices"].as_array().ok_or("missing evaluated catalog choices")?;
        if !seen.insert(idx)||choices.len()!=a.catalogs.len(){return Err("invalid evaluated option inventory".into())}
        let mut ids=Vec::new();
        for (choice,catalog) in choices.iter().zip(&a.catalogs){
            let level:allocation::Level=parse(&choice["level"])?;
            let original=catalog.levels.iter().find(|l|l.id==level.id).ok_or("reported choice outside fixed catalog")?;
            if choice["variable_id"].as_str()!=Some(catalog.variable_id.as_str())||
                serde_json::to_value(original).map_err(|e|e.to_string())?!=choice["level"]{
                return Err("reported level does not match reviewed catalog".into())
            }
            ids.push(level.id);
        }
        options.push(json!({"index":idx,"level_ids":ids,"dimensional_sample_policy_met":row["meets_sample_policy"],
            "dimensional_pass_fraction_bounds":row["joint_pass_fraction_bounds"],"catalog_cost_per_unit":row["total_cost_per_unit"]}));
    }
    if !seen.contains(&baseline){return Err("missing baseline option".into())}
    let identity=Evidence{document_key:support.document_key.clone(),report_sha256:super::report_hash(support)?,inputs:support.inputs.clone(),executable:support.executable.clone()};
    if !project.report_is_current(support)?{return Err("GD&T source changed during preparation".into())}
    let kind=if pattern_mode{"pattern"}else{"individual"};
    Ok((json!({"analysis":{"kind":kind,"request":request},"process":source["process"],"catalogs":source["catalogs"],
        "cost_unit":a.policy.cost_unit,"allocation_baseline_index":baseline,"evaluated_options":options,"support_evidence":identity}),
        json!({"candidates":[{"id":"","option_index":baseline,"process_evidence":"","cost_evidence":"","base_recurring_cost_per_started_unit":null,"setup_cost_per_lot":null},
            {"id":"","option_index":null,"process_evidence":"","cost_evidence":"","base_recurring_cost_per_started_unit":null,"setup_cost_per_lot":null}],
            "baseline_route_id":"","planner":"","planning_evidence":"","lot_size":null,"objective":null,
            "minimum_joint_pass_fraction":null,"maximum_unknown_fraction":null,"targets":targets,"maximum_records_per_candidate":null})))
}
#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct CandidateSelection{
    id:String,option_index:u64,process_evidence:String,cost_evidence:String,
    base_recurring_cost_per_started_unit:f64,setup_cost_per_lot:f64,
}
pub(crate) fn compile_gdt_plan(mut v:Value)->Result<Value,String>{
    let baseline=v["allocation_baseline_index"].as_u64().ok_or("missing allocation baseline")?;
    let route_id=v["baseline_route_id"].as_str().ok_or("missing baseline route ID")?;
    let selections:Vec<CandidateSelection>=parse(&v["candidates"])?;
    if !(2..=16).contains(&selections.len()){return Err("select 2–16 evaluated catalog combinations".into())}
    let options=v["evaluated_options"].as_array().ok_or("missing evaluated choices")?;
    let mut seen=std::collections::BTreeSet::new();let mut ids=std::collections::BTreeSet::new();
    let mut candidates=Vec::new();let mut found=false;
    for c in selections{
        if c.id.trim().is_empty()||!ids.insert(c.id.clone())||!seen.insert(c.option_index){return Err("duplicate or blank acquisition route/configuration".into())}
        if c.id==route_id{if c.option_index!=baseline{return Err("baseline route must identify the original scale-one combination".into())}found=true;}
        let option=options.iter().find(|r|r["index"].as_u64()==Some(c.option_index)).ok_or("unknown evaluated catalog option")?;
        candidates.push(json!({"id":c.id,"level_ids":option["level_ids"],"process_evidence":c.process_evidence,"cost_evidence":c.cost_evidence,
            "base_recurring_cost_per_started_unit":c.base_recurring_cost_per_started_unit,"setup_cost_per_lot":c.setup_cost_per_lot}));
    }
    if !found{return Err("include the original allocation baseline as an acquisition route".into())}
    let m=v.as_object_mut().ok_or("invalid GD&T plan contract")?;
    m.remove("allocation_baseline_index");m.remove("evaluated_options");m.remove("support_evidence");
    m.insert("candidates".into(),json!(candidates));
    let _:tolerance_assembly::parametric_gdt_process_plan::Request=parse(&v)?;Ok(v)
}

pub(crate) fn route_fields(model:Value)->Result<(Value,Value),String>{
    let (locked,editable)=fields(model,None,false)?;
    let route=json!({"id":"","process_evidence":"","cost_evidence":"","base_cost_per_started_unit":null,
        "setup_cost_per_lot":null,"process":null,"catalogs":editable["catalogs"]});
    Ok((locked,json!({"routes":[route.clone(),route],"allocation_policy":editable["policy"],"lot_size":null,"objective":null,
        "baseline_route_id":"","comparability_evidence":"","max_total_combinations":null})))
}
