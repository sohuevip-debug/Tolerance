//! Engineering review of an existing dimensional sensitivity result.
//! Screening uses the reported stable two-scale slope only within its
//! symmetric reviewed probe interval. No new nonlinear solve or GD&T slope.
use super::{gdt_handoff,report_hash,Job,Project,Report};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_assembly::parametric_joint_sensitivity as sensitivity;
use tolerance_drafton_bridge::exchange::FaceKey;

#[derive(Debug,Deserialize)]
struct Column{variable_id:String,unit:String,signed_bounds:[f64;2],step:Option<f64>,status:String}
#[derive(Debug,Deserialize)]
struct Cell{variable_id:String,unit:String,stable_slope_mm_per_unit:Option<f64>,screening_status:String,bound_faces:Vec<FaceKey>}
#[derive(Debug,Deserialize)]
struct Target{measurement_id:String,nominal_mm:f64,limits_mm:[f64;2],cells:Vec<Cell>}
#[derive(Debug,Deserialize)]
struct Matrix{columns:Vec<Column>,targets:Vec<Target>}
#[derive(Clone,Copy,Debug,Serialize,PartialEq,Eq)]
#[serde(rename_all="snake_case")]
enum Status{LinearInterval,NoLinearOffsetInProbe,UnresolvedOrUnprobed}
#[derive(Debug,Serialize)]
struct TargetScreen{
    measurement_id:String,nominal_mm:f64,limits_mm:[f64;2],nominal_condition:&'static str,
    slope_mm_per_unit:Option<f64>,screening_status:String,status:Status,linear_offset_interval:Option<[f64;2]>,
    /// Positive means increasing measured value helps a nominal lower-limit
    /// failure, negative means decreasing helps an upper-limit failure.
    nominal_correction_direction:Option<&'static str>,
}
#[derive(Debug,Serialize)]
struct Pair{first_measurement_id:String,second_measurement_id:String,status:&'static str}
#[derive(Debug,Serialize)]
struct VariableScreen{
    variable_id:String,unit:String,signed_bounds:[f64;2],probe_interval:Option<[f64;2]>,
    bound_faces:Vec<FaceKey>,binding_evidence:Vec<Value>,
    target_results:Vec<TargetScreen>,known_intersection:Option<[f64;2]>,unresolved_targets:usize,
    independently_unreachable_targets:usize,pair_conflicts:Vec<Pair>,status:&'static str,review_action:&'static str,
}
fn finite_bounds(b:[f64;2])->bool{b[0].is_finite()&&b[1].is_finite()&&b[0]<=b[1]}
fn intersect(a:[f64;2],b:[f64;2])->Option<[f64;2]>{
    let x=[a[0].max(b[0]),a[1].min(b[1])];(x[0]<=x[1]).then_some(x)
}
fn screen(t:&Target,c:&Cell,probe:Option<[f64;2]>)->Result<TargetScreen,String>{
    let m=t.nominal_mm;let [lo,hi]=t.limits_mm;
    if !m.is_finite()||!finite_bounds(t.limits_mm){return Err("invalid sensitivity target limits or nominal value".into())}
    let condition=if m<lo{"below_lower_limit"}else if m>hi{"above_upper_limit"}else{"within_limits"};
    let stable=c.stable_slope_mm_per_unit.filter(|v|v.is_finite());
    let correction=stable.filter(|s|*s!=0.0).and_then(|s|{
        if m<lo{Some(if s>0.0{"positive_offset"}else{"negative_offset"})}
        else if m>hi{Some(if s>0.0{"negative_offset"}else{"positive_offset"})}else{None}
    });
    let (status,interval)=if let (Some(p),Some(s))=(probe,stable){
        let interval=if s==0.0{(m>=lo&&m<=hi).then_some(p)}else{
            // Infinite intermediate quotients for very small slopes are
            // permitted; intersection clips them to finite reviewed bounds.
            let a=(lo-m)/s;let b=(hi-m)/s;
            if a.is_nan()||b.is_nan(){return Err("invalid local offset projection".into())}
            intersect(p,[a.min(b),a.max(b)])
        };
        (if interval.is_some(){Status::LinearInterval}else{Status::NoLinearOffsetInProbe},interval)
    }else{(Status::UnresolvedOrUnprobed,None)};
    Ok(TargetScreen{measurement_id:t.measurement_id.clone(),nominal_mm:m,limits_mm:t.limits_mm,nominal_condition:condition,
        slope_mm_per_unit:stable,screening_status:c.screening_status.clone(),status,linear_offset_interval:interval,
        nominal_correction_direction:if probe.is_some(){correction}else{None}})
}
fn identity(r:&Report)->Result<Value,String>{
    Ok(json!({"job":r.job,"document_key":r.document_key,"report_sha256":report_hash(r)?,"inputs":r.inputs,"executable":r.executable}))
}
fn compatible(a:&Report,b:&Report)->bool{
    a.document_key==b.document_key&&a.executable==b.executable&&a.inputs.get(..3)==b.inputs.get(..3)
}
pub fn available(project:&Project)->bool{
    project.report.iter().chain(project.report_history.iter()).any(|r|r.job==Job::ParametricJointSensitivity)
}
fn route_context(project:&Project,source:&Report,model:&Value)->Result<(Value,Option<Report>),String>{
    let r=match gdt_handoff::current(project,Job::ParametricGdtProcessOptions){
        Ok(r)=>r,Err(e)=>return Ok((json!({"status":"not_current_or_unavailable","detail":e}),None))
    };
    let req=gdt_handoff::source_request(r)?;
    if !compatible(source,r)||gdt_handoff::route_model(&req)?!=*model{
        return Ok((json!({"status":"different_model_not_joined"}),None))
    }
    let routes=r.payload["routes"].as_array().ok_or("missing route target evidence")?;
    let mut records=Vec::new();
    for route in routes{
        let targets=route["targets"].as_array().ok_or("missing route targets")?;
        let dim:Vec<_>=targets.iter().filter(|t|t["kind"].as_str()==Some("dimension")).cloned().collect();
        records.push(json!({"route_id":route["id"],"record_count":route["records"],"unrepresented_records":route["unrepresented_records"],
            "dimensional_targets":dim,"zone_and_pattern_targets_not_screened":targets.len()-dim.len()}));
    }
    Ok((json!({"status":"same_model_dimensional_record_context_only","source":identity(r)?,"routes":records,
        "limitations":"Observed record results at explicit manufacturing offsets, not the nominal derivative samples. Not joined as causal or per-case derivatives."}),Some(r.clone())))
}
fn contribution_context(project:&Project,source:&Report,request:&Value)->Result<(Value,Option<Report>),String>{
    let r=match gdt_handoff::current(project,Job::ParametricContribution){
        Ok(r)=>r,Err(e)=>return Ok((json!({"status":"not_current_or_unavailable","detail":e}),None))
    };
    let req=gdt_handoff::source_request(r)?;
    if !compatible(source,r)||req["sensitivity"]!=request["sensitivity"]{
        return Ok((json!({"status":"different_probe_model_not_joined"}),None))
    }
    // Existing engine computes signed covariance attribution. Do not rank
    // across distinct process populations, rescale, sum faces or infer costs.
    Ok((json!({"status":"same_probe_model_external_process_context_only","source":identity(r)?,
        "process":r.payload["process"],"in_box_records":r.payload["in_box_records"],"outside_records":r.payload["outside_records"],
        "targets":r.payload["targets"],"limitations":"Local signed covariance attribution on separately sourced process records. No assertion that these are the route records or statistically representative."}),Some(r.clone())))
}
pub fn build(project:&Project)->Result<Value,String>{
    let source=gdt_handoff::current(project,Job::ParametricJointSensitivity)?;
    let request=gdt_handoff::source_request(source)?;
    let typed:sensitivity::Request=serde_json::from_value(request.clone()).map_err(|e|e.to_string())?;
    let model=&typed.sensitivity.model;
    let matrix:Matrix=serde_json::from_value(source.payload.clone()).map_err(|e|e.to_string())?;
    let variables:BTreeMap<_,_>=model.variables.iter().map(|v|(v.id.as_str(),v)).collect();
    let measurements:BTreeMap<_,_>=model.measurements.iter().map(|m|(m.id.as_str(),m)).collect();
    let steps:BTreeMap<_,_>=typed.sensitivity.steps.iter().map(|s|(s.variable_id.as_str(),s.step)).collect();
    if variables.len()!=model.variables.len()||measurements.len()!=model.measurements.len()||steps.len()!=typed.sensitivity.steps.len()||
        matrix.columns.len()!=variables.len()||matrix.targets.len()!=measurements.len()||matrix.columns.len()>48||matrix.targets.len()>32{
        return Err("sensitivity result inventory mismatch".into())
    }
    let mut seen_targets=BTreeSet::new();
    for t in &matrix.targets{
        let m=measurements.get(t.measurement_id.as_str()).ok_or("unknown sensitivity measurement")?;
        let ids:BTreeSet<_>=t.cells.iter().map(|c|c.variable_id.as_str()).collect();
        if !seen_targets.insert(t.measurement_id.as_str())||m.limits_mm!=t.limits_mm||ids.len()!=variables.len()||
            t.cells.len()!=variables.len()||ids.iter().any(|id|!variables.contains_key(id)){
            return Err("sensitivity target or variable identity mismatch".into())
        }
    }
    let mut out=Vec::new();let mut seen=BTreeSet::new();
    for col in &matrix.columns{
        let variable=variables.get(col.variable_id.as_str()).ok_or("unknown sensitivity variable")?;
        let step=steps.get(col.variable_id.as_str()).copied();
        if !seen.insert(col.variable_id.as_str())||col.unit!=variable.unit||col.signed_bounds!=[variable.lower,variable.upper]||
            !finite_bounds(col.signed_bounds)||col.step!=step{
            return Err("sensitivity column bounds, units or probe mismatch".into())
        }
        let probe=if let Some(h)=step{
            if !h.is_finite()||h<=0.0||-h<variable.lower||h>variable.upper{return Err("invalid symmetric source probe".into())}
            Some([-h,h])
        }else{None};
        let faces:BTreeSet<_>=model.bindings.iter().filter(|b|b.variable_id==col.variable_id).map(|b|b.face.clone()).collect();
        let bindings:Vec<_>=model.bindings.iter().filter(|b|b.variable_id==col.variable_id)
            .map(|b|json!({"face":b.face,"occt_tshape_id":b.occt_tshape_id,"source":b.source,"effect":b.effect})).collect();
        let mut screens=Vec::new();let mut common=probe;let mut unresolved=0;let mut unreachable=0;
        for t in &matrix.targets{
            let c=t.cells.iter().find(|c|c.variable_id==col.variable_id).ok_or("missing sensitivity cell")?;
            if c.unit!=col.unit||c.bound_faces.iter().cloned().collect::<BTreeSet<_>>()!=faces{return Err("linked face or unit mismatch in sensitivity cell".into())}
            let v=screen(t,c,probe)?;
            match v.status{
                Status::LinearInterval=>common=common.zip(v.linear_offset_interval).and_then(|(a,b)|intersect(a,b)),
                Status::NoLinearOffsetInProbe=>{unreachable+=1;common=None;},
                Status::UnresolvedOrUnprobed=>unresolved+=1,
            }
            screens.push(v);
        }
        let mut conflicts=Vec::new();
        for (i,a) in screens.iter().enumerate(){for b in screens.iter().skip(i+1){
            if let (Some(x),Some(y))=(a.linear_offset_interval,b.linear_offset_interval){
                if intersect(x,y).is_none(){conflicts.push(Pair{first_measurement_id:a.measurement_id.clone(),
                    second_measurement_id:b.measurement_id.clone(),status:"disjoint_single_variable_linear_probe_intervals"});}
            }
        }}
        let status=if probe.is_none(){if col.status=="fixed_zero_interval"{"fixed_zero_interval_not_adjustable"}else{"unprobed_no_advice"}}
            else if unreachable>0{"one_or_more_targets_no_linear_offset_in_probe"}
            else if common.is_none(){"known_targets_disjoint_in_single_variable_probe"}
            else if unresolved>0{"partial_screen_unresolved_targets"}
            else{"local_single_variable_interval_for_review"};
        let review_action=match status{
            "fixed_zero_interval_not_adjustable"=>"retain_fixed_variable",
            "unprobed_no_advice"|"partial_screen_unresolved_targets"=>"review_probe_coverage_before_any_adjustment",
            "one_or_more_targets_no_linear_offset_in_probe"|"known_targets_disjoint_in_single_variable_probe"=>"review_nominal_geometry_and_multiple_variables_with_nonlinear_solver",
            _=>"choose_explicit_offset_vector_for_independent_nonlinear_recalculation",
        };
        out.push(VariableScreen{variable_id:col.variable_id.clone(),unit:col.unit.clone(),signed_bounds:col.signed_bounds,probe_interval:probe,
            bound_faces:faces.into_iter().collect(),binding_evidence:bindings,target_results:screens,known_intersection:common,
            unresolved_targets:unresolved,independently_unreachable_targets:unreachable,pair_conflicts:conflicts,status,review_action});
    }
    let (route,route_report)=route_context(project,source,&request["sensitivity"]["model"])?;
    let (contribution,contribution_report)=contribution_context(project,source,&request)?;
    if !project.report_is_current(source)?{return Err("sensitivity source changed during review".into())}
    for r in route_report.iter().chain(contribution_report.iter()){
        if !project.report_is_current(r)?{return Err("context source changed during review".into())}
    }
    Ok(json!({"schema_version":1,"document_key":source.document_key,"source":identity(source)?,"variables":out,
        "route_record_context":route,"process_contribution_context":contribution,
        "scope":"Individual dimensional measurements only. Uses stable nominal two-scale derivatives within the original symmetric probe; other variables remain at nominal. Known intersections with unresolved targets are partial. Empty intervals or disjoint pairs are local linear screening, not a nonlinear infeasibility proof. No GD&T zone derivative, tolerance band allocation, process capability or engineering approval is inferred."}))
}
