//! Reviewed parametric knowledge, datum targets and signed contribution UI.
//! All displayed values come from stamped analysis JSON, not geometry guesses.
use eframe::egui::{self,Color32};
use serde_json::Value;
use std::collections::BTreeMap;
use tolerance_drafton_bridge::exchange::FaceKey;
use tolerance_workbench::{Geometry,Job};
fn text(v:&Value)->String{v.as_str().map(str::to_owned).unwrap_or_else(||if v.is_null(){"—".into()}else{v.to_string()})}
fn key(v:&Value)->Option<FaceKey>{serde_json::from_value(v.clone()).ok()}
pub fn face_map(item:&Value,g:&Geometry)->BTreeMap<FaceKey,f64>{
    let mut map=BTreeMap::new();
    if let Some(faces)=item["face_indicators"].as_array(){for f in faces.iter().take(4096){
        let Some(k)=key(&f["face"])else{continue};let Some(id)=f["occt_tshape_id"].as_u64()else{continue};
        let Some(x)=f["dominant_signed_share"].as_f64().filter(|v|v.is_finite())else{continue};
        if g.parametric_patches.iter().any(|p|p.key==k&&p.occt_tshape_id==id){map.insert(k,x);}
    }}map
}
/// Do not trust coordinates without the currently loaded native witnesses.
/// Backend-computed manufactured points are not compared to nominal
/// positions. Validate the native identity/UV and finite annotation instead.
pub fn replay_annotation(item:&Value,g:&Geometry)->Option<crate::annotation::ParametricAnnotation>{
    fn point(v:&Value)->Option<[f64;3]>{
        let x:[f64;3]=serde_json::from_value(v.clone()).ok()?;
        x.iter().all(|x|x.is_finite()&&x.abs()<=2e12).then_some(x)
    }
    for w in [&item["a"],&item["b"]]{
        let k=key(&w["face"])?;let id=w["occt_tshape_id"].as_u64()?;
        let uv:[f64;2]=serde_json::from_value(w["uv"].clone()).ok()?;
        let p=g.parametric_patches.iter().find(|p|p.key==k&&p.occt_tshape_id==id)?;
        p.sample(uv[0],uv[1]).ok()?;
    }
    let d=&item["geometry"];
    Some(crate::annotation::ParametricAnnotation{a:point(&d["point_a_mm"])?,b:point(&d["point_b_mm"])?,
        start:point(&d["annotation_start_mm"])?,end:point(&d["annotation_end_mm"])?,value:d["value_mm"].as_f64().filter(|x|x.is_finite())?})
}
pub fn nominal_annotation(item:&Value,g:&Geometry)->Option<crate::annotation::ParametricAnnotation>{
    fn point(v:&Value)->Option<[f64;3]>{
        let x:[f64;3]=serde_json::from_value(v.clone()).ok()?;
        x.iter().all(|x|x.is_finite()).then_some(x)
    }
    let geometry=&item["geometry"];
    let a=point(&geometry["point_a_mm"])?;let b=point(&geometry["point_b_mm"])?;
    for (w,expected) in [(&item["a"],a),(&item["b"],b)]{
        let k=key(&w["face"])?;let id=w["occt_tshape_id"].as_u64()?;
        let uv:[f64;2]=serde_json::from_value(w["uv"].clone()).ok()?;
        if uv.iter().any(|x|!x.is_finite()){return None}
        let p=g.parametric_patches.iter().find(|p|p.key==k&&p.occt_tshape_id==id)?;
        let q=p.sample(uv[0],uv[1]).ok()?.point_mm;
        if q.iter().zip(expected).any(|(x,y)|!x.is_finite()||(*x-y).abs()>1e-8*(1.0+x.abs().max(y.abs()))){return None}
    }
    let start=point(&geometry["annotation_start_mm"])?;
    let end=point(&geometry["annotation_end_mm"])?;
    let value=geometry["value_mm"].as_f64().filter(|v|v.is_finite())?;
    Some(crate::annotation::ParametricAnnotation{a,b,start,end,value})
}
/// Build an explicit edit request; user supplies revision IDs, reviewer,
/// changed values and evidence. Neither saving nor viewing authorizes it.
pub fn revision_template(document:&str,model:&Value,parent:&Value,edit:Value)->Value{
    serde_json::json!({"document_key":document,"parent_revision_id":parent.as_str().unwrap_or(""),
        "revision_id":"","reviewer":"","source":"","model":model,"edits":[edit]})
}
fn transitions(ui:&mut egui::Ui,id:&str,v:&Value){
    ui.label(format!("Before pass bounds: {} · after: {}",text(&v["before_pass_fraction_bounds"]),text(&v["after_pass_fraction_bounds"])));
    ui.label(format!("Paired pass change: {}",text(&v["paired_pass_fraction_change_bounds"])));
    if let Some(rows)=v["transition_counts"].as_array().filter(|r|r.len()==3){
        egui::Grid::new(id).striped(true).show(ui,|ui|{
            ui.label("Before / after");for h in ["Pass","Fail","Unknown"]{ui.label(h);}ui.end_row();
            for (name,row) in ["Pass","Fail","Unknown"].into_iter().zip(rows){
                ui.label(name);
                for j in 0..3{ui.label(text(&row[j]));}ui.end_row();
            }
        });
    }
    ui.label(format!("Observed recoveries: {} · regressions: {} · both known: {}",text(&v["observed_recoveries"]),
        text(&v["observed_regressions"]),text(&v["both_known"])));
}
pub fn show(ui:&mut egui::Ui,job:Job,report:&Value,item:&Value,selected:&mut Option<FaceKey>)->bool{
    let mut show_geometry=false;
    match job{
        Job::ParametricJointPattern=>{
            ui.heading(format!("Same-case pattern {}",text(&item["id"])));
            ui.label(format!("Combined pass {} · failure or estimate {} · unknown {}",text(&report["combined_pass"]),text(&report["combined_fail_or_estimate"]),text(&report["combined_unknown"])));
            ui.label(format!("Datum {} · pattern pass {} · failure or estimate {} · unknown {}",text(&item["datum_system_id"]),text(&item["observed_pass"]),text(&item["observed_failure_or_estimate"]),text(&item["unknown"])));
            ui.label(format!("Combined observed failures {} · floating estimates only {} · finite pass bounds {}",text(&report["combined_observed_failure"]),text(&report["combined_floating_estimate_only"]),text(&report["finite_pass_fraction_bounds"])));
            ui.label(format!("Group observed fixed/size failures {} · numerical estimates only {} · finite pass bounds {}",text(&item["observed_fixed_or_size_failure"]),text(&item["floating_failure_estimate_only"]),text(&item["finite_pass_fraction_bounds"])));
            ui.small("One common planar pose per pattern; different patterns do not prove simultaneous fixture feasibility. Floating failure estimates count as uncertain in conservative pass bounds.");
            ui.horizontal_wrapped(|ui|{for f in item["faces"].as_array().into_iter().flatten(){
                if let Some(k)=key(f){if ui.button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}}
            }});
            for c in item["cases"].as_array().into_iter().flatten(){
                ui.collapsing(format!("{} · {}",text(&c["case_id"]),text(&c["status"])),|ui|{
                    ui.label(format!("Observation source: {}",text(&c["observations_source"])));
                    let q=&c["evaluation"];
                    if q.is_null(){ui.label(format!("Missing or unresolved checks: {}",text(&c["missing_check_ids"])));}
                    else{
                        ui.label(format!("Fixed: {} · floating: {}",text(&q["fixed_status"]),text(&q["floating_status"])));
                        ui.label(format!("Shared shift {} mm · angle {} rad",text(&q["common_translation_mm"]),text(&q["shared_rotation"]["angle_rad"])));
                        ui.label(format!("At-witness radial excess {} mm · search lower estimate {} mm · numerical band {} mm",text(&q["floating_maximum_radial_excess_at_witness_mm"]),text(&q["floating_search_lower_estimate_mm"]),text(&q["numerical_band_mm"])));
                        for m in q["members"].as_array().into_iter().flatten(){
                            ui.label(format!("Fixed {} / {} mm · lower {} / {} mm · bonus {} mm · size valid {}",text(&m["fixed_zone_diameter_mm"]),text(&m["fixed_effective_limit_mm"]),text(&m["floating_zone_diameter_mm"]),text(&m["floating_effective_limit_mm"]),text(&m["bonus_mm"]),text(&m["size_within_limits"])));
                            if let Some(k)=key(&m["face"]){if ui.small_button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}}
                        }
                    }
                });
            }
        }
        Job::ParametricGdtObservationIntake=>{
            ui.heading("Route observation intake");
            ui.label(format!("Fields present {} · incomplete {} · outside-domain/unrepresented {}",text(&report["complete_records"]),text(&report["incomplete_records"]),text(&report["unrepresented_records"])));
            ui.small("Field coverage and same-case identity only; not solver results or inspection certification.");
            ui.label(format!("Route {} · case {} · {}",text(&item["route_id"]),text(&item["case_id"]),text(&item["status"])));
            ui.label(format!("Acquisition source: {}",text(&item["acquisition_source"])));
            ui.label(format!("Missing zone checks: {}",text(&item["missing_check_ids"])));
            ui.label(format!("Missing locator IDs: {}",text(&item["missing_locator_ids"])));
        }
        Job::ParametricGdtProcessPlan=>{
            ui.heading(format!("Observation plan · {}",text(&item["id"])));
            ui.small("Generated offsets only; no manufactured geometry or observed pass result. Acquire external locator and zone observations before evaluation.");
            ui.label(format!("In domain {} · outside domain / unknown {} · recurring cost {}",text(&item["in_domain_records"]),text(&item["unrepresented_records"]),text(&item["recurring_cost_per_started_unit"])));
            ui.label(format!("Variables: {}",text(&report["variable_order"])));
            ui.collapsing("Selected catalog levels",|ui|{for c in item["choices"].as_array().into_iter().flatten(){
                ui.label(format!("{} · {} · scale {} · cost {}",text(&c["variable_id"]),text(&c["level"]["id"]),text(&c["level"]["offset_scale"]),text(&c["level"]["cost_per_unit"])));
            }});
            for c in item["records"].as_array().into_iter().flatten(){
                ui.collapsing(format!("{} · {}",text(&c["case_id"]),text(&c["status"])),|ui|{
                    ui.label(format!("Source record {} · base offsets {}",text(&c["source_record_index"]),text(&c["base_offsets"])));
                    ui.label(format!("Required signed offsets: {}",text(&c["scaled_offsets"])));
                    if let Some(o)=report["observation_requests"].as_array().and_then(|a|a.iter().find(|o|o["case_id"]==c["case_id"])){
                        ui.label(format!("Required locator datum IDs: {}",text(&o["required_locator_datum_ids"])));
                        ui.label(format!("Required zone check IDs: {}",text(&o["required_check_ids"])));
                    }else{ui.label(format!("Outside variables: {}",text(&c["outside_variable_ids"])));}
                });
            }
        }
        Job::ParametricGdtProcessOptions=>{
            ui.heading(format!("Process option · {}",text(&item["id"])));
            ui.label(format!("Preferred qualified option: {} · baseline: {}",text(&report["preferred_route_id"]),text(&report["baseline_route_id"])));
            ui.label(format!("Pareto options: {}",text(&report["pareto_route_ids"])));
            ui.small("Fixed specifications and explicit route-specific record sets. No yield or causal improvement claim; engineering confirmation required.");
            ui.label(format!("Pass bounds {} · unknown fraction {} · meets finite policy {}",text(&item["pass_fraction_bounds"]),text(&item["unknown_fraction"]),text(&item["meets_finite_policy"])));
            let c=&item["count"];
            ui.label(format!("Pass {} · observed fail {} · unknown {} · numerical estimate {}",text(&c["pass"]),text(&c["observed_failure"]),text(&c["unknown"]),text(&c["numerical_estimate"])));
            ui.label(format!("Unrepresented records {} / {}",text(&item["unrepresented_records"]),text(&item["records"])));
            ui.label(format!("Started-unit cost {} {} · accepted-record cost bounds {} – {}",text(&item["total_cost_per_started_unit"]),text(&report["cost_unit"]),text(&item["cost_per_accepted_record_lower"]),text(&item["cost_per_accepted_record_upper"])));
            for t in item["targets"].as_array().into_iter().flatten(){
                ui.collapsing(format!("{} · {} · {}",text(&t["kind"]),text(&t["id"]),text(&t["pass_fraction_bounds"])),|ui|{
                    ui.label(format!("Required lower bound: {}",text(&t["required_pass_fraction"])));
                    ui.label(format!("Counts: {}",text(&t["count"])));
                    ui.horizontal_wrapped(|ui|{for f in t["faces"].as_array().into_iter().flatten(){
                        if let Some(k)=key(f){if ui.button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}}
                    }});
                });
            }
            ui.collapsing("Route case classifications",|ui|{for c in item["cases"].as_array().into_iter().flatten(){
                ui.label(format!("{} · {} · offsets {}",text(&c["case_id"]),text(&c["classification"]),text(&c["variable_values"])));
            }});
        }
        Job::ParametricGdtSpecOptions=>{
            ui.heading("GD&T specification comparison");
            ui.label(format!("Lowest weighted change among qualified options: {}",text(&report["lowest_change_qualified_id"])));
            ui.small("Finite case policy, unchanged observations and manufacturing model. Engineering confirmation required; no process improvement claim.");
            let baseline=&report["baseline"];
            ui.label(format!("Baseline bounds {} · {}",text(&baseline["finite_pass_fraction_bounds"]),text(&baseline["policy_status"])));
            ui.label(format!("Option {} · {}",text(&item["id"]),text(&item["policy_status"])));
            ui.label(format!("Pass {} · fail {} · unknown {} · bounds {}",text(&item["passed"]),text(&item["failed"]),text(&item["unknown"]),text(&item["finite_pass_fraction_bounds"])));
            ui.label(format!("Weighted change {} · max widening {} mm · paired recoveries {} · regressions {}",text(&item["weighted_absolute_change"]),text(&item["maximum_widening_mm"]),text(&item["observed_recoveries"]),text(&item["observed_regressions"])));
            for t in item["targets"].as_array().into_iter().flatten(){
                ui.collapsing(format!("{}: {} → {} mm",text(&t["check_id"]),text(&t["baseline_base_mm"]),text(&t["base_mm"])),|ui|{
                    ui.label(format!("Reviewed bounds {} mm · source {}",text(&t["bound_mm"]),text(&t["bound_source"])));
                    ui.label(format!("Pass {} · fail {} · unknown {} · out-of-size {}",text(&t["observed_pass"]),text(&t["observed_fail"]),text(&t["unknown"]),text(&t["out_of_size"])));
                    ui.label(format!("Largest observed required base (valid size): {} mm · case {}",text(&t["largest_required_base_mm_where_size_valid"]),text(&t["controlling_case_id"])));
                    if let Some(k)=key(&t["feature"]){if ui.button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}}
                });
            }
            ui.collapsing("Case outcomes",|ui|{for c in item["cases"].as_array().into_iter().flatten(){
                ui.label(format!("{} · {} · failed checks {} · unknown {}",text(&c["case_id"]),text(&c["outcome"]),text(&c["failed_check_ids"]),text(&c["unknown_check_ids"])));
            }});
        }
        Job::ParametricJointGdt=>{
            ui.heading("Case-linked GD&T");
            ui.label(format!("Joint pass {} · fail {} · unknown {}",text(&report["joint_pass"]),text(&report["joint_fail"]),text(&report["joint_unknown"])));
            ui.small("Finite explicit cases with external observations, not certified production quality.");
            ui.label(format!("Check {} · pass {} · fail {} · unknown {}",text(&item["check_id"]),text(&item["passed"]),text(&item["failed"]),text(&item["unknown"])));
            ui.label(format!("Observed maximum deviation: {} mm",text(&item["observed_max_deviation_mm"])));
            if let Some(k)=key(&item["feature"]){
                if ui.button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}
            }
            for c in report["cases"].as_array().into_iter().flatten(){
                if let Some(q)=c["checks"].as_array().and_then(|a|a.iter().find(|q|q["check_id"]==item["check_id"])){
                    ui.collapsing(format!("{} · {}",text(&c["case_id"]),text(&q["status"])),|ui|{
                        ui.label(format!("Datum: {} · dimensional pass: {}",text(&q["datum_system_id"]),text(&c["dimensional_pass"])));
                        ui.label(format!("Case evidence: {}",text(&c["same_case_evidence"])));
                        if let Some(f)=c["frames"].as_array().and_then(|a|a.iter().find(|f|f["datum_system_id"]==q["datum_system_id"])){
                            ui.label(format!("Located frame: {} · diagnostic: {}",if f["located"].is_null(){"unresolved"}else{"available"},text(&f["diagnostic"])));
                            ui.label(format!("Mode: {} · definition evidence: {}",text(&f["mode"]),text(&f["definition_evidence"])));
                            ui.label(format!("Locator observations: {}",text(&f["locator_observations_source"])));
                        }
                        if !q["result"].is_null(){
                            let r=&q["result"];
                            ui.label(format!("Deviation {} · base {} · bonus {} · effective {} mm",text(&r["deviation_mm"]),text(&r["base_tolerance_mm"]),text(&r["bonus_mm"]),text(&r["effective_tolerance_mm"])));
                            ui.label(format!("Observed size within limits: {}",text(&r["size_in_limits"])));
                            ui.label(format!("Observation source: {}",text(&r["observations_source"])));
                        }
                    });
                }
            }
        }
        Job::ParametricJointGdtPolicy=>{
            ui.heading(format!("Common datum group: {}",text(&item["id"])));
            ui.label(format!("Datum {} · {}",text(&item["common_datum_system_id"]),text(&item["policy_status"])));
            ui.label(format!("Pass {} · fail {} · unknown {}",text(&item["passed"]),text(&item["failed"]),text(&item["unknown"])));
            ui.label(format!("Finite pass bounds {} · unknown fraction {}",text(&item["finite_pass_fraction_bounds"]),text(&item["unknown_fraction"])));
            ui.small("Case-count policy, not probability or simultaneous datum mobility.");
            for a in item["material_audit"].as_array().into_iter().flatten(){
                ui.collapsing(format!("Zone audit {}",text(&a["check_id"])),|ui|{
                    ui.label(format!("Size observations {} · out of size {} · positive bonus {}",text(&a["observed_size_cases"]),text(&a["out_of_size_cases"]),text(&a["positive_bonus_cases"])));
                    ui.label(format!("Effective tolerance range {} – {} mm",text(&a["minimum_effective_tolerance_mm"]),text(&a["maximum_effective_tolerance_mm"])));
                    ui.label(format!("Controlling zone margin {} mm · case {}",text(&a["minimum_zone_margin_mm"]),text(&a["controlling_case_id"])));
                    if let Some(target)=report["analysis"]["targets"].as_array().and_then(|t|t.iter().find(|t|t["check_id"]==a["check_id"])){
                        if let Some(k)=key(&target["feature"]){if ui.button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}}
                    }
                });
            }
            ui.collapsing("Case outcomes",|ui|{for c in item["cases"].as_array().into_iter().flatten(){
                ui.label(format!("{} · {} · failed {} · unknown {}",text(&c["case_id"]),text(&c["status"]),text(&c["failed_checks"]),text(&c["unknown_checks"])));
            }});
            ui.collapsing("Observed co-failures",|ui|{for p in item["co_failures"].as_array().into_iter().flatten(){
                ui.label(format!("{} / {}: {} failures among {} jointly observed",text(&p["first"]),text(&p["second"]),text(&p["both_failed"]),text(&p["both_observed"])));
            }});
        }
        Job::ParametricReviewPacket=>{
            ui.heading("AI semantic review packet");
            ui.label(format!("Ranked {} · omitted {} · excluded {}",text(&report["total_ranked_rows"]),text(&report["omitted_review_rows"]),text(&report["excluded_not_functional"])));
            ui.label(format!("Role {} · margin {}",text(&item["predicted_role"]),text(&item["score_margin"])));
            ui.label(format!("Priority: {} · reasons {}",text(&item["priority_reason"]),text(&item["abstention_reasons"])));
            for k in ["a","b"]{if let Some(f)=key(&item["pair"][k]){
                if ui.small_button(format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
            }}
            ui.small("Review order is not calibrated confidence. Fill explicit role and evidence, or defer; no automatic negative labels.");
        }
        Job::ParametricReviewRound=>{
            ui.heading("Reviewed AI correction archive");
            ui.label(format!("Confirmations {} · corrections {} · abstention resolutions {} · deferred {}",text(&report["reviewed_confirmations"]),text(&report["reviewed_corrections"]),text(&report["reviewed_abstention_resolutions"]),text(&report["deferred"])));
            ui.label(format!("Role {} → {} · {}",text(&item["predicted_role"]),text(&item["confirmed_role"]),text(&item["status"])));
            for k in ["a","b"]{if let Some(f)=key(&item["pair"][k]){
                if ui.small_button(format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
            }}
            ui.small("Selected reviewed rows only; not held-out model accuracy. The archive is an input for later dataset review, not model training.");
        }
        Job::ParametricWorkflow=>{
            ui.heading("Reviewed no-PMI workflow");
            ui.label(format!("Workflow: {} · {}",text(&report["workflow_id"]),text(&report["status"])));
            ui.label(format!("Reviewer: {} · model {}",text(&report["review"]["reviewer"]),text(&report["review"]["model_id"])));
            ui.label(format!("Additional reviewed targets: {}",text(&report["added_measurement_ids"])));
            ui.label(format!("Partial candidate search: {}",text(&report["review"]["candidate_search_incomplete"])));
            if report.get("requested_stage").is_some(){
                ui.label(format!("Requested stage: {} · executed: {}",text(&report["requested_stage"]),text(&report["executed_stage"])));
                if !report["analysis_blocked_reason"].is_null(){
                    ui.colored_label(Color32::YELLOW,"Numerical analysis blocked. Resolve reviewed scalar conflicts before running this workflow.");
                }
            }
            let audit=report.get("structural_graph").filter(|v|v.is_object()).unwrap_or(&report["review"]["structural_audit"]);
            if audit.is_object(){
                ui.label(format!("Structural cycle rank: {} · exact scalar conflicts: {}",text(&audit["total_contact_cycle_rank"]),text(&audit["exact_scalar_limit_conflict_count"])));
                if report["review"]["requires_scalar_conflict_resolution_before_use"]==true{
                    ui.colored_label(Color32::YELLOW,"Reviewed model has unresolved scalar conflicts; exported scenarios are correction snapshots.");
                }
            }else{ui.small("No manufacturing structural graph in this report.");}
            if report["review"]["scope_coverage_gaps_reported"]==true{
                ui.label(format!("Incomplete scope: unselected occurrences {} · unselected ranked pairs {} · pairs without retained candidates {}",text(&report["review"]["unselected_occurrences"]),text(&report["review"]["unselected_ranked_pairs"]),text(&report["review"]["pairs_without_retained_candidates"])));
            }
            ui.label(format!("Explicit case unresolved: {} · process unknown: {} + {}",text(&report["explicit_cases"]["unresolved_cases"]),text(&report["process_quality"]["out_of_box"]),text(&report["process_quality"]["unresolved_in_box"])));
            ui.small("Explicit engineering input and a selected numerical stage only; no automatic manufacturing release.");
        }
        Job::ParametricReplay=>{
            ui.heading(format!("Manufacturing case replay · {}",text(&item["measurement_id"])));
            ui.label(format!("Nominal: {} mm · case: {} mm",text(&item["nominal"]["geometry"]["value_mm"]),text(&item["case"]["geometry"]["value_mm"])));
            ui.label(format!("Deviation {} mm · within limits {}",text(&item["deviation_mm"]),text(&item["case_within_limits"])));
            ui.label(format!("Engineering limits: {} mm · source: {}",text(&item["limits_mm"]),text(&item["measurement_source"])));
            ui.label(format!("Expected {} mm · allowed reproduction difference {} mm · actual difference {} mm",text(&item["expected_mm"]),text(&item["allowed_difference_mm"]),text(&item["reproduction_difference_mm"])));
            ui.label(format!("Reproduction: {} · reproduced {}",text(&item["expectation_status"]),text(&item["expectation_met"])));
            if report.get("expected_count").is_some(){
                ui.label(format!("Expectations: {} · matched {} · mismatch {} · unresolved {}",text(&report["expected_count"]),text(&report["reproduced_count"]),text(&report["mismatch_count"]),text(&report["unresolved_expected_count"])));
                ui.collapsing("Reviewed case inputs",|ui|{
                    ui.label(format!("Source: {} · warm start requested {} · used {} · cold retry {}",text(&report["engineering_source"]),text(&report["nominal_warm_start_requested"]),text(&report["case"]["warm_started"]),text(&report["case"]["cold_retried"])));
                    if let (Some(vars),Some(values))=(report["reviewed_variables"].as_array(),report["case"]["values"].as_array()){
                        for (v,x) in vars.iter().zip(values){
                            ui.label(format!("{}: {} {} · reviewed bounds {} · {}",text(&v["id"]),text(x),text(&v["unit"]),text(&v["reviewed_bounds"]),text(&v["source"])));
                        }
                    }
                });
            }
            ui.small("Matching a previous calculation is independent of satisfying the engineering limits.");
            for w in [&item["a"],&item["b"]]{
                if let Some(f)=key(&w["face"]){
                    if ui.small_button(format!("Nominal witness {} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
                }
            }
            ui.label(text(&report["status"]));
            ui.small("Exact perturbed witness points are overlaid separately from the rigidly moved mesh. No local manufactured surface mesh or collision proof.");
        }
        Job::ParametricExtremes=>{
            ui.heading(format!("Observed nonlinear extremes · {}",text(&item["measurement_id"])));
            ui.label(format!("Resolved probes: {} · unknown: {} · observed joint violations: {}",text(&report["resolved_probes"]),text(&report["unknown_probes"]),text(&report["observed_joint_violations"])));
            ui.label(format!("Termination: {} · poll rounds: {}",text(&report["termination"]),text(&report["poll_rounds"])));
            ui.label(format!("Limits: {} mm · observed margin: {} mm",text(&item["limits_mm"]),text(&item["observed_signed_margin_mm"])));
            for (label,k) in [("Observed minimum","observed_min"),("Observed maximum","observed_max")]{
                if let Some(x)=item.get(k).filter(|v|v.is_object()){
                    ui.group(|ui|{
                        ui.label(format!("{label}: {} mm · {}",text(&x["value_mm"]),text(&x["probe_id"])));
                        ui.collapsing("Controlling manufacturing offsets",|ui|{
                            if let (Some(ids),Some(values))=(report["variable_order"].as_array(),x["variables"].as_array()){
                                for (id,v) in ids.iter().zip(values){ui.label(format!("{}: {}",text(id),text(v)));}
                            }
                        });
                    });
                }
            }
            for k in ["a","b"]{if let Some(f)=key(&item[k]){
                if ui.small_button(format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
            }}
            ui.label(text(&item["status"]));
            ui.colored_label(Color32::YELLOW,"Observed extrema are not certified worst-case bounds. Unknown is not a pass.");
        }
        Job::ParametricTradeoffs=>{
            ui.heading(format!("Allocation tradeoff · {}",text(&item["policy_id"])));
            ui.label(format!("Evaluated: {} · exhaustive finite catalog: {}",text(&report["evaluated_candidates"]),text(&report["exhaustive_finite_catalog"])));
            ui.label(format!("Cost unit: {} · cost cap: {}",text(&report["cost_unit"]),text(&item["maximum_cost_per_unit"])));
            ui.label(format!("Minimum joint pass: {} · maximum unknown: {}",text(&item["minimum_joint_pass_fraction"]),text(&item["maximum_unknown_fraction"])));
            ui.label(format!("Lowest-cost qualified: {} · highest joint pass qualified: {}",text(&item["lowest_cost_alternative_index"]),text(&item["highest_joint_pass_alternative_index"])));
            ui.label(format!("Cost change from baseline: {}",text(&item["minimum_cost_delta_from_baseline"])));
            if item["lowest_cost_alternative_index"].is_null(){ui.colored_label(Color32::YELLOW,"No qualifying candidate in evaluated pool.");}
            if let Some(d)=item.get("diagnostic_closest").filter(|v|v.is_object()){
                ui.collapsing("Closest diagnostic only",|ui|{
                    for k in ["alternative_index","nominal_within_limits","cost_excess_per_unit","joint_pass_shortfall","unknown_excess","target_shortfalls"]{
                        ui.label(format!("{k}: {}",text(&d[k])));
                    }
                });
            }
            if let Some(points)=report["frontier"].as_array(){
                ui.collapsing(format!("Non-dominated candidates ({})",points.len()),|ui|{
                    egui::Grid::new("tradeoff-frontier-grid").striped(true).show(ui,|ui|{
                        for h in ["Option","Cost","Joint lower","Unknown","Weakest target"]{ui.label(h);}ui.end_row();
                        for f in points.iter().take(256){
                            for k in ["alternative_index","cost_per_unit"]{ui.label(text(&f[k]));}
                            ui.label(text(&f["joint_pass_bounds"][0]));ui.label(text(&f["unknown_fraction"]));
                            ui.label(text(&f["minimum_target_pass_lower_bound"]));ui.end_row();
                        }
                    });
                });
            }
            ui.small("Finite evaluated candidate pool only; continuous results do not certify a global frontier or release a drawing tolerance.");
        }
        Job::ParametricProcessUncertainty=>{
            ui.heading(format!("Process uncertainty · {}",text(&item["measurement_id"])));
            ui.label(format!("Joint scenario envelope {} · lowest model {}",text(&report["joint_pass_fraction_envelope"]),text(&report["joint_lowest_model_id"])));
            ui.label(format!("Maximum unknown {} · model {}",text(&report["maximum_observed_unknown_fraction"]),text(&report["maximum_unknown_model_id"])));
            ui.label(format!("All models meet policy: {}",text(&report["all_models_meet_sample_policy"])));
            ui.label(format!("Target envelope {} · lower controller {}",text(&item["envelope_pass_fraction_bounds"]),text(&item["lowest_lower_bound_model_id"])));
            if let Some(models)=report["alternatives"].as_array(){
                for a in models{
                    ui.group(|ui|{
                        ui.label(format!("{} · {}",text(&a["id"]),text(&a["engineering_evidence"])));
                        ui.label(format!("Joint bounds: {} · unknown: {}",text(&a["quality"]["all_records_pass_fraction_bounds"]),text(&a["unknown_fraction"])));
                        if let Some(t)=a["targets"].as_array().and_then(|v|v.iter().find(|v|v["measurement_id"]==item["measurement_id"])){
                            ui.label(format!("Target bounds: {} · policy: {}",text(&t["pass_fraction_bounds"]),text(&t["meets_policy"])));
                        }
                    });
                }
            }
            ui.small("Separate evidenced process scenarios; no pooled probability or guaranteed production yield.");
        }
        Job::ParametricPoseDiagnostic=>{
            ui.heading("Local constraint rank");
            ui.label(format!("Locally satisfied: {} · residual: {} mm",text(&report["nominal_locally_satisfied"]),text(&report["nominal_max_residual_mm"])));
            ui.label(format!("Reliable equality rank: {} · with active inequalities: {}",text(&report["reliable_equality_rank"]),text(&report["reliable_equality_and_active_inequality_rank"])));
            ui.label(format!("Complete equality / active rows: {} / {}",text(&report["equality_rows_complete"]),text(&report["active_rows_complete"])));
            ui.label(format!("Selected row: {} · {} · {}",text(&item["contact_id"]),text(&item["component"]),text(&item["state"])));
            ui.label(format!("Signed quantity {} mm · derivative {}",text(&item["signed_quantity_mm"]),text(&item["derivative_status"])));
            for w in [&item["a"],&item["b"]]{if let Some(f)=key(w){
                if ui.small_button(format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
            }}
            ui.collapsing("Contact row removal rank diagnostics",|ui|{
                for c in report["contacts"].as_array().into_iter().flatten(){
                    ui.label(format!("{} · reliable rows {} · rank loss {}",text(&c["contact_id"]),text(&c["reliable_active_rows"]),text(&c["rank_loss_if_rows_removed"])));
                }
            });
            ui.collapsing("Active chart parameters",|ui|{
                for c in report["parameters"].as_array().into_iter().flatten(){
                    ui.label(format!("{} · {} · {} · bounds {}",text(&c["label"]),text(&c["value"]),text(&c["differencing"]),text(&c["bounds"])));
                }
            });
            ui.small("Local parameter rank only. Zero rank loss is not authorization to remove a contact; active inequalities and bounds restrict motion.");
        }
        Job::ParametricJointSensitivity=>{
            ui.heading(format!("Joint sensitivity · {}",text(&item["measurement_id"])));
            ui.label(format!("Nominal {} mm · limits {} · margin {}",text(&item["nominal_mm"]),text(&item["limits_mm"]),text(&item["nominal_signed_margin_mm"])));
            ui.label(format!("Complete local linearization: {} · projection: {}",text(&item["complete_stable_linearization"]),text(&item["local_linearized_range_mm"])));
            ui.label(format!("Complete matrix rank: {}",text(&report["local_scaled_matrix_rank"])));
            for c in item["cells"].as_array().into_iter().flatten(){
                ui.group(|ui|{
                    ui.label(format!("{} · {}",text(&c["variable_id"]),text(&c["screening_status"])));
                    ui.label(format!("Slope {} mm/{} · projected change {} mm",text(&c["stable_slope_mm_per_unit"]),text(&c["unit"]),text(&c["linearized_deviation_mm"])));
                    if let Some(f)=c["fraction_of_largest_stable_excursion"].as_f64().filter(|v|v.is_finite()){
                        ui.add(egui::ProgressBar::new(f.clamp(0.0,1.0) as f32).text(format!("{:.1}% of largest stable local excursion",f*100.0)));
                    }
                    ui.horizontal_wrapped(|ui|{for w in c["bound_faces"].as_array().into_iter().flatten(){if let Some(f)=key(w){
                        if ui.small_button(format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
                    }}});
                });
            }
            ui.small("Two-scale stable local screening only. Unknown or low-excursion variables remain in the reviewed model; projection is not a nonlinear bound.");
        }
        Job::ParametricAllocationReview=>{
            ui.heading("Engineering allocation review");
            ui.label(format!("Reviewer {} · {}",text(&report["reviewer"]),text(&report["status"])));
            for g in report["gates"].as_array().into_iter().flatten(){
                let pass=g["satisfied"].as_bool()==Some(true);
                ui.colored_label(if pass{Color32::LIGHT_GREEN}else{Color32::YELLOW},format!("{} · {} (observed {}, required {})",text(&g["name"]),if pass{"met"}else{"not met"},text(&g["observed"]),text(&g["required"])));
            }
            ui.label(format!("Selected process decision: {} · evidence {}",text(&item["variable_id"]),text(&item["evidence"])));
            ui.label(format!("Cost: {} → {}",text(&report["comparison"]["before_cost_per_unit"]),text(&report["comparison"]["after_cost_per_unit"])));
            ui.label(format!("New process evidence required: {}",text(&report["requires_new_process_evidence"])));
            ui.colored_label(Color32::YELLOW,"Any revised domain requires a new analysis; paired results refer to the old domain. No drawing tolerance or PMI writeback.");
        }
        Job::ParametricChainGraph=>{
            ui.heading("Reviewed multi-loop graph");
            ui.label(format!("Contact cycle rank: {} · unbound reviewed faces: {}",text(&report["total_contact_cycle_rank"]),text(&report["unbound_reviewed_face_count"])));
            ui.label(format!("Functional target: {}",text(&item["measurement_id"])));
            for (label,w) in [("Target A",&item["a"]),("Target B",&item["b"])]{
                if let Some(f)=key(w){
                    if ui.selectable_label(selected.as_ref()==Some(&f),format!("{label} · {} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
                }
            }
            if let Some(links)=item["links"].as_array(){
                ui.collapsing(format!("Candidate linked variables ({})",links.len()),|ui|{
                    for link in links{
                        ui.group(|ui|{
                            ui.label(text(&link["variable_id"]));
                            for (label,k) in [("Direct target face","directly_bound_measurement_faces"),("Contact-mediated candidate","contact_bound_faces")]{
                                for w in link[k].as_array().into_iter().flatten(){
                                    if let Some(f)=key(w){
                                        if ui.small_button(format!("{label} · {} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
                                    }
                                }
                            }
                        });
                    }
                });
            }
            if let Some(loops)=report["loops"].as_array(){
                ui.collapsing(format!("Fundamental graph loops ({})",loops.len()),|ui|{
                    for l in loops{
                        ui.label(format!("Closing contact: {}",text(&l["closing_contact_id"])));
                        for e in l["oriented_steps"].as_array().into_iter().flatten(){
                            ui.small(format!("{} → {} · {}",text(&e["from_occurrence"]),text(&e["to_occurrence"]),text(&e["contact_id"])));
                        }
                        ui.separator();
                    }
                });
            }
            if let Some(couplings)=report["target_couplings"].as_array(){
                ui.collapsing("Shared-variable target pairs",|ui|{
                    for c in couplings.iter().filter(|c|c["a_measurement_id"]==item["measurement_id"]||c["b_measurement_id"]==item["measurement_id"]){
                        ui.label(format!("{} / {} · shared {}",text(&c["a_measurement_id"]),text(&c["b_measurement_id"]),text(&c["shared_candidate_variable_ids"])));
                    }
                });
            }
            ui.small("Graph loops and candidate links are structural, not scalar stack-up terms, independence, or measured sensitivity.");
        }
        Job::ParametricAllocationCompare=>{
            ui.heading("Paired allocation comparison");
            ui.label(format!("Cost: {} → {} {} (Δ {})",text(&report["before_cost_per_unit"]),text(&report["after_cost_per_unit"]),
                text(&report["cost_unit"]),text(&report["cost_change_per_unit"])));
            ui.label(format!("Sample policy: {} → {}",text(&report["before_meets_sample_policy"]),text(&report["after_meets_sample_policy"])));
            ui.group(|ui|{ui.label("Joint transitions");transitions(ui,"joint-paired-transition",&report["joint"]);});
            ui.group(|ui|{
                ui.label(format!("Target {}",text(&item["measurement_id"])));
                transitions(ui,"target-paired-transition",&item["pass"]);
                ui.label(format!("Mean value change: {} mm · mean margin change: {} mm",text(&item["observed_mean_value_change_mm"]),text(&item["observed_mean_signed_margin_change_mm"])));
                ui.label(format!("Jointly resolved: {}",text(&item["jointly_resolved_records"])));
            });
            ui.collapsing("Changed allocation choices",|ui|{
                for c in report["changes"].as_array().into_iter().flatten(){
                    ui.label(format!("{} · offset scale {} → {} · cost {} → {}",text(&c["variable_id"]),
                        text(&c["before"]["offset_scale"]),text(&c["after"]["offset_scale"]),text(&c["before"]["cost_per_unit"]),text(&c["after"]["cost_per_unit"])));
                }
            });
            ui.collapsing("Unknown and changing record examples",|ui|{
                for e in report["examples"].as_array().into_iter().flatten().take(256){
                    ui.label(format!("#{} · {} → {} · {} / {}",text(&e["record_index"]),text(&e["before_joint"]),text(&e["after_joint"]),text(&e["before_status"]),text(&e["after_status"])));
                }
                ui.label(format!("Omitted examples: {}",text(&report["omitted_transition_examples"])));
            });
            ui.small("Finite paired records only; unknowns are not failures. Offset-scale changes are not approved drawing-tolerance revisions.");
        }
        Job::ParametricTargets=>{
            ui.heading(format!("Functional target · {}",text(&item["id"])));
            ui.label(format!("Nominal: {} mm",text(&item["geometry"]["value_mm"])));
            ui.label(format!("Kind: {} · limits: {}",text(&item["kind"]),text(&item["limits_mm"])));
            ui.label(format!("Native A: {} · B: {}",text(&item["a_trim_classifier"]),text(&item["b_trim_classifier"])));
            ui.label(format!("Geometry error sum: {} mm",text(&item["geometric_error_sum_mm"])));
            ui.label(text(&item["status"]));
            for (name,w) in [("Witness A",&item["a"]),("Witness B",&item["b"])]{
                if let Some(f)=key(&w["face"]){
                    if ui.selectable_label(selected.as_ref()==Some(&f),format!("{name} · {} #{} · UV {}",f.occurrence_key,f.topology_id,text(&w["uv"]))).clicked(){*selected=Some(f);show_geometry=true;}
                }
            }
            if ui.button("Show nominal witness dimension").clicked(){
                if let Some(f)=key(&item["a"]["face"]){*selected=Some(f);show_geometry=true;}
            }
            if let Some(paths)=item["path_search"]["paths"].as_array(){
                ui.collapsing(format!("Reviewed graph paths ({})",paths.len()),|ui|{
                    ui.label(format!("Incomplete search: {}",text(&item["path_search"]["incomplete"])));
                    for path in paths.iter().take(32){ui.label(format!("{} · contacts {}",text(&path["occurrences"]),text(&path["contact_ids"])));}
                });
            }
            ui.small("Nominal witness geometry; graph paths are connectivity only. A reviewed input is not a solved tolerance chain.");
        }
        Job::ParametricScenarioEdit=>{
            ui.heading(format!("Revision {} → {}",text(&report["parent_revision_id"]),text(&report["revision_id"])));
            ui.label(format!("Reviewer: {} · source: {}",text(&report["reviewer"]),text(&report["source"])));
            ui.label(format!("{} · {}",text(&item["category"]),text(&item["object_id"])));
            ui.label(format!("Before: {}",text(&item["before"])));
            ui.label(format!("After: {}",text(&item["after"])));
            ui.label(format!("Evidence: {}",text(&item["evidence"])));
            ui.colored_label(Color32::YELLOW,"No solve performed on revised model; previous solver results are invalid.");
            ui.label(format!("Process review required: {}",text(&report["process_review_required_for_variables"])));
            let revision=&report["structural_revision"];
            if revision.is_object(){
                ui.label(format!("Conflict findings added {} · removed {} · retained {}",
                    revision["added_finding_keys"].as_array().map_or(0,Vec::len),
                    revision["removed_finding_keys"].as_array().map_or(0,Vec::len),
                    revision["retained_finding_keys"].as_array().map_or(0,Vec::len)));
                if revision["requires_conflict_resolution_before_use"]==true{
                    ui.colored_label(Color32::YELLOW,"Revised scenario still contains structural conflicts.");
                }
                ui.collapsing("Conflict changes",|ui|{
                    for (label,k) in [("Added","added_finding_keys"),("Removed","removed_finding_keys"),("Retained","retained_finding_keys")]{
                        for f in revision[k].as_array().into_iter().flatten(){
                            ui.label(format!("{label}: {} · measurements {} · contacts {}",text(&f["kind"]),text(&f["measurement_ids"]),text(&f["contact_ids"])));
                        }
                    }
                });
                for impact in revision["impacts"].as_array().into_iter().flatten().filter(|v|v["edit_category"]==item["category"]&&v["object_id"]==item["object_id"]){
                    ui.collapsing("Related model objects",|ui|{
                        ui.label(format!("Targets before {} · after {}",text(&impact["before_related_target_ids"]),text(&impact["after_related_target_ids"])));
                        ui.label(format!("Variables {} · contacts {}",text(&impact["affected_variable_ids"]),text(&impact["affected_contact_ids"])));
                        for face in impact["affected_faces"].as_array().into_iter().flatten(){
                            if let Some(f)=key(face){if ui.small_button(format!("Nominal face {} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}}
                        }
                    });
                }
                ui.small("Structural reachability is not a numerical sensitivity or feasibility result.");
            }
        }
        Job::ParametricKnowledge=>{
            ui.heading("Reviewed knowledge suggestion");
            ui.label(format!("Catalog {} · revision {}",text(&report["catalog_id"]),text(&report["catalog_revision"])));
            ui.label(format!("{} · nominal {} {}",text(&item["id"]),text(&item["nominal_lookup_size"]),text(&item["characteristic_unit"])));
            ui.colored_label(Color32::YELLOW,"Suggestion only; standard edition, applicability and design intent require review.");
            for (label,key) in [("Tolerance source","standard_rule"),("Process observations","process_rule")]{
                if let Some(rule)=item.get(key).filter(|r|!r.is_null()){
                    ui.collapsing(label,|ui|{
                        for k in ["id","specification","sample_count","mean_signed_offset","sample_sigma","observed_signed_offset_range","cost_per_feature","cost_unit"]{
                            if let Some(v)=rule.get(k){ui.label(format!("{k}: {}",text(v)));}
                        }
                        for k in ["document","edition","clause_or_table","evidence"]{
                            if let Some(v)=rule["source"].get(k){ui.label(format!("{k}: {}",text(v)));}
                        }
                    });
                }
            }
            ui.label(format!("Suggested size limits: {}",text(&item["suggested_absolute_size_limits"])));
            ui.label(format!("Observed process range inside deviation: {}",text(&item["observed_process_range_inside_suggested_deviation"])));
        }
        Job::ParametricDatumTargets=>{
            ui.heading("Unconfirmed 3-2-1 datum target hypotheses");
            ui.label(format!("Geometry checks: {} · search truncated: {}",text(&report["geometry_checks"]),text(&report["hypothesis_search_truncated"])));
            if item.get("primary_targets").is_some(){
                ui.label(format!("{} · row ranks {}/{}/{}",text(&item["id"]),text(&item["primary_row_rank"]),
                    text(&item["primary_secondary_row_rank"]),text(&item["total_row_rank"])));
                for (label,k) in [("Primary target points","primary_targets"),("Secondary target points","secondary_targets")]{
                    if let Some(list)=item[k].as_array(){ui.group(|ui|{ui.label(label);for t in list{
                        if let Some(f)=key(&t["face"]){if ui.selectable_label(selected.as_ref()==Some(&f),format!("{} #{} · UV {}",f.occurrence_key,f.topology_id,text(&t["uv"]))).clicked(){*selected=Some(f);show_geometry=true;}}
                    }});}
                }
                if let Some(f)=key(&item["tertiary_target"]["face"]){
                    if ui.selectable_label(selected.as_ref()==Some(&f),format!("Tertiary · {} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
                }
            }
            if let Some(list)=report["feature_hypotheses"].as_array(){ui.collapsing("Feature tolerance hypotheses",|ui|{
                for f in list.iter().take(128){if let Some(k)=key(&f["face"]){
                    if ui.selectable_label(selected.as_ref()==Some(&k),format!("{} #{} · {}",k.occurrence_key,k.topology_id,text(&f["categories"]))).clicked(){*selected=Some(k);show_geometry=true;}
                }}
            });}
            ui.small("Point-normal rank only; neither a standards-compliant datum frame nor an approved tolerance.");
        }
        Job::ParametricContribution=>{
            ui.heading(format!("Signed contribution · {}",text(&item["measurement_id"])));
            ui.label(format!("In-box records {} · outside {}",text(&report["in_box_records"]),text(&report["outside_records"])));
            ui.label(format!("Linearized σ: {} mm",text(&item["linearized_sigma_mm"])));
            ui.label(text(&item["status"]));
            if let Some(list)=item["contributions"].as_array(){
                let mut sorted:Vec<_>=list.iter().take(128).collect();
                sorted.sort_by(|a,b|b["signed_share"].as_f64().unwrap_or(0.0).abs().total_cmp(&a["signed_share"].as_f64().unwrap_or(0.0).abs()));
                let max=sorted.iter().filter_map(|v|v["signed_share"].as_f64().filter(|v|v.is_finite())).map(f64::abs).fold(0.0_f64,f64::max);
                for v in sorted{
                    let name=text(&v["variable_id"]);let slope=text(&v["slope_mm_per_unit"]);
                    if let Some(x)=v["signed_share"].as_f64().filter(|x|x.is_finite()){
                        let color=if x<0.0{Color32::from_rgb(80,160,235)}else{Color32::from_rgb(240,130,80)};
                        ui.add(egui::ProgressBar::new((x.abs()/max.max(1e-15)) as f32).fill(color)
                            .text(format!("{name}: {:+.2}% · slope {slope}",x*100.0)));
                    }else{ui.label(format!("{name}: unavailable · {}",text(&v["slope_status"])));}
                    if let Some(faces)=v["associated_faces"].as_array(){ui.horizontal_wrapped(|ui|{
                        for f in faces.iter().take(32){if let Some(k)=key(&f["face"]){
                            if ui.small_button(format!("{} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}
                        }}
                    });}
                }
            }
            ui.small("Signed local variance shares may be negative or exceed 100%. Shared-variable face colors are nonadditive indicators, not displacement.");
            if item["face_indicators"].as_array().is_some_and(|a|a.iter().any(|f|f["dominant_signed_share"].as_f64().is_some()))&&
                ui.button("Show linked-face contribution map").clicked(){show_geometry=true;}
        }
        _=>{}
    }show_geometry
}
