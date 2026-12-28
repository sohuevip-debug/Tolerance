//! Multi-stage engineering summary over the existing revision-pinned project.
//! Only current reports are included; exact JSON remains the evidence source.
use std::{fmt::Write as _,io::Write as _,fs,path::Path};
use serde_json::Value;
use crate::{Project,Report,Job,report_hash,nonce};
fn cell(s:&str)->String{
    // Plain table content; do not allow input markdown or HTML to alter report.
    s.replace('&',"&amp;").replace('<',"&lt;").replace('>',"&gt;").replace('|',"&#124;")
        .replace('\r'," ").replace('\n'," ").replace('!',"&#33;").replace('[',"&#91;").replace(']',"&#93;")
        .replace('*',"&#42;").replace('_',"&#95;").replace('~',"&#126;").replace('`',"&#96;")
}
fn simple(v:&Value)->Option<String>{
    match v{
        Value::Number(n)=>Some(n.to_string()),
        Value::Bool(b)=>Some(b.to_string()),
        Value::String(s)=>Some(cell(&s.chars().take(500).collect::<String>())),
        Value::Array(a) if a.len()<=4&&a.iter().all(Value::is_number)=>Some(a.iter().map(Value::to_string).collect::<Vec<_>>().join(" – ")),
        _=>None,
    }
}
fn first(v:&Value,keys:&[&str])->String{
    keys.iter().find_map(|k|v.get(*k).and_then(simple)).unwrap_or_else(||"—".into())
}
fn metrics(out:&mut String,v:&Value,keys:&[&str]){
    for &k in keys{if let Some(x)=v.get(k).and_then(simple){let _=writeln!(out,"- **{}:** {}",cell(k),x);}}
}
fn target_table(out:&mut String,v:&Value){
    let rows=["targets","measurements","summaries","outputs"].iter().find_map(|k|v.get(*k).and_then(Value::as_array));
    let Some(rows)=rows else{return};
    if rows.is_empty(){return}
    out.push_str("\n| Functional target | Limits mm | Nominal / observed mm | Pass fraction / bounds | Known failures |\n|---|---|---|---|---|\n");
    for row in rows.iter().take(256){
        let _=writeln!(out,"| {} | {} | {} | {} | {} |",
            first(row,&["measurement_id","id","contact_id"]),
            first(row,&["limits_mm","allowed_gap_mm"]),
            first(row,&["nominal_mm","baseline_mm","value_mm","observed_mean_mm","observed_range_mm"]),
            first(row,&["pass_fraction_bounds","conditional_pass_fraction","observed_pass_fraction"]),
            first(row,&["observed_out_of_limits","resolved_fail"]));
    }
    if rows.len()>256{let _=writeln!(out,"\n{} additional target rows omitted; see the complete JSON report.",rows.len()-256);}
}
fn render_joint(out:&mut String,v:&Value){
    out.push_str("\n### Reviewed mixed ideal-mate constraints\n");
    metrics(out,v,&["projection_equation_residual","limitations"]);
    metrics(out,&v["constraint_system"]["mobility"],&["constraint_rows","independent_constraint_rank","remaining_infinitesimal_dof","redundant_constraint_rows"]);
    let a=&v["analysis"];
    out.push_str("\n| Constraint | Worst margin mm | Certified in linear model |\n|---|---:|---|\n");
    for c in a["constraints"].as_array().into_iter().flatten().take(256){
        let _=writeln!(out,"| {} | {} | {} |",first(c,&["id"]),first(c,&["worst_margin_mm"]),first(c,&["worst_case_certified_in_linear_model"]));
    }
    if let Some(q)=a.get("quality").filter(|q|q.is_object()){
        out.push_str("\n### Conditional process evidence\n");
        metrics(out,q,&["source","method","records","in_box","out_of_box","accepted_in_box","rejected_in_box","conditional_pass_fraction","all_records_pass_fraction_bounds","status"]);
        out.push_str("\nEvidence is scoped to supplied records and the reviewed linear domain. Out-of-box records are unknown; no production yield inferred.\n");
    }else{out.push_str("\nNo supplied process evidence; quality fraction unavailable.\n");}
    if let Some(o)=a.get("optimization").filter(|x|x.is_object()){
        out.push_str("\n### Mixed allocation proposal — not applied\n");
        metrics(out,o,&["status"]);metrics(out,&o["allocation"],&["cost_model_source","surrogate_cost","dual_cost_lower_bound","relative_optimality_gap"]);
        out.push_str("\n| Variable | Unit | Proposed half-width | Source |\n|---|---|---:|---|\n");
        for a in o["allocation"]["allocations"].as_array().into_iter().flatten().take(128){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(a,&["variable_id"]),first(a,&["unit"]),first(a,&["half_width"]),first(a,&["source"]));
        }
        out.push_str("\n| Re-evaluated constraint | Proposed margin mm | Certified in linear model |\n|---|---:|---|\n");
        for a in o["final_constraints"].as_array().into_iter().flatten().take(256){
            let _=writeln!(out,"| {} | {} | {} |",first(a,&["id"]),first(a,&["worst_margin_mm"]),first(a,&["worst_case_certified_in_linear_model"]));
        }
    }
}
fn render_shared(out:&mut String,v:&Value){
    out.push_str("\n### Shared axial target intervals\n\n");
    out.push_str("| Target | Nominal mm | Worst min mm | Worst max mm | Acceptance mm | Individual decision |\n|---|---:|---:|---:|---|---|\n");
    for o in v["outputs"].as_array().into_iter().flatten().take(64){
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(o,&["id"]),first(o,&["nominal_mm"]),first(o,&["worst_min_mm"]),first(o,&["worst_max_mm"]),first(o,&["acceptance_limits_mm"]),first(o,&["worst_case_pass"]));
    }
    out.push_str("\nInterval-span contributions are descriptive worst-case widths, not statistical variance contributions, yield or physical clearance. Zero total span has no share.\n");
    match crate::shared_review::contributions(v){
        Ok(targets)=>for t in targets{
            let _=writeln!(out,"\n**{}** · total span {:.6} mm\n",cell(&t.target_id),t.total_span_mm);
            out.push_str("| Variable | Signed coefficient | Contribution interval mm | Span mm | Span share |\n|---|---:|---|---:|---:|\n");
            for c in t.variables.iter().filter(|c|c.coefficient!=0.){
                let pct=c.span_share.map(|x|format!("{:.2}%",100.*x)).unwrap_or_else(||"—".into());
                let _=writeln!(out,"| {} | {:+.6} | [{:+.6}, {:+.6}] | {:.6} | {} |",cell(&c.variable_id),c.coefficient,c.signed_interval_mm[0],c.signed_interval_mm[1],c.span_mm,pct);
            }
        },
        Err(e)=>{let _=writeln!(out,"\nContribution evidence unavailable: {}",cell(&e));}
    }
    if let Some(o)=v.get("optimization").filter(|v|v.is_object()){
        out.push_str("\n### New symmetric allocation proposal (not applied)\n");
        metrics(out,o,&["status"]);metrics(out,&o["allocation"],&["cost_model_source","surrogate_cost","dual_cost_lower_bound","relative_optimality_gap"]);
        out.push_str("\n| Variable | Proposed half-width mm | Source |\n|---|---:|---|\n");
        for a in o["allocation"]["allocations"].as_array().into_iter().flatten().take(128){
            let _=writeln!(out,"| {} | {} | {} |",first(a,&["variable_id"]),first(a,&["half_width"]),first(a,&["source"]));
        }
        out.push_str("\n| Target | Proposed minimum mm | Proposed maximum mm | Limits mm |\n|---|---:|---:|---|\n");
        for a in o["proposed_outputs"].as_array().into_iter().flatten().take(64){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(a,&["id"]),first(a,&["worst_min_mm"]),first(a,&["worst_max_mm"]),first(a,&["acceptance_limits_mm"]));
        }
    }
}
fn ids(v:&Value)->String{
    let Some(a)=v.as_array() else{return "—".into()};
    if a.is_empty(){return "none".into()}
    let mut result=a.iter().take(32).map(|x|simple(x).unwrap_or_else(||"—".into())).collect::<Vec<_>>().join(", ");
    if a.len()>32{let _=write!(result," (+{} more; see JSON)",a.len()-32);}
    result
}
fn render_review(out:&mut String,r:&Value){
    metrics(out,r,&["reviewer","source","scope_evidence","model_id","training_data_id","candidate_search_incomplete","omitted_search_pairs","omitted_draft_contacts","unselected_ranked_pairs","pairs_without_retained_candidates","scope_coverage_gaps_reported","requires_scalar_conflict_resolution_before_use","pose_only_sliding_contacts_excluded"]);
    let _=writeln!(out,"- Unselected occurrences: {}",ids(&r["unselected_occurrences"]));
    if let Some(a)=r.get("structural_review_advisories").filter(|a|a.is_object()){
        out.push_str("\n### Structural review advisories\n");
        for k in ["cross_component_target_ids","targets_with_multiple_equally_near_references","targets_with_unbound_endpoint_faces","targets_without_potential_nonfixed_variables","nonfixed_variables_without_structural_target_link","nonzero_fixed_occurrences"]{
            let _=writeln!(out,"- {}: {}",cell(k),ids(&a[k]));
        }
        metrics(out,a,&["multiply_bound_nonfixed_effect_channel_count","equivalent_nonfixed_variable_action_count"]);
    }
    out.push_str("\n| Reviewed mate | Candidate index | Original role | Confirmed role | Raw score margin | Originally abstained | Override evidence |\n|---|---:|---|---|---:|---|---|\n");
    for t in r["traces"].as_array().into_iter().flatten().take(256){
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} |",first(t,&["mate_id"]),first(t,&["ranked_candidate_index"]),first(t,&["original_role"]),first(t,&["confirmed_role"]),first(t,&["score_margin"]),first(t,&["original_abstention"]),first(t,&["override_evidence"]));
    }
    out.push_str("\nAI rank is not engineering evidence or a calibrated probability. Review is scoped to selected candidates, and does not establish numerical feasibility.\n");
}
fn render_allocation_advice(out:&mut String,v:&Value){
    let a=&v["allocation"];let r=&v["structural_policy_advice"];
    metrics(out,a,&["status","cost_unit","baseline_index","recommended_index","cost_change_from_baseline","nominal_within_all_limits"]);
    metrics(out,r,&["sample_qualified_alternative_count","equivalent_nonfixed_action_pair_count","all_numeric_gates_individually_reachable","numeric_gates_jointly_reachable","sample_recommendation_without_detected_scalar_conflicts"]);
    let _=writeln!(out,"- Nonfixed variables without structural target link: {}",ids(&r["nonfixed_variables_without_structural_target_link"]));
    out.push_str("\n| Policy gate | Target | Required | Best observed | Satisfying alternatives | Best alternative |\n|---|---|---:|---:|---:|---:|\n");
    for g in r["policy_gates"].as_array().into_iter().flatten().take(256){
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(g,&["gate"]),first(g,&["measurement_id"]),first(g,&["required"]),first(g,&["best_observed"]),first(g,&["satisfying_alternative_count"]),first(g,&["best_alternative_index"]));
    }
    if let Some(f)=r["scalar_conflict_findings"].as_array(){
        let _=writeln!(out,"\nDetected scalar conflict findings: {}",f.len());
        for x in f.iter().take(256){
            let _=writeln!(out,"- {} · measurements {} · contacts {}",first(x,&["kind"]),ids(&x["measurement_ids"]),ids(&x["contact_ids"]));
        }
    }
    if let Some(c)=v.get("recommended_vs_baseline").filter(|c|c.is_object()){
        out.push_str("\n### Recommended evaluated option compared with baseline\n");
        metrics(out,c,&["before_index","after_index","cost_delta_per_unit","before_joint_pass_bounds","after_joint_pass_bounds","joint_conservative_pass_fraction_delta","unknown_fraction_delta"]);
    }else{out.push_str("\nNo sample-policy recommendation is available; the highest observed pass option is diagnostic only.\n");}
    out.push_str("\n| Changed variable | Baseline level | Proposed level | Isolated pass change | Conditional pass change | Related targets | Equivalent nonfixed actions |\n|---|---|---|---:|---:|---|---|\n");
    for c in v["changes"].as_array().into_iter().flatten().take(256){
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} |",first(c,&["variable_id"]),first(&c["baseline_level"],&["id"]),first(&c["recommended_level"],&["id"]),first(&c["isolated_from_baseline"],&["joint_conservative_pass_fraction_delta"]),first(&c["conditional_at_recommended_context"],&["joint_conservative_pass_fraction_delta"]),ids(&c["structurally_related_target_ids"]),ids(&c["equivalent_nonfixed_action_variable_ids"]));
    }
    out.push_str("\nSeparate gate attainment does not imply a simultaneously qualifying option. Finite evaluated alternatives are not global optimization, causal effects, inferred process capability or engineering release. No proposal is applied.\n");
}
fn render_workflow(out:&mut String,v:&Value){
    metrics(out,v,&["workflow_id","status","requested_stage","executed_stage","analysis_blocked_reason","structural_graph_location","engineering_release_authorized","cad_or_pmi_modified"]);
    if v.get("requested_stage").is_some()&&v["executed_stage"].is_null(){
        out.push_str("\nNumerical stage not executed. Review/correction evidence only.\n");
    }
    let r=&v["review"];
    render_review(out,r);
    let _=writeln!(out,"- Additional reviewed measurement IDs: {}",ids(&v["added_measurement_ids"]));
    let graph=v.get("structural_graph").filter(|g|g.is_object()).unwrap_or(&r["structural_audit"]);
    if graph.is_object(){
        metrics(out,graph,&["total_contact_cycle_rank","exact_scalar_limit_conflict_count","unbound_reviewed_face_count","sliding_contacts_excluded_from_scalar_checks"]);
    }else{out.push_str("\nNo manufacturing structural graph in this result.\n");}
    if let Some(q)=v.get("nominal_pose").filter(|q|q.is_object()){
        out.push_str("\n### Nominal local pose\n");
        metrics(out,q,&["locally_satisfied","status"]);
    }
    if let Some(q)=v.get("nominal_manufacturing_case").filter(|q|q.is_object()){
        out.push_str("\n### Nominal local manufacturing case\n");
        metrics(out,q,&["id","status","diagnostic"]);
        out.push_str("\n| Target | Nominal observed mm | Within engineering limits |\n|---|---:|---|\n");
        for t in q["measurements"].as_array().into_iter().flatten().take(256){
            let _=writeln!(out,"| {} | {} | {} |",first(t,&["id"]),first(t,&["value_mm"]),first(t,&["within_limits"]));
        }
    }
    if let Some(q)=v.get("explicit_cases").filter(|q|q.is_object()){
        out.push_str("\n### Explicit cases\n");
        metrics(out,q,&["satisfied_cases","unresolved_cases","all_observed_within_limits"]);
        target_table(out,q);
    }
    if let Some(q)=v.get("process_quality").filter(|q|q.is_object()){
        out.push_str("\n### Supplied process records\n");
        metrics(out,q,&["in_box","out_of_box","locally_resolved","unresolved_in_box","accepted","rejected","all_records_pass_fraction_bounds","omitted_trace_records"]);
        target_table(out,q);
    }
    out.push_str("\nSeparate local numerical evidence only. Missing stages are not passes. No engineering release or inferred production yield.\n");
}
fn render_replay(out:&mut String,v:&Value){
    metrics(out,v,&["replay_id","engineering_source","status","nominal_warm_start_requested","expected_count","reproduced_count","mismatch_count","unresolved_expected_count","expected_values_reproduced"]);
    metrics(out,&v["case"],&["id","status","warm_started","cold_retried","diagnostic"]);
    if let (Some(vars),Some(values))=(v["reviewed_variables"].as_array(),v["case"]["values"].as_array()){
        if vars.len()==values.len()&&v["variable_order"].as_array().is_some_and(|order|order.len()==vars.len()&&order.iter().zip(vars).all(|(id,var)|id==&var["id"])){
            out.push_str("\n| Reviewed variable | Offset | Unit | Reviewed bounds | Source |\n|---|---:|---|---|---|\n");
            for (var,value) in vars.iter().zip(values).take(256){
                let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(var,&["id"]),simple(value).unwrap_or_else(||"—".into()),first(var,&["unit"]),first(var,&["reviewed_bounds"]),first(var,&["source"]));
            }
            if vars.len()>256{let _=writeln!(out,"\n{} additional variables in the JSON report.",vars.len()-256);}
        }else{out.push_str("\nVariable provenance unavailable: offset identity/order mismatch.\n");}
    }else{out.push_str("\nReviewed variable provenance not present in this report.\n");}
    out.push_str("\n| Target | Limits mm | Nominal mm | Replay mm | Deviation mm | Within limits | Expected mm | Allowed difference mm | Actual difference mm | Reproduction status |\n|---|---|---:|---:|---:|---|---:|---:|---:|---|\n");
    for t in v["targets"].as_array().into_iter().flatten().take(256){
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |",first(t,&["measurement_id"]),first(t,&["limits_mm"]),first(&t["nominal"]["geometry"],&["value_mm"]),first(&t["case"]["geometry"],&["value_mm"]),first(t,&["deviation_mm"]),first(t,&["case_within_limits"]),first(t,&["expected_mm"]),first(t,&["allowed_difference_mm"]),first(t,&["reproduction_difference_mm"]),first(t,&["expectation_status"]));
    }
    out.push_str("\nReproducing a prior calculation is independent of satisfying engineering limits. Rigid mesh motion is distinct from local manufactured witness offsets. No global feasibility certificate.\n");
}
fn render_revision(out:&mut String,v:&Value){
    metrics(out,v,&["parent_revision_id","revision_id","reviewer","source","status","invalidate_old_solver_results"]);
    let _=writeln!(out,"- Variables requiring new process review: {}",ids(&v["process_review_required_for_variables"]));
    let r=&v["structural_revision"];
    metrics(out,r,&["requires_conflict_resolution_before_use"]);
    for (label,k) in [("Added","added_finding_keys"),("Removed","removed_finding_keys"),("Retained","retained_finding_keys")]{
        if let Some(a)=r[k].as_array(){
            let _=writeln!(out,"\n### {} conflict-finding keys ({})\n",label,a.len());
            for f in a.iter().take(256){
                let _=writeln!(out,"- {} · measurements {} · contacts {}",first(f,&["kind"]),ids(&f["measurement_ids"]),ids(&f["contact_ids"]));
            }
            if a.len()>256{let _=writeln!(out,"- {} additional findings in JSON.",a.len()-256);}
        }
    }
    out.push_str("\n| Edit | Object | Evidence | Targets before | Targets after | Related variables | Related contacts |\n|---|---|---|---|---|---|---|\n");
    for a in v["audits"].as_array().into_iter().flatten().take(256){
        let impact=r["impacts"].as_array().into_iter().flatten().find(|i|i["edit_category"]==a["category"]&&i["object_id"]==a["object_id"]);
        let (before,after,vars,contacts)=impact.map(|i|(ids(&i["before_related_target_ids"]),ids(&i["after_related_target_ids"]),ids(&i["affected_variable_ids"]),ids(&i["affected_contact_ids"]))).unwrap_or_else(||("—".into(),"—".into(),"—".into(),"—".into()));
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} |",first(a,&["category"]),first(a,&["object_id"]),first(a,&["evidence"]),before,after,vars,contacts);
    }
    out.push_str("\nRevised inputs have not been solved. Earlier solver results must not be reused as evidence for this revised numerical scenario, even when they still match their original input stamps. A removed finding key is not proof of conflict resolution. Structural links are not numerical sensitivity.\n");
}
fn render(out:&mut String,r:&Report)->Result<(),String>{
    let _=writeln!(out,"\n## {}\n\nReport SHA-256: `{}`",cell(r.job.label()),report_hash(r)?);
    let v=&r.payload;
    metrics(out,v,&["status","basis","model","format","search_incomplete","candidate_search_incomplete","omitted_search_pairs",
        "requires_engineering_confirmation","locally_satisfied","nominal_within_all_limits","meets_reviewed_risk_policy","recommended_index",
        "baseline_index","cost_change_from_baseline","termination","joint_pass_shortfall","unknown_fraction_excess"]);
    if matches!(r.job,Job::Shared|Job::OptimizeShared){render_shared(out,v);}
    if matches!(r.job,Job::JointFit|Job::OptimizeJointFit){render_joint(out,v);}
    metrics(out,v,&["accepted","rejected","out_of_box","unresolved_in_box","all_records_pass_fraction_bounds","unknown_fraction"]);
    if let Some(q)=v.get("quality"){metrics(out,q,&["accepted","rejected","out_of_box","unresolved_in_box","all_records_pass_fraction_bounds"]);}
    if matches!(r.job,Job::FloatingCaseQualification|Job::FloatingCaseProcessOptions|Job::FloatingCaseSensitivity|Job::FloatingCaseInteractions|Job::FloatingCaseCoalitions|Job::FloatingTargetConflicts|Job::FloatingManufacturingProjection|Job::FloatingJointProjection|Job::FloatingJointAllocation|Job::FloatingJointAllocationReview|Job::FloatingAdaptiveProjection|Job::FloatingBoxExpansion|Job::FloatingJointAllocationRebuild|Job::FloatingHighdimensional|Job::FloatingObservedCover|Job::FloatingObservedRouteOptions|Job::FloatingDatumDiagnostics){
        let q=if r.job==Job::FloatingObservedRouteOptions{&v["assessment"]["analysis"]["case_qualification"]}else if r.job==Job::FloatingJointAllocationRebuild{if v["reanalysis"].is_null(){&v["original_review"]["analysis"]["case_qualification"]}else{&v["reanalysis"]["case_qualification"]}}else if matches!(r.job,Job::FloatingCaseProcessOptions|Job::FloatingCaseSensitivity|Job::FloatingCaseInteractions|Job::FloatingCaseCoalitions|Job::FloatingJointAllocationReview|Job::FloatingObservedCover){&v["analysis"]["case_qualification"]}else{&v["case_qualification"]};
        metrics(out,q,&["basis","witnessed","infeasible_in_model","unresolved","outside_domain","finite_existence_bounds"]);
        out.push_str("\n| Fixed case | Numerical qualification | Selected search nodes | Base diagnosis |\n|---|---|---|---|\n");
        for t in q["cases"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["id"]),first(t,&["status"]),first(&t["selected_search"],&["visited_nodes"]),first(&t["base_search"],&["status"]));
        }
        if r.job==Job::FloatingCaseProcessOptions{
            metrics(out,v,&["baseline_route_id","preferred_route_id","cost_unit","requires_engineering_confirmation"]);
            out.push_str("\n| Route | Numerical existence bounds | Unknown fraction | Cost per started unit | Meets policy |\n|---|---|---|---|---|\n");
            for t in v["routes"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["finite_existence_bounds"]),first(t,&["unknown_fraction"]),first(t,&["total_cost_per_started_unit"]),first(t,&["meets_finite_policy"]));
            }
        }
        if !q["influence"].is_null(){
            out.push_str("\n| Reviewed target | Kind | Compiled influence factors |\n|---|---|---|\n");
            for t in q["selected_targets"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} |",first(t,&["id"]),first(t,&["kind"]),first(t,&["influence_factor_indices"]));
            }
        }
        let g=&q["influence"];
        if !g.is_null(){
            out.push_str("\nStructural coefficient support only; not actual sensitivity.\n");
            metrics(out,g,&["total_pair_candidates"]);
            out.push_str("\n| Variable | Unit | Direct selected factors | Potential indirect selected factors |\n|---|---|---|---|\n");
            for t in g["variables"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["variable_id"]),first(t,&["unit"]),first(t,&["direct_selected_factors"]),first(t,&["potential_indirect_selected_factors"]));
            }
            out.push_str("\n| Factor index | Compiled ID | Unit | Selected | Required |\n|---|---|---|---|---|\n");
            for (i,t) in g["factors"].as_array().into_iter().flatten().enumerate(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} |",i,first(t,&["id"]),first(t,&["unit"]),first(t,&["selected"]),first(t,&["required"]));
            }
        }
        if r.job==Job::FloatingCaseSensitivity{
            metrics(out,v,&["anchor_case_id","anchor_status","requires_engineering_confirmation"]);
            out.push_str("\n| Variable | Direction | Actual delta | Unit | Transition | Existence change bounds |\n|---|---|---|---|---|---|\n");
            for t in v["variables"].as_array().into_iter().flatten(){for ch in t["challenges"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(t,&["variable_id"]),first(ch,&["direction"]),first(ch,&["actual_delta"]),first(t,&["unit"]),first(ch,&["transition"]),first(ch,&["existence_change_bounds"]));
            }}
        }else if r.job==Job::FloatingCaseInteractions{
            metrics(out,v,&["anchor_case_id","anchor_status","requires_engineering_confirmation"]);
            out.push_str("\n| Pair | A signed delta | B signed delta | States (A, B, AB) | Existence contrast | Interpretation |\n|---|---|---|---|---|---|\n");
            for t in v["pairs"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {}: {} {} | {}: {} {} | {} | {} | {} |",first(t,&["id"]),first(&t["a"],&["variable_id"]),first(&t["a"],&["actual_delta"]),first(&t["a"],&["unit"]),first(&t["b"],&["variable_id"]),first(&t["b"],&["actual_delta"]),first(&t["b"],&["unit"]),first(t,&["statuses"]),first(t,&["interaction_bounds"]),first(t,&["interpretation"]));
            }
            out.push_str("\nFour-state discrete contrast; not derivative, covariance or manufacturing yield.\n");
        }else if r.job==Job::FloatingCaseCoalitions{
            metrics(out,v,&["anchor_status","full_status","full_mixed_existence_contrast_bounds","minimal_infeasible_masks","minimal_recovery_masks","requires_engineering_confirmation"]);
            out.push_str("\n| Mask | Active variables | Numerical status | Minimal loss | Minimal recovery |\n|---|---|---|---|---|\n");
            for t in v["states"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["mask"]),first(t,&["active_variable_ids"]),first(t,&["status"]),first(t,&["minimal_infeasible_on_reviewed_subset_lattice"]),first(t,&["minimal_recovery_on_reviewed_subset_lattice"]));
            }
            out.push_str("\nFinite signed perturbation combinations only; no continuous sensitivity or yield.\n");
        }else if r.job==Job::FloatingTargetConflicts{
            let d=&v["target_conflicts"];
            metrics(out,d,&["case_id","baseline_status","status","retained_infeasible_target_indices","witnessed_essential_target_indices","not_proven_essential_target_indices","removed_target_indices","query_budget_exhausted","requires_engineering_confirmation"]);
            out.push_str("\n| Target index | Kind | Reviewed ID |\n|---|---|---|\n");
            for (i,t) in q["selected_targets"].as_array().into_iter().flatten().enumerate(){
                let _=writeln!(out,"| {} | {} | {} |",i,first(t,&["kind"]),first(t,&["id"]));
            }
            out.push_str("\n| Omitted target | Candidate target indices | Numerical status | Accepted removal |\n|---|---|---|---|\n");
            for t in d["attempts"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["removed_target_index"]),first(t,&["retained_candidate_indices"]),first(t,&["status"]),first(t,&["accepted_removal"]));
            }
            out.push_str("\nCounterfactual diagnosis only; no engineering release or tolerance removal.\n");
        }else if r.job==Job::FloatingManufacturingProjection{
            let d=&v["manufacturing_projection"];
            metrics(out,d,&["anchor_case_id","anchor_status","variable_id","unit","original_domain","status","possible_outer_intervals","proven_empty_intervals","witnessed_values","requires_engineering_confirmation"]);
            out.push_str("\n| Closed interval | Numerical status | Witnessed value |\n|---|---|---|\n");
            for t in d["slices"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} |",first(t,&["interval"]),first(t,&["status"]),first(t,&["witnessed_variable_value"]));
            }
            if d["options"].as_array().is_some_and(|a|!a.is_empty()){
                out.push_str("\n| Reviewed candidate | Interval | Numerical status | Witnessed value | Known empty intersections |\n|---|---|---|---|---|\n");
                for t in d["options"].as_array().into_iter().flatten(){
                    let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["interval"]),first(t,&["status"]),first(t,&["witnessed_variable_value"]),first(t,&["known_empty_intersections"]));
                }
            }
            out.push_str("\nNecessary outer projection conditional on other fixed offsets. Candidate witness is existential only; not a guaranteed allowable tolerance interval or engineering approval.\n");
        }else if r.job==Job::FloatingJointProjection{
            let d=&v["joint_projection"];
            metrics(out,d,&["anchor_case_id","anchor_status","axes","status","possible_outer_cell_ids","proven_empty_cell_ids","fixed_adjustable_sufficient_cell_ids","requires_engineering_confirmation"]);
            out.push_str("\n| Cell | Joint intervals | Numerical status | Joint witness | Fixed-adjustable full-box proof |\n|---|---|---|---|---|\n");
            for t in d["cells"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["intervals"]),first(t,&["status"]),first(t,&["joint_witness"]),first(&t["result"]["fixed_adjustable_box_certificate"],&["fully_enclosed"]));
            }
            out.push_str("\nJoint coordinates are not recombined marginal results. Non-excluded cells are not guaranteed feasible.\n");
        }else if r.job==Job::FloatingJointAllocation{
            let d=&v["joint_allocation"];
            metrics(out,d,&["axis_order","axes","anchor_case_id","baseline_option_id","cost_unit","comparable_cost_scope","maximum_recurring_cost_per_started_unit","status","pareto_option_ids","unresolved_option_ids","requires_engineering_confirmation"]);
            out.push_str("\n| Candidate | Route | Proposed intervals | Process envelope | Cost | Whole-box proof | Screen | Dominated by |\n|---|---|---|---|---|---|---|---|\n");
            for t in d["options"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["process_route_id"]),first(t,&["proposed_intervals"]),first(t,&["reviewed_process_envelope"]),first(t,&["recurring_cost_per_started_unit"]),first(t,&["proof_kind"]),first(t,&["screening_status"]),first(t,&["dominated_by_option_ids"]));
            }
            out.push_str("\nPareto among proven-eligible reviewed options, not global optimization, physical assembly assurance or tolerance release. Unknown alternatives remain open.\n");
        }else if r.job==Job::FloatingJointAllocationReview{
            metrics(out,v,&["selected_option_id","status","reviewer","requires_engineering_confirmation","cad_or_pmi_modified","engineering_release_authorized"]);
            out.push_str("\n| Review gate | Satisfied |\n|---|---|\n");
            for t in v["gates"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} |",first(t,&["name"]),first(t,&["satisfied"]));
            }
            let p=&v["proposal"];
            if !p.is_null(){
                metrics(out,&p["revision"],&["parent_revision_id","proposed_revision_id","source"]);
                out.push_str("\n| Variable | Unit | Original | Proposed | Independent evidence |\n|---|---|---|---|---|\n");
                for c in p["revision"]["changes"].as_array().into_iter().flatten(){
                    let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(c,&["variable_id"]),first(c,&["unit"]),first(c,&["expected_original"]),first(c,&["proposed"]),first(c,&["independent_engineering_evidence"]));
                }
            }
            out.push_str("\nVersioned proposal only. Reanalysis mandatory; no automatic model/drawing modification or engineering release.\n");
        }else if r.job==Job::FloatingAdaptiveProjection{
            let d=&v["adaptive_projection"];
            metrics(out,d,&["axes","root_intervals","queries_used","query_budget_exhausted","leaf_ids","possible_outer_leaf_ids","sufficient_leaf_ids","proven_empty_leaf_ids","unresolved_leaf_ids","piecewise_sufficient_cover","cover_status"]);
            out.push_str("\n| Node | Parent | Depth | Intervals | Status | Leaf reason |\n|---|---|---|---|---|---|\n");
            for t in d["nodes"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["parent_id"]),first(t,&["depth"]),first(t,&["intervals"]),first(t,&["status"]),first(t,&["leaf_reason"]));
            }
            out.push_str("\nUnresolved leaves remain in outer possibilities; not manufacturing yield.\n");
        }else if r.job==Job::FloatingBoxExpansion{
            let d=&v["box_expansion"];
            metrics(out,d,&["seed_id","axes","status","query_budget_exhausted"]);
            metrics(out,&d["candidate_draft"],&["proposed_intervals","supporting_query_index","process_envelope_source","requires_new_cost_review"]);
            out.push_str("\n| Query | Face | Intervals | Accepted |\n|---|---|---|---|\n");
            for t in d["attempts"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["query_index"]),first(t,&["face"]),first(t,&["intervals"]),first(t,&["accepted"]));
            }
            out.push_str("\nGreedy order-dependent candidate, not global optimum. New cost review is mandatory.\n");
        }else if r.job==Job::FloatingJointAllocationRebuild{
            metrics(out,v,&["status","reviewer","requires_engineering_confirmation","engineering_release_authorized","cad_or_pmi_modified"]);
            metrics(out,&v["original_review"],&["status","selected_option_id"]);
            metrics(out,&v["reanalysis"]["joint_allocation"],&["status","pareto_option_ids","unresolved_option_ids"]);
            metrics(out,&v["revised_model_draft"],&["parent_revision_id","proposed_revision_id","selected_option_id","revised_anchor"]);
            out.push_str("\nFresh single-option reconstruction is not a new global Pareto comparison or release. Original scenario unchanged.\n");
        }else if r.job==Job::FloatingHighdimensional{
            let d=&v["highdimensional"];
            metrics(out,d,&["axes","candidate_box","status","full_fixed_adjustable_proof","crossing_structural_edges","universal_counterexample_block_ids"]);
            metrics(out,&d["full_result"],&["status","fixed_adjustable_box_certificate"]);
            out.push_str("\n| Block | Component | Axis indices | Cross-block neighbors | Conditional status |\n|---|---|---|---|---|\n");
            for t in d["blocks"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["component_id"]),first(t,&["axis_indices"]),first(t,&["crossing_neighbor_axis_indices"]),first(t,&["status"]));
            }
            out.push_str("\nConditional local slices do not establish full joint feasibility. No automatic dimensional reduction.\n");
        }else if r.job==Job::FloatingObservedCover{
            metrics(out,v,&["reviewer","source","comparability_evidence","variable_order","variable_units","requires_engineering_confirmation"]);
            metrics(out,&v["analysis"]["adaptive_projection"],&["root_intervals","cover_status"]);
            out.push_str("\n| Route | Source kind | Total weighted units | Witnessed model | Excluded model | Unknown | Finite numeric bounds |\n|---|---|---|---|---|---|---|\n");
            for t in v["routes"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["source_kind"]),first(t,&["total_units"]),first(t,&["model_witnessed_units"]),first(t,&["model_excluded_units"]),first(t,&["unknown_units"]),first(t,&["finite_weight_fraction_bounds"]));
            }
            for t in v["routes"].as_array().into_iter().flatten(){
                let _=writeln!(out,"\nRoute {}: complete record association weight {}",first(t,&["id"]),first(t,&["complete_record_weight_for_association"]));
                for a in t["descriptive_associations"].as_array().into_iter().flatten(){
                    let _=writeln!(out,"- {}: descriptive weighted Pearson {}",first(a,&["variable_ids"]),first(a,&["descriptive_weighted_pearson"]));
                }
            }
            out.push_str("\nSupplied weighted finite record bounds only, not population yield or actual physical qualification. Full record evidence remains in the raw report.\n");
        }else if r.job==Job::FloatingObservedRouteOptions{
            metrics(out,v,&["baseline_route_id","cost_unit","comparable_cost_scope","lot_size","minimum_model_witness_fraction","maximum_unknown_fraction","maximum_started_unit_cost","pareto_route_ids","noneligible_route_ids"]);
            out.push_str("\n| Route | Source kind | Started-unit cost | Finite model existence | Unknown fraction | Eligible | Dominated by |\n|---|---|---|---|---|---|---|\n");
            for t in v["routes"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} |",first(t,&["route_id"]),first(t,&["source_kind"]),first(t,&["started_unit_cost"]),first(t,&["finite_existence_bounds"]),first(t,&["unknown_fraction"]),first(t,&["pareto_eligible"]),first(t,&["dominated_by_route_ids"]));
            }
            out.push_str("\nModeled finite-record tradeoffs, not manufacturing yield or physical quality cost. No automatic route recommendation.\n");
        }else if r.job==Job::FloatingDatumDiagnostics{
            let d=&v["datum_diagnostics"];
            metrics(out,d,&["recovered_model_witnesses","contradictory_classifications","requires_engineering_confirmation"]);
            out.push_str("\n| Frame | Priority | Case | Original | Released | Interpretation |\n|---|---|---|---|---|---|\n");
            for t in d["comparisons"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(t,&["frame_id"]),first(t,&["priority"]),first(t,&["case_id"]),first(t,&["original_status"]),first(t,&["released_status"]),first(t,&["interpretation"]));
            }
        }
        if q["profile_bounds"].as_array().is_some_and(|a|!a.is_empty()){
            out.push_str("\n| Profile | Original signed limits mm | Sufficient node limits mm | Interpolation remainder mm |\n|---|---|---|---|\n");
            for t in q["profile_bounds"].as_array().into_iter().flatten(){
                let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["id"]),first(t,&["original_limits_mm"]),first(t,&["sufficient_node_limits_mm"]),first(t,&["interpolation_remainder_mm"]));
            }
        }
        out.push_str("\nNumerical first-order witnesses only; no physical seated pose, yield or arbitrary whole-profile certification. Modeled profile sufficient limits rely on reviewed interpolation.\n");
    }else if r.job==Job::ParametricReviewPacket{
        metrics(out,v,&["model_id","training_data_id","total_ranked_rows","omitted_review_rows","excluded_not_functional","eligible_pairs_without_selected_review"]);
        out.push_str("\n| Occurrence pair | Eligible geometry / abstained / ranked | Selected geometry / abstained / ranked | Excluded nonfunctional |\n|---|---|---|---|\n");
        for p in v["occurrence_pair_coverage"].as_array().into_iter().flatten().take(256){
            let c=&p["counts"];
            let _=writeln!(out,"| {} | {} / {} / {} | {} / {} / {} | {} |",ids(&p["occurrence_pair"]),first(c,&["eligible_geometry_review"]),first(c,&["eligible_abstained_review"]),first(c,&["eligible_ranked_review"]),first(c,&["selected_geometry_review"]),first(c,&["selected_abstained_review"]),first(c,&["selected_ranked_review"]),first(c,&["excluded_not_functional"]));
        }
        out.push_str("\nUnselected or omitted pairs are not negative training labels.\n");
    }else if r.job==Job::ParametricReviewRound{
        metrics(out,v,&["model_id","training_data_id","reviewed_confirmations","reviewed_corrections","reviewed_abstention_resolutions","deferred"]);
        out.push_str("\n| Predicted role | Confirmed role | Geometry review required | Abstention reasons | Review status |\n|---|---|---|---|---|\n");
        for c in v["comparisons"].as_array().into_iter().flatten().take(256){
            let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(c,&["predicted_role"]),first(c,&["confirmed_role"]),first(c,&["geometry_review_required"]),ids(&c["abstention_reasons"]),first(c,&["status"]));
        }
        out.push_str("\nSelected reviewed records only, not model accuracy.\n");
    }else if r.job==Job::ParametricReview{
        render_review(out,v);
    }else if r.job==Job::ParametricAllocationAdvice{
        render_allocation_advice(out,v);
    }else if r.job==Job::ParametricWorkflow{
        render_workflow(out,v);
    }else if r.job==Job::ParametricJointPattern{
        metrics(out,v,&["combined_pass","combined_fail_or_estimate","combined_unknown","combined_observed_failure","combined_floating_estimate_only","finite_pass_fraction_bounds"]);
        out.push_str("\n| Pattern | Datum | Pass | Failure or estimate | Unknown |\n|---|---|---|---|---|\n");
        for t in v["groups"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["datum_system_id"]),first(t,&["observed_pass"]),first(t,&["observed_failure_or_estimate"]),first(t,&["unknown"]));
        }
        out.push_str("\nIndependent shared planar pattern poses, not a simultaneous fixture certification. Numerical floating failure estimates are not counted as confirmed failures in the conservative pass bounds.\n");
    }else if r.job==Job::ParametricGdtObservationIntake{
        metrics(out,v,&["reviewer","complete_records","incomplete_records","unrepresented_records","requires_engineering_confirmation"]);
        out.push_str("\n| Route | Case | Coverage status | Acquisition source |\n|---|---|---|---|\n");
        for c in v["coverage"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(c,&["route_id"]),first(c,&["case_id"]),first(c,&["status"]),first(c,&["acquisition_source"]));
        }
        out.push_str("\nObservation field coverage only; not a measured or computed qualification result.\n");
    }else if r.job==Job::ParametricGdtProcessPlan{
        metrics(out,v,&["planner","requires_external_observations","requires_engineering_confirmation"]);
        out.push_str("\n| Planned option | In-domain records | Outside domain | Recurring cost per started unit |\n|---|---|---|---|\n");
        for t in v["candidates"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["id"]),first(t,&["in_domain_records"]),first(t,&["unrepresented_records"]),first(t,&["recurring_cost_per_started_unit"]));
        }
        out.push_str("\nAcquisition plan only. Case offsets require external geometry observations; review fields intentionally blank.\n");
    }else if r.job==Job::ParametricGdtProcessOptions{
        metrics(out,v,&["baseline_route_id","preferred_route_id","nominal_dimensional_within_limits","cost_unit","requires_engineering_confirmation"]);
        out.push_str("\n| Route | Finite pass bounds | Unknown fraction | Records | Cost per started unit | Meets policy |\n|---|---|---|---|---|---|\n");
        for t in v["routes"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["pass_fraction_bounds"]),first(t,&["unknown_fraction"]),first(t,&["records"]),first(t,&["total_cost_per_started_unit"]),first(t,&["meets_finite_policy"]));
        }
        out.push_str("\nRoute-specific explicit records, not factory yield or causal improvement. Unrepresented records and numerical estimates remain uncertain.\n");
    }else if r.job==Job::ParametricGdtSpecOptions{
        metrics(out,v,&["lowest_change_qualified_id","requires_engineering_confirmation"]);
        out.push_str("\n| Option | Finite pass bounds | Unknown fraction | Weighted change | Policy |\n|---|---|---|---|---|\n");
        for t in std::iter::once(&v["baseline"]).chain(v["options"].as_array().into_iter().flatten()){
            let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["finite_pass_fraction_bounds"]),first(t,&["unknown_fraction"]),first(t,&["weighted_absolute_change"]),first(t,&["policy_status"]));
        }
        out.push_str("\nUnchanged observed cases only; preference weights are not manufacturing costs, no automatic release.\n");
    }else if r.job==Job::ParametricJointGdt{
        metrics(out,v,&["joint_pass","joint_fail","joint_unknown"]);
        out.push_str("\n| Check | Observed pass | Observed fail | Unknown | Maximum observed deviation mm |\n|---|---|---|---|---|\n");
        for t in v["targets"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["check_id"]),first(t,&["passed"]),first(t,&["failed"]),first(t,&["unknown"]),first(t,&["observed_max_deviation_mm"]));
        }
        out.push_str("\nExternal observations only; no whole-feature or standards certificate.\n");
    }else if r.job==Job::ParametricJointGdtPolicy{
        out.push_str("\n| Group | Common datum | Pass | Fail | Unknown | Finite pass bounds | Policy |\n|---|---|---|---|---|---|---|\n");
        for t in v["groups"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} |",first(t,&["id"]),first(t,&["common_datum_system_id"]),first(t,&["passed"]),first(t,&["failed"]),first(t,&["unknown"]),first(t,&["finite_pass_fraction_bounds"]),first(t,&["policy_status"]));
        }
        out.push_str("\nFinite case counts are not yield estimates. Full material and co-failure evidence is in the pinned JSON report.\n");
    }else if r.job==Job::ParametricReplay{
        render_replay(out,v);
    }else if r.job==Job::ParametricScenarioEdit{
        render_revision(out,v);
    }else if r.job==Job::ParametricExtremes{
        metrics(out,v,&["resolved_probes","unknown_probes","observed_joint_violations","termination","global_bounds_certified"]);
        out.push_str("\n| Target | Limits mm | Observed minimum mm | Observed maximum mm | Observed margin mm |\n|---|---|---|---|---|\n");
        for t in v["targets"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["measurement_id"]),first(t,&["limits_mm"]),
                first(&t["observed_min"],&["value_mm"]),first(&t["observed_max"],&["value_mm"]),first(t,&["observed_signed_margin_mm"]));
        }
        out.push_str("\nObserved extrema are not certified outer bounds.\n");
    }else if r.job==Job::ParametricTradeoffs{
        metrics(out,v,&["cost_unit","evaluated_candidates","exhaustive_finite_catalog","baseline_index"]);
        out.push_str("\n| Policy | Lowest-cost qualified option | Highest-pass qualified option | Cost change |\n|---|---|---|---|\n");
        for t in v["selections"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["policy_id"]),first(t,&["lowest_cost_alternative_index"]),
                first(t,&["highest_joint_pass_alternative_index"]),first(t,&["minimum_cost_delta_from_baseline"]));
        }
        out.push_str("\nSelections refer only to evaluated candidates; no automatic engineering release.\n");
    }else if r.job==Job::ParametricProcessUncertainty{
        metrics(out,v,&["total_records","joint_pass_fraction_envelope","joint_lowest_model_id","maximum_observed_unknown_fraction","all_models_meet_sample_policy"]);
        out.push_str("\n| Target | Pass-bound envelope | Lowest model | All scenarios meet target policy |\n|---|---|---|---|\n");
        for t in v["targets"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} |",first(t,&["measurement_id"]),first(t,&["envelope_pass_fraction_bounds"]),
                first(t,&["lowest_lower_bound_model_id"]),first(t,&["all_models_meet_target_policy"]));
        }
        out.push_str("\nSeparate process scenarios, not a pooled production-yield probability.\n");
    }else if r.job==Job::ParametricPoseDiagnostic{
        metrics(out,v,&["nominal_locally_satisfied","nominal_max_residual_mm","reliable_equality_rank","reliable_equality_and_active_inequality_rank","equality_rows_complete","active_rows_complete"]);
        out.push_str("\nLocal chart rank, not a removable-contact or physical DOF certificate.\n");
    }else if r.job==Job::ParametricJointSensitivity{
        metrics(out,v,&["complete_stable_matrix","local_scaled_matrix_rank"]);
        out.push_str("\n| Target | Nominal mm | Limits mm | Complete stable projection | Local projected interval mm |\n|---|---|---|---|---|\n");
        for t in v["targets"].as_array().into_iter().flatten(){
            let _=writeln!(out,"| {} | {} | {} | {} | {} |",first(t,&["measurement_id"]),first(t,&["nominal_mm"]),first(t,&["limits_mm"]),first(t,&["complete_stable_linearization"]),first(t,&["local_linearized_range_mm"]));
        }
        out.push_str("\nLocal projection is not a nonlinear tolerance bound.\n");
    }else if r.job==Job::ParametricAllocationReview{
        metrics(out,v,&["reviewer","status","requires_new_process_evidence","requires_reanalysis_before_engineering_release","cad_or_pmi_modified"]);
        for g in v["gates"].as_array().into_iter().flatten(){
            let _=writeln!(out,"- {}: {} (observed {}, required {})",first(g,&["name"]),first(g,&["satisfied"]),first(g,&["observed"]),first(g,&["required"]));
        }
        out.push_str("\nNo changed domain inherits the prior sample-policy result.\n");
    }else if r.job==Job::ParametricChainGraph{
        metrics(out,v,&["total_contact_cycle_rank","unbound_reviewed_face_count"]);
        out.push_str("\n### Reviewed contact loops\n");
        for l in v["loops"].as_array().into_iter().flatten(){
            let _=writeln!(out,"- Closing contact: {} · component {}",first(l,&["closing_contact_id"]),first(l,&["component"]));
            for e in l["oriented_steps"].as_array().into_iter().flatten(){
                let _=writeln!(out,"  - {} to {} · {}",first(e,&["from_occurrence"]),first(e,&["to_occurrence"]),first(e,&["contact_id"]));
            }
        }
        out.push_str("\nStructural connectivity only; numerical coupling requires a solve.\n");
    }else if r.job==Job::ParametricAllocationCompare{
        metrics(out,v,&["comparison_id","reviewer","evidence","cost_unit","before_cost_per_unit","after_cost_per_unit","cost_change_per_unit","before_meets_sample_policy","after_meets_sample_policy"]);
        metrics(out,&v["joint"],&["before_pass_fraction_bounds","after_pass_fraction_bounds","paired_pass_fraction_change_bounds","both_known","observed_recoveries","observed_regressions"]);
        out.push_str("\n| Target | Before pass bounds | After pass bounds | Paired change bounds | Mean margin change mm | Both resolved |\n|---|---|---|---|---|---|\n");
        for t in v["targets"].as_array().into_iter().flatten(){
            let p=&t["pass"];
            let _=writeln!(out,"| {} | {} | {} | {} | {} | {} |",first(t,&["measurement_id"]),
                first(p,&["before_pass_fraction_bounds"]),first(p,&["after_pass_fraction_bounds"]),first(p,&["paired_pass_fraction_change_bounds"]),
                first(t,&["observed_mean_signed_margin_change_mm"]),first(t,&["jointly_resolved_records"]));
        }
        out.push_str("\nPaired record bounds are not production yield confidence intervals or drawing tolerance approval.\n");
    }else{target_table(out,v);}
    if let Some(i)=v.get("recommended_index").and_then(Value::as_u64).and_then(|x|usize::try_from(x).ok()){
        if let Some(option)=v.get("alternatives").or_else(||v.get("evaluations")).and_then(Value::as_array).and_then(|a|a.get(i)){
            out.push_str("\n### Recommended sample-policy option\n");
            metrics(out,option,&["total_cost_per_unit","joint_pass_fraction_bounds","unknown_fraction","meets_sample_policy"]);
            target_table(out,option);
        }
    }
    if r.job==Job::ParametricRouteAllocation{
        if let Some(rec)=v.get("recommended").filter(|q|!q.is_null()){
            let _=writeln!(out,"\nRecommended route: {} · option {}",first(rec,&["route_id"]),first(rec,&["alternative_index"]));
        }
    }
    if r.job==Job::ParametricReview{
        out.push_str("\nReview handoff contains scenario inputs; it is not a solver result.\n");
    }
    out.push_str("\nInput provenance:\n");
    for s in &r.inputs{let _=writeln!(out,"- {} · {} bytes · `{}`",cell(&s.path.display().to_string()),s.bytes,s.sha256);}
    let _=writeln!(out,"- CLI executable: {} · `{}`",cell(&r.executable.path.display().to_string()),r.executable.sha256);
    Ok(())
}
fn render_cases(out:&mut String,summary:&crate::casebook::Summary){
    use crate::casebook::ResultState;
    out.push_str("\n## Independent reviewed target cases\n\n");
    let _=writeln!(out,"Current: {} · No result: {} · Unavailable: {}  ",summary.current_count,summary.no_result_count,summary.unavailable_count);
    let _=writeln!(out,"Individual checks within / outside limits: {} / {}\n",summary.individual_within_limits,summary.individual_outside_limits);
    let _=writeln!(out,"{}\n",cell(summary.limitations));
    out.push_str("| Target | Revision | Evidence state | Nominal mm | Worst interval mm | Acceptance limits mm | Lower / upper margin mm | Individual decision |\n|---|---|---|---:|---|---|---|---|\n");
    for c in &summary.cases{
        let state=match c.state{ResultState::Current=>"source stamps matched",ResultState::NoResult=>"no result",ResultState::Unavailable=>"unavailable"};
        let (nominal,worst,limits,margin,decision)=match &c.limits{
            Some(m)=>(format!("{:+.6}",m.nominal_mm),
                format!("[{:+.6}, {:+.6}]",m.worst_interval_mm[0],m.worst_interval_mm[1]),
                format!("[{:+.6}, {:+.6}]",m.acceptance_limits_mm[0],m.acceptance_limits_mm[1]),
                format!("{:+.6} / {:+.6}",m.lower_margin_mm,m.upper_margin_mm),
                if m.worst_case_pass{"within individual limits"}else{"outside individual limits"}),
            None=>("—".into(),"—".into(),"—".into(),"—".into(),"not established"),
        };
        let _=writeln!(out,"| {} | {} | {} | {} | {} | {} | {} | {} |",cell(&c.label),cell(&c.document_key),state,nominal,worst,limits,margin,decision);
    }
    out.push_str("\n### Case provenance\n\n");
    for c in &summary.cases{
        let _=writeln!(out,"- {} · {}",cell(&c.label),cell(c.job.label()));
        if let Some(s)=&c.stored_report{let _=writeln!(out,"  - Stored result reference (not a freshness claim): {} · SHA-256 `{}`",cell(&s.path.display().to_string()),cell(&s.sha256));}
        if let Some(e)=&c.reason{let _=writeln!(out,"  - Unavailable reason: {}",cell(e));}
        if let Some(m)=&c.limits{let _=writeln!(out,"  - Scope: {}",cell(m.interpretation));}
    }
}
pub fn markdown(project:&Project)->Result<String,String>{
    let key=project.document_key.as_deref().ok_or("project has no bound geometry revision")?;
    let mut reports=Vec::new();let mut omitted=0usize;
    for r in project.report_history.iter().chain(project.report.iter()){
        if project.report_is_current(r).unwrap_or(false){reports.push(r)}else{omitted+=1}
    }
    let native=if project.native_check_current().unwrap_or(false){project.native_check.as_ref()}else{None};
    let cases=if project.casebook.cases.is_empty(){None}else{Some(crate::casebook::summarize(project))};
    if reports.is_empty()&&native.is_none()&&cases.is_none(){return Err("no current reports or reviewed cases to summarize".into())}
    let mut out=String::from("# Tolerance engineering analysis\n\n");
    let _=writeln!(out,"**Project:** {}  \n**Geometry revision:** {}  \n**Current analysis stages:** {}  \n**Stale stages omitted:** {}",
        cell(&project.title),cell(key),reports.len(),omitted);
    out.push_str("\nThis summary is not an engineering approval. Results from different reviewed input scenarios are listed independently; no cross-stage compatibility is inferred from sharing a revision. Unknown local solver records are not production defects. See the complete JSON evidence for limitations and details.\n");
    if reports.iter().any(|r|r.job==Job::ParametricScenarioEdit){out.push_str("\nA scenario revision is included. Original source-stamp freshness is not compatibility with the revised numerical scenario. Reanalysis is necessary before reusing numerical conclusions for revised inputs.\n");}
    for r in reports{render(&mut out,r)?;}
    if let Some(summary)=cases{render_cases(&mut out,&summary);}
    if let Some(c)=native{
        out.push_str("\n## Native interference evidence\n");
        let _=writeln!(out,"- Scope: {}\n- Status: {}\n- Above-threshold pairs: {}\n- Eligible pair coverage complete: {}",
            cell(c.scope.label()),cell(&c.summary.status),c.summary.above_threshold_pairs,c.summary.complete_eligible_pair_coverage);
        out.push_str("\nNative solid-common-volume result is specific to the chosen rigid snapshot, not perturbed manufactured surfaces.\n");
    }
    Ok(out)
}
pub fn write_markdown(path:&Path,project:&Project)->Result<(),String>{
    let text=markdown(project)?;
    let parent=path.parent().filter(|p|!p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let tmp=parent.join(format!(".tolerance-report-{}.tmp",nonce()));
    let result=(||{
        let mut f=fs::OpenOptions::new().create_new(true).write(true).open(&tmp).map_err(|e|e.to_string())?;
        f.write_all(text.as_bytes()).map_err(|e|e.to_string())?;
        f.flush().map_err(|e|e.to_string())?;f.sync_all().map_err(|e|e.to_string())?;drop(f);
        fs::rename(&tmp,path).map_err(|e|e.to_string())
    })();
    if result.is_err(){let _=fs::remove_file(&tmp);}result
}
