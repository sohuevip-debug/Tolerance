//! Read only the revision-pinned bounded model report. A linear witness is
//! not a rigid displacement preview or a native solid interference result.
use eframe::egui::{self,Color32};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::FaceKey;
use tolerance_workbench::Job;
fn text(v:&Value)->String{v.as_str().map(str::to_owned).unwrap_or_else(||if v.is_null(){"—".into()}else{v.to_string()})}
fn search(ui:&mut egui::Ui,v:&Value){
    if v.is_null(){ui.small("Not evaluated.");return}
    ui.label(format!("{} · nodes {} · retained {} · discarded {}",text(&v["status"]),text(&v["visited_nodes"]),text(&v["retained_boxes"]),text(&v["discarded_infeasible_boxes"])));
    ui.label(format!("Boundary excluded {} · acceptance excluded {} · acceptance unresolved {} · budget exhausted {}",text(&v["boundary_excluded_boxes"]),text(&v["acceptance_excluded_boxes"]),text(&v["acceptance_unresolved_retained_boxes"]),text(&v["budget_exhausted"])));
}
fn case(ui:&mut egui::Ui,t:&Value){
    ui.label(format!("{} · {}",text(&t["id"]),text(&t["status"])));
    if t["manufacturing_box"].as_array().is_some_and(|a|!a.is_empty()){
        ui.label(format!("Fixed anchor offsets: {} · free manufacturing box {}",text(&t["values"]),text(&t["manufacturing_box"])));
    }else if t["manufacturing_slice"].is_null(){
        ui.label(format!("Signed manufacturing offsets: {}",text(&t["values"])));
    }else{
        ui.label(format!("Fixed anchor offsets: {} · free {} in {}",text(&t["values"]),text(&t["manufacturing_slice"]["variable_id"]),text(&t["manufacturing_slice"]["interval"])));
    }
    if t["status"].as_str()==Some("outside_reviewed_model_domain"){ui.label(format!("Outside variables: {}",text(&t["outside_variable_ids"]))) ;return}
    ui.collapsing(format!("Selected search · {}",text(&t["selected_search_scope"])),|ui|search(ui,&t["selected_search"]));
    if !t["necessary_profile_search"].is_null(){
        ui.collapsing("Necessary profile node search (not a whole-field witness)",|ui|search(ui,&t["necessary_profile_search"]));
    }
    ui.collapsing("Base assembly / datum feasibility diagnosis",|ui|search(ui,&t["base_search"]));
    let cert=&t["fixed_adjustable_box_certificate"];
    if !cert.is_null(){
        ui.label(format!("Fixed-adjustable sufficient full-box enclosure: {}",text(&cert["fully_enclosed"])));
        ui.label(format!("Rows not enclosed {} · required boundaries {} · selected acceptance {}",text(&cert["noncontained_row_indices"]),text(&cert["required_boundaries_enclosed"]),text(&cert["selected_acceptance_enclosed"])));
        ui.small("False means insufficient enclosure proof, not infeasible or physically unseated.");
    }
    let w=&t["witness"];
    if !w.is_null(){
        ui.colored_label(Color32::YELLOW,"Numerical first-order witness only — not a finite pose or physical fixture.");
        for (name,label) in [("bodies","Body columns"),("datum_frames","Datum frame columns")]{
            ui.collapsing(label,|ui|{for v in w[name].as_array().into_iter().flatten(){
                ui.label(format!("{} · reference translation {} mm · rotation {} rad",text(&v["id"]),text(&v["translation_at_reference_mm"]),text(&v["rotation_rad"])));
            }});
        }
        for (name,label) in [("composite_patterns","Shared pattern pose"),("multi_pin_gauges","Shared ideal gauge pose")]{
            ui.collapsing(label,|ui|{for v in w[name].as_array().into_iter().flatten(){
                ui.label(format!("{} · common shift {} mm · rotation {} rad",text(&v["id"]),text(&v["translation_uv_mm"]),text(&v["rotation_rad"])));
            }});
        }
        ui.collapsing("Normalized common vector",|ui|{ui.label(text(&w["normalized_vector"]));});
    }
}
pub fn show(ui:&mut egui::Ui,job:Job,report:&Value,item:&Value,selected:&mut Option<FaceKey>)->bool{
    let mut highlight=false;
    let q=if job==Job::FloatingObservedRouteOptions{&report["assessment"]["analysis"]["case_qualification"]}else if job==Job::FloatingJointAllocationRebuild{
        if report["reanalysis"].is_null(){&report["original_review"]["analysis"]["case_qualification"]}else{&report["reanalysis"]["case_qualification"]}
    }else if matches!(job,Job::FloatingCaseProcessOptions|Job::FloatingCaseSensitivity|Job::FloatingCaseInteractions|Job::FloatingCaseCoalitions|Job::FloatingJointAllocationReview|Job::FloatingObservedCover){&report["analysis"]["case_qualification"]}else{&report["case_qualification"]};
    ui.heading("Selected common-configuration qualification");
    ui.small("Fixed manufacturing offsets and shared adjustable columns in a reviewed first-order numerical model; no physical seating or manufacturing-yield certificate.");
    ui.label(format!("Witnessed {} · infeasible in model {} · unresolved {} · outside domain {}",text(&q["witnessed"]),text(&q["infeasible_in_model"]),text(&q["unresolved"]),text(&q["outside_domain"])));
    ui.label(format!("Explicit case existence bounds: {}",text(&q["finite_existence_bounds"])));
    ui.label(format!("Reference origin {} mm · reference length {} mm",text(&q["reference_origin_mm"]),text(&q["reference_length_mm"])));
    ui.label(format!("Manufacturing variable order: {}",text(&q["variable_order"])));
    ui.collapsing("Selected target scope",|ui|{
        for t in q["selected_targets"].as_array().into_iter().flatten(){
            ui.label(format!("{} · {} · evidence: {}",text(&t["kind"]),text(&t["id"]),text(&t["evidence"])));
            if !t["influence_factor_indices"].is_null(){ui.label(format!("Compiled influence factors {}",text(&t["influence_factor_indices"]))); }
            ui.horizontal_wrapped(|ui|{
                for f in t["faces"].as_array().into_iter().flatten(){
                    if let Ok(k)=serde_json::from_value::<FaceKey>(f.clone()){
                        if ui.small_button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);highlight=true;}
                    }
                }
            });
        }
        ui.small("Profile node selections are node checks. Whole-field selections require explicit interpolation evidence; contracted node limits are sufficient, original node limits necessary.");
        for t in q["profile_bounds"].as_array().into_iter().flatten(){
            ui.label(format!("Profile {} · original limits {} mm · sufficient node limits {} mm",text(&t["id"]),text(&t["original_limits_mm"]),text(&t["sufficient_node_limits_mm"])));
            ui.label(format!("Interpolation remainder {} mm · nominal geometry error (reported separately) {} mm",text(&t["interpolation_remainder_mm"]),text(&t["geometry_error_mm"])));
        }
    });
    if !q["influence"].is_null(){
        let g=&q["influence"];
        ui.collapsing("Structural manufacturing influence (not sensitivity)",|ui|{
            ui.small(text(&g["basis"]));
            ui.label(format!("Shared-support pair candidates: {} (up to 64 shown)",text(&g["total_pair_candidates"])));
            for v in g["variables"].as_array().into_iter().flatten(){
                ui.collapsing(format!("{} ({})",text(&v["variable_id"]),text(&v["unit"])),|ui|{
                    ui.label(format!("Reviewed domain {} to {} {} · fixed {}",text(&v["lower"]),text(&v["upper"]),text(&v["unit"]),text(&v["fixed_in_reviewed_domain"])));
                    ui.label(format!("Direct selected {} · potential indirect {} · adjustable columns {}",text(&v["direct_selected_factors"]),text(&v["potential_indirect_selected_factors"]),text(&v["reachable_adjustable_columns"])));
                    for l in v["direct_links"].as_array().into_iter().flatten(){
                        if let Some(f)=l["factor_index"].as_u64().and_then(|i|g["factors"].as_array().and_then(|a|a.get(i as usize))){
                            ui.label(format!("#{} {} · {} nonzero rows · coefficient range {} {} per {}",text(&l["factor_index"]),text(&f["id"]),text(&l["nonzero_rows"]),text(&l["coefficient_range"]),text(&f["unit"]),text(&v["unit"])));
                        }
                    }
                });
            }
            ui.collapsing("Compiled factor index",|ui|{
                for (i,f) in g["factors"].as_array().into_iter().flatten().enumerate(){
                    ui.label(format!("#{} {} · {} · selected {} · required {} · adjustable {}",i,text(&f["id"]),text(&f["kind"]),text(&f["selected"]),text(&f["required"]),text(&f["adjustable_columns"])));
                }
            });
            for p in g["pair_candidates"].as_array().into_iter().flatten(){
                ui.label(format!("{} · directly shared {} · possibly shared {}",text(&p["variable_ids"]),text(&p["shared_direct_selected_count"]),text(&p["shared_possible_selected_count"])));
            }
            ui.small("Candidate ranking does not supply a step magnitude or approve engineering semantics.");
        });
    }
    if job==Job::FloatingCaseProcessOptions{
        ui.heading(format!("Route {}",text(&item["id"])));
        ui.label(format!("Baseline {} · preferred {} · Pareto {}",text(&report["baseline_route_id"]),text(&report["preferred_route_id"]),text(&report["pareto_route_ids"])));
        ui.label(format!("Existence bounds {} · uncertain {} · finite policy {}",text(&item["finite_existence_bounds"]),text(&item["unknown_fraction"]),text(&item["meets_finite_policy"])));
        ui.label(format!("Records {} · witness {} · model infeasible {} · unresolved {} · outside {} · unrepresented {}",text(&item["records"]),text(&item["witnessed"]),text(&item["infeasible_in_model"]),text(&item["unresolved"]),text(&item["outside_domain"]),text(&item["unrepresented_records"])));
        ui.label(format!("Started-unit cost {} {} · modeled cost per witnessed record {} – {}",text(&item["total_cost_per_started_unit"]),text(&report["cost_unit"]),text(&item["modeled_cost_per_witnessed_record_lower"]),text(&item["modeled_cost_per_witnessed_record_upper"])));
        for id in item["case_ids"].as_array().into_iter().flatten(){
            if let Some(t)=q["cases"].as_array().and_then(|a|a.iter().find(|t|t["id"]==*id)){
                ui.collapsing(format!("{} · {}",text(id),text(&t["status"])),|ui|case(ui,t));
            }
        }
    }else if job==Job::FloatingCaseSensitivity{
        ui.heading(format!("Variable challenge · {} ({})",text(&item["variable_id"]),text(&item["unit"])));
        ui.label(format!("Anchor {} · {} · offsets {}",text(&report["anchor_case_id"]),text(&report["anchor_status"]),text(&report["anchor_values"])));
        ui.label(format!("Witness losses {} · recoveries {} · unresolved {} · outside {}",text(&item["observed_loss_count"]),text(&item["observed_recovery_count"]),text(&item["unresolved_count"]),text(&item["outside_domain_count"])));
        ui.small("One-variable challenges compare model existence, not a derivative or sensitivity of unique assembly pose.");
        for ch in item["challenges"].as_array().into_iter().flatten(){
            ui.collapsing(format!("{} · actual delta {} · {}",text(&ch["direction"]),text(&ch["actual_delta"]),text(&ch["transition"])),|ui|{
                ui.label(format!("Requested delta {} · actual delta {} {} · change bounds {}",text(&ch["requested_delta"]),text(&ch["actual_delta"]),text(&ch["unit"]),text(&ch["existence_change_bounds"])));
                ui.label(format!("Step evidence: {}",text(&ch["evidence"])));
                if let Some(t)=q["cases"].as_array().and_then(|a|a.iter().find(|t|t["id"]==ch["case_id"])){case(ui,t);}
            });
        }
    }else if job==Job::FloatingCaseInteractions{
        ui.heading(format!("Coupled challenge · {}",text(&item["id"])));
        ui.label(format!("Anchor {} · {} · offsets {}",text(&report["anchor_case_id"]),text(&report["anchor_status"]),text(&report["anchor_values"])));
        for (key,label) in [("a","A"),("b","B")]{
            let x=&item[key];
            ui.label(format!("{}: {} · requested {} · realized {} {} · evidence {}",label,text(&x["variable_id"]),text(&x["requested_delta"]),text(&x["actual_delta"]),text(&x["unit"]),text(&x["evidence"])));
        }
        ui.label(format!("{} · existence contrast {}",text(&item["interpretation"]),text(&item["interaction_bounds"])));
        ui.label(format!("Shared direct factors {} · possible factors {}",text(&item["shared_direct_selected_factors"]),text(&item["shared_possible_selected_factors"])));
        ui.small("Contrast of four model-existence indicators only. No mixed derivative, covariance or yield.");
        for (i,id) in item["case_ids"].as_array().into_iter().flatten().enumerate(){
            if let Some(t)=q["cases"].as_array().and_then(|a|a.iter().find(|t|t["id"]==*id)){
                let label=["A only","B only","A+B"].get(i).copied().unwrap_or("Case");
                ui.collapsing(format!("{} · {}",label,text(&t["status"])),|ui|case(ui,t));
            }
        }
    }else if job==Job::FloatingCaseCoalitions{
        ui.heading("Reviewed manufacturing coalition");
        ui.label(format!("Anchor {} · {} · all-active {}",text(&report["anchor_case_id"]),text(&report["anchor_status"]),text(&report["full_status"])));
        ui.label(format!("Minimal loss masks {} · recovery masks {}",text(&report["minimal_infeasible_masks"]),text(&report["minimal_recovery_masks"])));
        ui.label(format!("Full alternating existence contrast {}",text(&report["full_mixed_existence_contrast_bounds"])));
        ui.small("Only the enumerated signed subset lattice. All proper subsets must establish opposite status; no continuous derivative or monotonicity claim.");
        for (i,s) in report["steps"].as_array().into_iter().flatten().enumerate(){
            ui.label(format!("Bit {}: {} · actual delta {} {} · {}",i,text(&s["variable_id"]),text(&s["actual_delta"]),text(&s["unit"]),text(&s["evidence"])));
        }
        ui.label(format!("Mask {} · active {} · {}",text(&item["mask"]),text(&item["active_variable_ids"]),text(&item["status"])));
        ui.label(format!("Minimal loss {} · minimal recovery {} · unknown proper subsets {} · outside proper subsets {}",
            text(&item["minimal_infeasible_on_reviewed_subset_lattice"]),text(&item["minimal_recovery_on_reviewed_subset_lattice"]),text(&item["unresolved_proper_subsets"]),text(&item["outside_proper_subsets"])));
        if let Some(t)=q["cases"].as_array().and_then(|a|a.iter().find(|t|t["id"]==item["case_id"])){case(ui,t);}
    }else if job==Job::FloatingTargetConflicts{
        let d=&report["target_conflicts"];
        ui.heading("Counterfactual target conflict");
        ui.label(format!("Baseline {} · {}",text(&d["baseline_status"]),text(&d["status"])));
        ui.label(format!("Retained {} · essential {} · not proven essential {} · removed {} · budget exhausted {}",
            text(&d["retained_infeasible_target_indices"]),text(&d["witnessed_essential_target_indices"]),text(&d["not_proven_essential_target_indices"]),text(&d["removed_target_indices"]),text(&d["query_budget_exhausted"])));
        for (i,t) in q["selected_targets"].as_array().into_iter().flatten().enumerate(){
            ui.label(format!("Target #{} · {} · {}",i,text(&t["kind"]),text(&t["id"])));
        }
        ui.small("Order-dependent counterfactual conflict; not minimum cardinality, actual datum release or permission to remove tolerances.");
        if !item["result"].is_null(){
            ui.label(format!("Omit target #{} · candidate scope {} · {} · removal accepted {}",text(&item["removed_target_index"]),text(&item["retained_candidate_indices"]),text(&item["status"]),text(&item["accepted_removal"])));
            case(ui,&item["result"]);
        }
    }else if job==Job::FloatingManufacturingProjection{
        let d=&report["manufacturing_projection"];
        ui.heading(format!("Conditional projection · {} ({})",text(&d["variable_id"]),text(&d["unit"])));
        ui.label(format!("Anchor {} · {} · {}",text(&d["anchor_case_id"]),text(&d["anchor_status"]),text(&d["status"])));
        ui.label(format!("Reviewed domain {} · possible outer intervals {}",text(&d["original_domain"]),text(&d["possible_outer_intervals"])));
        ui.label(format!("Proven-empty intervals {} · witnessed points {}",text(&d["proven_empty_intervals"]),text(&d["witnessed_values"])));
        ui.small("All other manufacturing offsets fixed. Non-excluded intervals are necessary outer bounds, never guaranteed allowable ranges.");
        for o in d["options"].as_array().into_iter().flatten(){
            ui.collapsing(format!("Reviewed candidate {} · {}",text(&o["id"]),text(&o["status"])),|ui|{
                ui.label(format!("Interval {} · witness {} · known empty intersections {}",text(&o["interval"]),text(&o["witnessed_variable_value"]),text(&o["known_empty_intersections"])));
                ui.label(format!("Evidence: {}",text(&o["evidence"])));
                ui.small("Candidate existence only; not allocation approval or all-values qualification.");
                case(ui,&o["result"]);
            });
        }
        if !item["result"].is_null(){
            ui.label(format!("Slice {} · {} · witnessed point {}",text(&item["interval"]),text(&item["status"]),text(&item["witnessed_variable_value"])));
            case(ui,&item["result"]);
        }
    }else if job==Job::FloatingJointProjection{
        let d=&report["joint_projection"];
        ui.heading("Joint manufacturing-domain projection");
        ui.label(format!("Anchor {} · {} · {}",text(&d["anchor_case_id"]),text(&d["anchor_status"]),text(&d["status"])));
        for a in d["axes"].as_array().into_iter().flatten(){
            ui.label(format!("{} ({}) · edges {} · {}",text(&a["variable_id"]),text(&a["unit"]),text(&a["partition_edges"]),text(&a["evidence"])));
        }
        ui.label(format!("Possible outer cells {} · proven empty {} · sufficient fixed-adjustable cells {}",text(&d["possible_outer_cell_ids"]),text(&d["proven_empty_cell_ids"]),text(&d["fixed_adjustable_sufficient_cell_ids"])));
        ui.small("Cells preserve joint coordinate order. Non-excluded cells are necessary outer bounds; fully enclosed fixed-adjustable cells provide a sufficient numerical model proof only.");
        if !item["result"].is_null(){
            ui.label(format!("Cell {} · bounds {} · {} · joint witness {}",text(&item["id"]),text(&item["intervals"]),text(&item["status"]),text(&item["joint_witness"])));
            case(ui,&item["result"]);
        }
    }else if job==Job::FloatingJointAllocation{
        let d=&report["joint_allocation"];
        ui.heading("Conditional joint tolerance allocation");
        ui.label(format!("Baseline {} · {} · Pareto {} · unresolved {}",text(&d["baseline_option_id"]),text(&d["status"]),text(&d["pareto_option_ids"]),text(&d["unresolved_option_ids"])));
        ui.label(format!("Comparable cost scope {} · ceiling {} {}",text(&d["comparable_cost_scope"]),text(&d["maximum_recurring_cost_per_started_unit"]),text(&d["cost_unit"])));
        ui.label(format!("Manufacturing axis order {}",text(&d["axes"])));
        ui.small("Pareto compares only proven-eligible reviewed options by cost and interval containment. No automatic tolerance release or global optimality.");
        if !item["result"].is_null(){
            ui.label(format!("Option {} · route {} · {}",text(&item["id"]),text(&item["process_route_id"]),text(&item["screening_status"])));
            ui.label(format!("Proposed box {} · reviewed process envelope {} · missing containment axes {}",text(&item["proposed_intervals"]),text(&item["reviewed_process_envelope"]),text(&item["capability_not_contained_axis_indices"])));
            ui.label(format!("Cost {} {} · ceiling met {} · proof {} · dominated by {}",text(&item["recurring_cost_per_started_unit"]),text(&d["cost_unit"]),text(&item["within_cost_ceiling"]),text(&item["proof_kind"]),text(&item["dominated_by_option_ids"])));
            if !item["piecewise_projection"].is_null(){let p=&item["piecewise_projection"];ui.label(format!("Piecewise cover {} · excluded leaves {} · unresolved leaves {}",text(&p["cover_status"]),text(&p["proven_empty_leaf_ids"]),text(&p["unresolved_leaf_ids"])));ui.small("Different numerical adjustment states may be required across manufacturing cells.");}
            ui.label(format!("Envelope evidence {} · cost evidence {}",text(&item["process_envelope_source"]),text(&item["cost_source"])));
            case(ui,&item["result"]);
        }
    }else if job==Job::FloatingJointAllocationReview{
        ui.heading("Versioned allocation engineering review");
        ui.label(format!("Option {} · {} · reviewer {}",text(&report["selected_option_id"]),text(&report["status"]),text(&report["reviewer"])));
        for g in report["gates"].as_array().into_iter().flatten(){
            ui.label(format!("{} · satisfied {}",text(&g["name"]),text(&g["satisfied"])));
        }
        let p=&report["proposal"];
        if !p.is_null(){
            ui.label(format!("Proposed revision {} → {}",text(&p["revision"]["parent_revision_id"]),text(&p["revision"]["proposed_revision_id"])));
            for c in p["revision"]["changes"].as_array().into_iter().flatten(){
                ui.label(format!("{} ({}) · {} → {} · {}",text(&c["variable_id"]),text(&c["unit"]),text(&c["expected_original"]),text(&c["proposed"]),text(&c["independent_engineering_evidence"])));
            }
        }
        ui.colored_label(Color32::YELLOW,"Proposal only. Reanalysis mandatory; no CAD or PMI modification or engineering release.");
    }else if job==Job::FloatingAdaptiveProjection{
        let d=&report["adaptive_projection"];
        ui.heading("Adaptive joint manufacturing projection");
        ui.label(format!("Axis order {} · queries {} · exhausted {}",text(&d["axes"]),text(&d["queries_used"]),text(&d["query_budget_exhausted"])));
        ui.label(format!("Reviewed root {} · piecewise cover {} · {}",text(&d["root_intervals"]),text(&d["piecewise_sufficient_cover"]),text(&d["cover_status"])));
        ui.label(format!("Leaves {} · sufficient {} · empty {} · unresolved {}",text(&d["leaf_ids"]),text(&d["sufficient_leaf_ids"]),text(&d["proven_empty_leaf_ids"]),text(&d["unresolved_leaf_ids"])));
        if !item["result"].is_null(){
            ui.label(format!("Node {} · parent {} · depth {} · children {} · {}",text(&item["id"]),text(&item["parent_id"]),text(&item["depth"]),text(&item["child_ids"]),text(&item["leaf_reason"])));
            ui.label(format!("Intervals {} · split axis {} at {} · {}",text(&item["intervals"]),text(&item["split_axis"]),text(&item["split_value"]),text(&item["status"])));
            case(ui,&item["result"]);
        }
        ui.small("All sufficient leaves prove a numerical configuration for every root point, not one fixed pose or continuous adjustment across leaves. Unresolved leaves remain outer possibilities.");
    }else if job==Job::FloatingBoxExpansion{
        let d=&report["box_expansion"];
        ui.heading("Reviewed tolerance-box expansion");
        ui.label(format!("Seed {} · axes {} · {} · exhausted {}",text(&d["seed_id"]),text(&d["axes"]),text(&d["status"]),text(&d["query_budget_exhausted"])));
        for f in d["faces"].as_array().into_iter().flatten(){
            ui.label(format!("{} · attempts {} · accepted {} · {}",text(&f["face"]),text(&f["attempts"]),text(&f["accepted_attempts"]),text(&f["status"])));
        }
        let p=&d["candidate_draft"];
        if !p.is_null(){ui.label(format!("Draft box {} · supporting query {} · new cost review required {}",text(&p["proposed_intervals"]),text(&p["supporting_query_index"]),text(&p["requires_new_cost_review"])));}
        if !item["result"].is_null(){
            ui.label(format!("Query {} · face {} · box {} · accepted {}",text(&item["query_index"]),text(&item["face"]),text(&item["intervals"]),text(&item["accepted"])));
            case(ui,&item["result"]);
        }
        ui.small("Greedy, order-dependent candidate only. Failed enclosure is inconclusive; no maximality claim.");
    }else if job==Job::FloatingJointAllocationRebuild{
        ui.heading("Independent allocation-model reconstruction");
        ui.label(format!("{} · reviewer {}",text(&report["status"]),text(&report["reviewer"])));
        ui.label(format!("Original review: {}",text(&report["original_review"]["status"])));
        let d=&report["reanalysis"]["joint_allocation"];
        if !d.is_null(){
            ui.label(format!("Fresh selected-option result {} · cost scope {}",text(&d["status"]),text(&d["comparable_cost_scope"])));
            for o in d["options"].as_array().into_iter().flatten(){
                ui.label(format!("{} · {} · proof {}",text(&o["id"]),text(&o["screening_status"]),text(&o["proof_kind"])));
                case(ui,&o["result"]);
            }
        }
        let draft=&report["revised_model_draft"];
        if !draft.is_null(){ui.label(format!("Draft revision {} → {} · fresh anchor {}",text(&draft["parent_revision_id"]),text(&draft["proposed_revision_id"]),text(&draft["revised_anchor"])));}
        ui.colored_label(Color32::YELLOW,"Separate draft only; no changes to current geometry, PMI, or released model.");
    }else if job==Job::FloatingHighdimensional{
        let d=&report["highdimensional"];
        ui.heading("High-dimensional joint candidate");
        ui.label(format!("{} · full fixed-adjustable proof {} · crossing structural edges {}",text(&d["status"]),text(&d["full_fixed_adjustable_proof"]),text(&d["crossing_structural_edges"])));
        ui.label(format!("Axis order {} · candidate box {}",text(&d["axes"]),text(&d["candidate_box"])));
        ui.label(format!("Conditional counterexample blocks {}",text(&d["universal_counterexample_block_ids"])));
        ui.collapsing("Full joint numerical result",|ui|case(ui,&d["full_result"]));
        for c in d["components"].as_array().into_iter().flatten(){
            ui.label(format!("Structural component {} · axes {} · edges {}",text(&c["id"]),text(&c["axis_indices"]),text(&c["structural_edge_count"])));
        }
        if !item["result"].is_null(){
            ui.label(format!("Block {} · axes {} · crossing neighbors {} · {}",text(&item["id"]),text(&item["axis_indices"]),text(&item["crossing_neighbor_axis_indices"]),text(&item["status"])));
            ui.label(format!("Conditional sub-box {}",text(&item["intervals"])));
            case(ui,&item["result"]);
        }
        ui.small("Block witnesses cannot be combined. Structural separation does not establish independence or automatic variable elimination.");
    }else if job==Job::FloatingObservedCover{
        let d=&report["analysis"]["adaptive_projection"];
        ui.heading("External joint-record finite assessment");
        ui.label(format!("Fresh cover {} · root {} · axes {}",text(&d["cover_status"]),text(&d["root_intervals"]),text(&d["axes"])));
        ui.label(format!("Route {} · {} · source {}",text(&item["id"]),text(&item["source_kind"]),text(&item["source"])));
        ui.label(format!("Units {} · numerical witnessed {} · excluded {} · unknown {} · unrepresented {}",text(&item["total_units"]),text(&item["model_witnessed_units"]),text(&item["model_excluded_units"]),text(&item["unknown_units"]),text(&item["unrepresented_units"])));
        ui.label(format!("Finite weighted numerical existence bounds {}",text(&item["finite_weight_fraction_bounds"])));
        ui.collapsing("Descriptive complete-record associations",|ui|{
            ui.label(format!("Complete record weight {}",text(&item["complete_record_weight_for_association"])));
            for a in item["descriptive_associations"].as_array().into_iter().flatten(){
                ui.label(format!("{} · weighted Pearson {}",text(&a["variable_ids"]),text(&a["descriptive_weighted_pearson"])));
            }
        });
        ui.collapsing("External record evidence",|ui|{
            for r in item["records"].as_array().into_iter().flatten(){
                ui.collapsing(format!("{} · count {} · {}",text(&r["id"]),text(&r["multiplicity"]),text(&r["status"])),|ui|{
                    ui.label(format!("Supporting nodes {} · anchor witness {} · outside variables {} · changed unselected {}",
                        text(&r["supporting_node_ids"]),text(&r["anchor_witness_used"]),text(&r["outside_model_variable_ids"]),text(&r["changed_unselected_variable_ids"])));
                    ui.label(format!("Evidence {}",text(&r["evidence"])));
                });
            }
        });
        ui.small("Supplied finite joint records only. No imputation, physical manufactured pass rate or population-yield estimate.");
    }else if job==Job::FloatingObservedRouteOptions{
        ui.heading("External joint-record route tradeoffs");
        ui.label(format!("Baseline {} · eligible Pareto routes {} · noneligible {}",text(&report["baseline_route_id"]),text(&report["pareto_route_ids"]),text(&report["noneligible_route_ids"])));
        ui.label(format!("Cost unit {} · scope {} · lot {}",text(&report["cost_unit"]),text(&report["comparable_cost_scope"]),text(&report["lot_size"])));
        ui.label(format!("Route {} · {} · weighted model existence {} · unknown {}",text(&item["route_id"]),text(&item["source_kind"]),text(&item["finite_existence_bounds"]),text(&item["unknown_fraction"])));
        ui.label(format!("Started-unit cost {} · modeled cost per witnessed unit {} – {} · dominated by {}",text(&item["started_unit_cost"]),text(&item["modeled_cost_per_witnessed_unit_lower"]),text(&item["modeled_cost_per_witnessed_unit_upper"]),text(&item["dominated_by_route_ids"])));
        ui.label(format!("Witness floor {} · unknown ceiling {} · cost ceiling {} · evidence {}",text(&item["meets_witness_floor"]),text(&item["meets_unknown_ceiling"]),text(&item["meets_cost_ceiling"]),text(&item["cost_evidence"])));
        ui.small("Finite externally supplied numerical records only. Modeled ratios are not costs per physically conforming unit; eligible Pareto options are not an automatic route choice.");
    }else if job==Job::FloatingDatumDiagnostics{
        let d=&report["datum_diagnostics"];
        ui.heading(format!("Counterfactual datum stage · {} / {}",text(&item["frame_id"]),text(&item["priority"])));
        ui.label(format!("Recovered model witnesses {} · contradictory classifications {}",text(&d["recovered_model_witnesses"]),text(&d["contradictory_classifications"])));
        ui.label(format!("Original {} · released {} · {}",text(&item["original_status"]),text(&item["released_status"]),text(&item["interpretation"])));
        ui.label(format!("Removed row indices {} · removed required boundary {}",text(&item["removed_row_indices"]),text(&item["removed_required_boundary_index"])));
        ui.label(format!("Original potential rank before {} / after {}",text(&item["original_potential_rank_before"]),text(&item["original_potential_rank_after"])));
        ui.small("Counterfactual omission of one model stage only. Not an actual datum change or standards-priority seating result.");
        if let Ok(k)=serde_json::from_value::<FaceKey>(item["face"].clone()){
            if ui.button(format!("Nominal datum face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);highlight=true;}
        }
        ui.collapsing("Counterfactual case and numerical witness",|ui|case(ui,&item["released_case"]));
    }else{case(ui,item)}
    highlight
}
