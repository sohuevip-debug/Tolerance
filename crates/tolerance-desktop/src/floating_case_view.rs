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
    ui.label(format!("Signed manufacturing offsets: {}",text(&t["values"])));
    if t["status"].as_str()==Some("outside_reviewed_model_domain"){ui.label(format!("Outside variables: {}",text(&t["outside_variable_ids"]))) ;return}
    ui.collapsing("Selected common configuration search",|ui|search(ui,&t["selected_search"]));
    ui.collapsing("Base assembly / datum feasibility diagnosis",|ui|search(ui,&t["base_search"]));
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
    let q=if job==Job::FloatingCaseProcessOptions{&report["analysis"]["case_qualification"]}else{&report["case_qualification"]};
    ui.heading("Selected common-configuration qualification");
    ui.small("Fixed manufacturing offsets and shared adjustable columns in a reviewed first-order numerical model; no physical seating or manufacturing-yield certificate.");
    ui.label(format!("Witnessed {} · infeasible in model {} · unresolved {} · outside domain {}",text(&q["witnessed"]),text(&q["infeasible_in_model"]),text(&q["unresolved"]),text(&q["outside_domain"])));
    ui.label(format!("Explicit case existence bounds: {}",text(&q["finite_existence_bounds"])));
    ui.label(format!("Reference origin {} mm · reference length {} mm",text(&q["reference_origin_mm"]),text(&q["reference_length_mm"])));
    ui.label(format!("Manufacturing variable order: {}",text(&q["variable_order"])));
    ui.collapsing("Selected target scope",|ui|{
        for t in q["selected_targets"].as_array().into_iter().flatten(){
            ui.label(format!("{} · {} · evidence: {}",text(&t["kind"]),text(&t["id"]),text(&t["evidence"])));
            ui.horizontal_wrapped(|ui|{
                for f in t["faces"].as_array().into_iter().flatten(){
                    if let Ok(k)=serde_json::from_value::<FaceKey>(f.clone()){
                        if ui.small_button(format!("Nominal face {} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);highlight=true;}
                    }
                }
            });
        }
        ui.small("Profile node selections are node checks, not whole-profile qualification.");
    });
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
    }else{case(ui,item)}
    highlight
}
