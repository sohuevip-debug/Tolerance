//! Presentation of existing allocation evidence; no numerical optimizer.
use eframe::egui::{self,Color32};
use serde_json::Value;
use tolerance_workbench::Job;
fn metric(x:&Value)->String{x.as_f64().map(|v|format!("{v:.6}")).unwrap_or_else(||"—".into())}
fn interval(x:&Value)->String{match (x[0].as_f64(),x[1].as_f64()){(Some(a),Some(b))=>format!("[{a:.6}, {b:.6}]"),_=>"—".into()}}
fn state(ui:&mut egui::Ui,v:&Value,pass:&str,fail:&str){
    match v.as_bool(){Some(true)=>{ui.colored_label(Color32::GREEN,pass);},Some(false)=>{ui.colored_label(Color32::YELLOW,fail);},None=>{ui.label("Unresolved");}}
}
fn allocation(ui:&mut egui::Ui,p:&Value,selected:&mut usize,continuous:bool){
    let values=&p[if continuous{"evaluations"}else{"alternatives"}];
    let Some(rows)=values.as_array()else{return};
    ui.small("Process scales apply signed record offsets about nominal zero. They are not drawing tolerances or a probability of manufactured yield.");
    let unit=p["cost_unit"].as_str().unwrap_or("");
    let base=p["baseline_index"].as_u64();let recommended=p["recommended_index"].as_u64();
    ui.label(format!("{} evaluated alternatives · cost unit: {unit}",rows.len()));
    if let Some(i)=recommended{ui.label(format!("Sample-policy recommendation: #{i} (review required)"));}else{ui.colored_label(Color32::YELLOW,"No policy-qualified recommendation");}
    if continuous{ui.small(format!("Local search termination: {}",p["termination"].as_str().unwrap_or("unknown")));}
    egui::ScrollArea::vertical().id_salt("allocation_candidate_scroll").max_height(260.0).show(ui,|ui|{
        egui::Grid::new("dimensional_allocation_rows").striped(true).show(ui,|ui|{
            for k in ["Option","Cost","Joint pass bounds","Unresolved","Policy"]{ui.strong(k);}ui.end_row();
            for (i,r) in rows.iter().enumerate(){
                let id=r["index"].as_u64();
                let label=format!("#{}{}",id.map(|n|n.to_string()).unwrap_or_else(||"?".into()),
                    if id.is_some()&&id==base{" baseline"}else if id.is_some()&&id==recommended{" recommended"}else{""});
                if ui.selectable_label(*selected==i,label).clicked(){*selected=i;}
                ui.label(metric(&r["total_cost_per_unit"]));ui.label(interval(&r["joint_pass_fraction_bounds"]));
                ui.label(metric(&r["unknown_fraction"]));state(ui,&r["meets_sample_policy"],"Meets finite policy","Not qualified");ui.end_row();
            }
        });
    });
    if let Some(r)=rows.get(*selected).or_else(||rows.first()){
        ui.collapsing("Selected option: variable levels and targets",|ui|{
            if let Some(choices)=r["choices"].as_array(){
                for c in choices{
                    ui.label(format!("{} · {} · signed scale {} · cost {} {unit}",
                        c["variable_id"].as_str().unwrap_or(""),c["level"]["id"].as_str().unwrap_or(""),
                        metric(&c["level"]["offset_scale"]),metric(&c["level"]["cost_per_unit"])));
                    ui.small(c["level"]["engineering_evidence"].as_str().unwrap_or(""));
                }
            }
            if let Some(targets)=r["targets"].as_array(){
                for t in targets{ui.label(format!("{}: {} · required lower {}",
                    t["measurement_id"].as_str().unwrap_or(""),interval(&t["pass_fraction_bounds"]),metric(&t["required_pass_fraction"])));}
            }
            ui.small("Select the explicit evaluated option index in the exported paired-comparison or GD&T acquisition handoff. No automatic change is made.");
        });
    }
}
fn paired(ui:&mut egui::Ui,p:&Value){
    ui.small("Same base records and original dimensional model; process-scale counterfactuals only.");
    ui.label(format!("Cost change per unit: {} {}",metric(&p["cost_change_per_unit"]),p["cost_unit"].as_str().unwrap_or("")));
    let j=&p["joint"];
    ui.label(format!("Joint pass bounds: {} → {}",interval(&j["before_pass_fraction_bounds"]),interval(&j["after_pass_fraction_bounds"])));
    ui.label(format!("Paired change bounds: {}",interval(&j["paired_pass_fraction_change_bounds"])));
    ui.label(format!("Observed recoveries {} · regressions {} · both known {}",j["observed_recoveries"],j["observed_regressions"],j["both_known"]));
    state(ui,&p["after_meets_sample_policy"],"After meets finite policy","After does not meet finite policy");
    if let Some(targets)=p["targets"].as_array(){
        ui.collapsing("Paired target outcomes",|ui|{
            for t in targets{
                ui.label(format!("{} · {} → {} · paired change {}",
                    t["measurement_id"].as_str().unwrap_or(""),interval(&t["pass"]["before_pass_fraction_bounds"]),
                    interval(&t["pass"]["after_pass_fraction_bounds"]),interval(&t["pass"]["paired_pass_fraction_change_bounds"])));
            }
        });
    }
}
pub fn show(ui:&mut egui::Ui,job:Job,p:&Value,selected:&mut usize){
    match job{
        Job::ParametricAllocation|Job::ParametricContinuousAllocation=>allocation(ui,p,selected,job==Job::ParametricContinuousAllocation),
        Job::ParametricAllocationAdvice=>{
            allocation(ui,&p["allocation"],selected,false);
            ui.collapsing("Context-dependent dimensional changes",|ui|{
                ui.small("Isolated and conditional contrasts are not additive causal contributions.");
                if let Some(changes)=p["changes"].as_array(){
                    for c in changes{
                        ui.label(format!("{}: {} → {}",c["variable_id"].as_str().unwrap_or(""),
                            c["baseline_level"]["id"].as_str().unwrap_or(""),c["recommended_level"]["id"].as_str().unwrap_or("")));
                        ui.small(format!("Isolated joint lower-bound change: {} · recommended-context change: {}",
                            metric(&c["isolated_from_baseline"]["joint_conservative_pass_fraction_delta"]),
                            metric(&c["conditional_at_recommended_context"]["joint_conservative_pass_fraction_delta"])));
                    }
                }
            });
        }
        Job::ParametricAllocationCompare=>paired(ui,p),
        Job::ParametricAllocationReview=>{
            if let Some(gates)=p["gates"].as_array(){
                ui.heading("Engineering review gates");
                for g in gates{
                    ui.horizontal_wrapped(|ui|{state(ui,&g["satisfied"],"Met","Not met");
                        ui.label(format!("{} · observed {} · required {}",g["name"].as_str().unwrap_or(""),g["observed"].as_str().unwrap_or(""),g["required"].as_str().unwrap_or("")));});
                }
            }
            ui.small("New evidence and reanalysis required. Even satisfied gates do not approve PMI or manufacturing release.");
            paired(ui,&p["comparison"]);
        }
        Job::ParametricRouteAllocation=>{
            ui.small("Independent process populations; shared dimensional targets and reviewed cost basis, not paired causal manufacturing effects.");
            if p["recommended"].is_object(){ui.label(format!("Sample-policy recommendation: {} #{}",p["recommended"]["route_id"].as_str().unwrap_or(""),p["recommended"]["alternative_index"]));}
            else{ui.colored_label(Color32::YELLOW,"No policy-qualified route option");}
            if let Some(routes)=p["routes"].as_array(){
                for route in routes{
                    ui.collapsing(route["route_id"].as_str().unwrap_or("route"),|ui|{
                        ui.small(route["process_evidence"].as_str().unwrap_or(""));
                        if let Some(options)=route["options"].as_array(){
                            for o in options{ui.horizontal_wrapped(|ui|{
                                ui.label(format!("#{} · total cost {} · objective {}",o["index"],metric(&o["total_cost_per_started_unit"]),metric(&o["objective_value"])));
                                state(ui,&o["meets_policy"],"Meets finite policy","Not qualified");
                            });}
                        }
                    });
                }
            }
        }
        _=>{}
    }
}
