//! Shared axial result display. Read the existing solver's signed Jacobian;
//! never infer a deformed geometry or a joint manufacturing probability.
use eframe::egui::{self,Color32};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::FaceKey;
fn number(v:&Value)->String{v.as_f64().filter(|x|x.is_finite()).map(|x|format!("{x:+.6}")).unwrap_or_else(||"—".into())}
pub fn show(ui:&mut egui::Ui,data:&Value,selected:&mut Option<FaceKey>)->bool{
    let mut highlight=false;
    let (Some(vars),Some(outputs),Some(matrix))=(data["variables"].as_array(),data["outputs"].as_array(),data["jacobian_mm_per_mm"].as_array())else{return false};
    if vars.len()>128||outputs.len()>64||matrix.len()!=outputs.len()||matrix.iter().any(|r|r.as_array().is_none_or(|a|a.len()!=vars.len())){
        ui.colored_label(Color32::YELLOW,"Shared result matrix dimensions unavailable.");return false
    }
    ui.heading("Shared axial target intervals");
    egui::Grid::new("shared_outputs").striped(true).show(ui,|ui|{
        for h in ["Target","Nominal mm","Worst min mm","Worst max mm","Decision"]{ui.strong(h);}ui.end_row();
        for o in outputs{
            ui.label(o["id"].as_str().unwrap_or("?"));
            for k in ["nominal_mm","worst_min_mm","worst_max_mm"]{ui.label(number(&o[k]));}
            ui.label(match o["worst_case_pass"].as_bool(){Some(true)=>"Within limits",Some(false)=>"Outside limits",None=>"Unknown"});
            ui.end_row();
        }
    });
    ui.collapsing("Signed variable sensitivities and exact face links",|ui|{
        ui.small("Coefficients are signed mm/mm from the shared solver; each variable is counted once. They are not measured statistical correlations.");
        egui::ScrollArea::both().max_height(340.).show(ui,|ui|{
            egui::Grid::new("shared_jacobian").striped(true).show(ui,|ui|{
                ui.strong("Variable / exact faces");ui.strong("Bounds mm");
                for o in outputs{ui.strong(o["id"].as_str().unwrap_or("?"));}ui.end_row();
                for (i,v) in vars.iter().enumerate(){
                    ui.vertical(|ui|{
                        ui.label(v["id"].as_str().unwrap_or("?"));
                        for end in ["a","b"]{
                            if let Ok(k)=serde_json::from_value::<FaceKey>(v["identity"][end].clone()){
                                if ui.selectable_label(selected.as_ref()==Some(&k),format!("{} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);highlight=true;}
                            }
                        }
                    });
                    ui.label(format!("[{}, {}]",number(&v["lower_mm"]),number(&v["upper_mm"])));
                    for r in matrix{ui.label(number(&r[i]));}ui.end_row();
                }
            });
        });
    });
    ui.collapsing("Worst-case interval-span contribution by target",|ui|{
        ui.small("Signed interval width share, not variance contribution or manufacturing yield.");
        match tolerance_workbench::shared_review::contributions(data){
            Ok(targets)=>for t in targets{
                ui.collapsing(format!("{} · span {:.6} mm",t.target_id,t.total_span_mm),|ui|{
                    for c in t.variables.iter().filter(|c|c.coefficient!=0.){
                        ui.label(format!("{} · coefficient {:+.4} · span {:.6} mm",c.variable_id,c.coefficient,c.span_mm));
                        if let Some(share)=c.span_share{ui.add(egui::ProgressBar::new(share.clamp(0.,1.) as f32).show_percentage());}
                        if let Some(v)=vars.iter().find(|v|v["id"].as_str()==Some(c.variable_id.as_str())){
                            ui.horizontal_wrapped(|ui|{
                                for end in ["a","b"]{
                                    if let Ok(k)=serde_json::from_value::<FaceKey>(v["identity"][end].clone()){
                                        if ui.small_button(format!("{} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);highlight=true;}
                                    }
                                }
                            });
                        }
                    }
                });
            },
            Err(e)=>{ui.colored_label(Color32::YELLOW,e);}
        }
    });
    if let Some(opt)=data.get("optimization").filter(|v|v.is_object()){
        ui.heading("Proposed symmetric allocation (not applied)");
        ui.small(opt["status"].as_str().unwrap_or("proposal requires review"));
        if let Some(allocs)=opt["allocation"]["allocations"].as_array(){
            egui::Grid::new("shared_allocations").striped(true).show(ui,|ui|{
                ui.strong("Variable");ui.strong("Proposed half-width mm");ui.strong("Source");ui.end_row();
                for a in allocs.iter().take(128){ui.label(a["variable_id"].as_str().unwrap_or("?"));ui.label(number(&a["half_width"]));ui.label(a["source"].as_str().unwrap_or(""));ui.end_row();}
            });
        }
        ui.label(format!("Surrogate cost: {} · numerical relative gap: {}",number(&opt["allocation"]["surrogate_cost"]),number(&opt["allocation"]["relative_optimality_gap"])));
        if let Some(proposed)=opt["proposed_outputs"].as_array(){
            for o in proposed.iter().take(64){ui.label(format!("{}: [{}, {}] mm",o["id"].as_str().unwrap_or("?"),number(&o["worst_min_mm"]),number(&o["worst_max_mm"])));}
        }
    }
    highlight
}
