use eframe::egui::{self,Color32};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::FaceKey;

fn interval(v:&Value)->String{
    match (v.get(0).and_then(Value::as_f64),v.get(1).and_then(Value::as_f64)){
        (Some(a),Some(b))=>format!("[{a:.6}, {b:.6}] mm"),_=>"Unavailable".into(),
    }
}
pub fn show(ui:&mut egui::Ui,content:&Value,selected:&mut Option<FaceKey>)->bool{
    let mut navigate=false;
    let e=&content["envelope"];
    ui.heading("Bounded functional envelope");
    ui.small("First-order nominal assembly model. Bounds are conservative for the reviewed linear constraints, not finite contact simulations.");
    let status=e["status"].as_str().unwrap_or("unknown");
    let (label,color)=match status{
        "infeasible_in_reviewed_linear_model"=>("No feasible point in the reviewed linear model",Color32::RED),
        "feasible_witness_found_outer_bounds_conservative"=>("Feasible linear witness found",Color32::GREEN),
        _=>("Feasibility unresolved",Color32::YELLOW),
    };
    ui.colored_label(color,label);
    ui.label(format!("Visited {} · excluded {} · retained {} · midpoint witnesses {}",
        e["visited_nodes"],e["discarded_infeasible_boxes"],e["retained_boxes"],e["feasible_midpoints"]));
    if e["budget_exhausted"].as_bool()==Some(true){
        ui.colored_label(Color32::YELLOW,"Search budget exhausted: unvisited regions remain in the outer envelope.");
    }
    if let Some(limits)=content["limitations"].as_str(){ui.small(limits);}
    if let Some(outputs)=e["outputs"].as_array(){
        egui::Grid::new("floating_envelope_outputs").striped(true).show(ui,|ui|{
            for label in ["Probe","Outer bounds","Reviewed limits","Witness enclosure","Outcome"]{ui.strong(label);}ui.end_row();
            for (i,o) in outputs.iter().enumerate(){
                let id=content["measurements"].get(i).and_then(|m|m["id"].as_str()).unwrap_or("Probe");
                ui.label(id);ui.label(interval(&o["outer_bounds_mm"]));ui.label(interval(&o["limits_mm"]));ui.label(interval(&o["witnessed_values_mm"]));
                if o["witnessed_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Witness outside limits");}
                else if o["outer_bounds_within_limits"].as_bool()==Some(true){
                    ui.colored_label(Color32::GREEN,if e["feasible_midpoints"].as_u64().unwrap_or(0)>0||e["fully_feasible_boxes"].as_u64().unwrap_or(0)>0{"Envelope in limits"}else{"Conditional inclusion"});
                }else{ui.colored_label(Color32::YELLOW,"Not established");}
                ui.end_row();
            }
        });
    }
    if let Some(zones)=e["axis_zones"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Axis position diameter");
        ui.small("Finite analytic target segment relative to rotating reference axis. Each violating witness uses a single joint input vector.");
        for (i,o) in zones.iter().enumerate(){
            let q=&content["axis_positions"][i];
            ui.group(|ui|{
                ui.strong(q["id"].as_str().unwrap_or("Axis position"));
                ui.label(format!("Outer diameter: {} · limit: {} mm",interval(&o["outer_diameter_mm"]),o["diameter_limit_mm"]));
                ui.label(format!("Largest witnessed diameter enclosure: {}",interval(&o["strongest_witness_diameter_mm"])));
                if o["witnessed_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Joint witness exceeds zone");}
                else if o["outer_bounds_within_limit"].as_bool()==Some(true){
                    ui.colored_label(Color32::GREEN,if e["feasible_midpoints"].as_u64().unwrap_or(0)>0||e["fully_feasible_boxes"].as_u64().unwrap_or(0)>0{"Envelope in zone"}else{"Conditional inclusion"});
                }else{ui.colored_label(Color32::YELLOW,"Zone verdict unresolved");}
                ui.horizontal(|ui|{
                    for (name,label) in [("target","Select target cylinder"),("reference","Select reference cylinder")]{
                        if let Ok(key)=serde_json::from_value::<FaceKey>(q[name].clone()){
                            if ui.button(label).clicked(){*selected=Some(key);navigate=true;}
                        }
                    }
                });
                ui.collapsing("Axis geometry and witness",|ui|{
                    ui.label(format!("Endpoint radial coordinates (nominal mm): {}",content["axis_traces"][i]["nominal_radial_mm"]));
                    ui.label(format!("Exported geometry error sum: {} mm (not included in zone)",content["axis_traces"][i]["geometry_error_sum_mm"]));
                    if !o["strongest_witness"].is_null(){ui.small("Complete joint normalized vector is preserved in the engineering report.");}
                });
            });
        }
    }
    ui.small("Witnesses and bounds apply to the linear model only. Outer bounds beyond limits do not prove a violation; absence of a witness does not prove infeasibility.");
    navigate
}
