//! Structured constraint diagnostics. This is not a physical motion animation.
use eframe::egui::{self,Color32};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::FaceKey;
fn face(v:&Value)->Option<FaceKey>{serde_json::from_value(v.clone()).ok()}
fn number(v:&Value)->String{v.as_f64().map(|x|format!("{x:.5e}")).unwrap_or_else(||"—".into())}
fn vec3(v:&Value)->String{if let Some(a)=v.as_array(){a.iter().map(number).collect::<Vec<_>>().join(", ")}else{"—".into()}}
pub fn show(ui:&mut egui::Ui,report:&Value,selected:&mut Option<FaceKey>)->bool{
    let mobility=&report["constraints"]["mobility"];
    let mut picked=false;
    ui.heading("Constraint diagnostics");
    ui.horizontal_wrapped(|ui|{
        ui.label(format!("Before mates: {} DOF",mobility["free_rigid_body_dof_before_mates"]));
        ui.label(format!("Rank: {}",mobility["independent_constraint_rank"]));
        ui.label(format!("Dependent rows: {}",mobility["redundant_constraint_rows"]));
        ui.colored_label(Color32::YELLOW,format!("Remaining infinitesimal DOF: {}",mobility["remaining_infinitesimal_dof"]));
    });
    ui.small("Rank contribution is order-dependent. Dependent rows are not proof of a conflict.");
    if let Some(rows)=report["mates"].as_array(){
        ui.collapsing(format!("Mate rank contributions ({})",rows.len()),|ui|{
            egui::Grid::new("constraint_mates").striped(true).show(ui,|ui|{
                for label in ["Mate","Rows","Rank increment","Dependent","Exact faces"]{ui.strong(label);}ui.end_row();
                for row in rows.iter().take(128){
                    for k in ["mate_index","rows","incremental_independent_rows","incremental_dependent_rows"]{ui.label(row[k].to_string());}
                    ui.horizontal_wrapped(|ui|{for k in ["a","b"]{if let Some(f)=face(&row[k]){
                        if ui.selectable_label(selected.as_ref()==Some(&f),format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);picked=true}
                    }}});ui.end_row();
                }
            });
            if rows.len()>128{ui.label("Display capped; complete data in exported report.");}
        });
    }
    if let Some(rows)=report["closure_equations"].as_array(){
        ui.collapsing(format!("RHS compatibility equations ({})",rows.len()),|ui|{
            ui.small("Physical multiplier converts explicit RHS in mm or radians. Equation sum must equal zero for a compatible linear model.");
            for (i,row) in rows.iter().take(64).enumerate(){
                ui.push_id(i,|ui|{ui.collapsing(format!("{} · residual {}",row["dependent_row_id"],number(&row["max_relative_residual"])),|ui|{
                    if let Some(terms)=row["terms"].as_array(){for t in terms.iter().take(128){
                        ui.monospace(format!("{}: {} × RHS ({})",t["row_id"],number(&t["physical_rhs_multiplier"]),t["rhs_unit"]));
                    }if terms.len()>128{ui.small("Terms capped for display; export complete equations.");}}
                });});
            }
            if rows.len()>64{ui.small("Additional equations included in export.");}
        });
    }
    if let Some(rows)=report["free_motion_modes"].as_array(){
        ui.collapsing(format!("Free twist basis ({})",rows.len()),|ui|{
            ui.small("Arbitrary normalized basis, not calibrated travel or physical displacement. Translation is at the scenario reference origin.");
            for (i,row) in rows.iter().take(64).enumerate(){
                ui.push_id(i,|ui|{ui.collapsing(format!("Mode {i} · residual {}",number(&row["max_normalized_equation_residual"])),|ui|{
                    if let Some(bodies)=row["bodies"].as_array(){for b in bodies{
                        ui.label(format!("{}",b["occurrence_key"]));
                        ui.monospace(format!("t (mm/amplitude): {}",vec3(&b["translation_at_reference_mm_per_amplitude"])));
                        ui.monospace(format!("ω (rad/amplitude): {}",vec3(&b["rotation_vector_rad_per_amplitude"])));
                    }}
                });});
            }
            if rows.len()>64{ui.small("Additional modes included in export.");}
        });
    }
    picked
}

pub fn datum(ui:&mut egui::Ui,item:&Value,selected:&mut Option<FaceKey>)->bool{
    if item.get("datum").is_none(){return false}
    let mut picked=false;
    ui.heading("Nominal datum frame");
    ui.small("Priority and sign choices are hypotheses; no drawing requirement was recovered.");
    for (label,k) in [("A · primary","primary"),("B · secondary","secondary"),("C · tertiary","tertiary")]{
        let d=&item["datum"][k];
        ui.horizontal_wrapped(|ui|{
            ui.strong(label);
            if let Some(f)=face(&d["face"]){
                if ui.selectable_label(selected.as_ref()==Some(&f),format!("{} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);picked=true}
            }
            if d["reverse_normal"].as_bool()==Some(true){ui.small("Sign reversed for right-handed frame");}
        });
    }
    let frame=&item["frame"];
    for (label,k) in [("Origin (mm)","origin_mm"),("X","x"),("Y","y"),("Z","z")]{ui.monospace(format!("{label}: {}",vec3(&frame[k])));}
    if let Some(zones)=item["nominal_zone_candidates"].as_array(){
        ui.collapsing(format!("Applicable nominal zone hypotheses ({})",zones.len()),|ui|{
            ui.small("No tolerances or inspected points supplied. These are not pass/fail results.");
            for z in zones{ui.horizontal_wrapped(|ui|{
                if let Some(f)=face(&z["feature"]){
                    if ui.selectable_label(selected.as_ref()==Some(&f),format!("#{}",f.topology_id)).clicked(){*selected=Some(f);picked=true}
                }
                ui.label(z["kind"].as_str().unwrap_or("unknown"));
                if let Some(alt)=z["alternative_zone"].as_str(){ui.small(format!("or {alt}"));}
            });}
        });
    }
    picked
}
