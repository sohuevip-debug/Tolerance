//! Structured engineering review. Exact geometry and mate channel identities
//! are read-only; every added numerical assumption is explicit.
use eframe::egui::{self,Color32};
use serde_json::{json,Value};
use tolerance_drafton_bridge::exchange::FaceKey;
use crate::review;
pub fn edit(ui:&mut egui::Ui,v:&mut Value,selection:&mut Option<FaceKey>)->bool{
    let mut changed=false;
    ui.label("Mixed model reviewer");changed|=review::text(ui,&mut v["reviewer"]);
    ui.label("Engineering model / bounds basis");changed|=review::text(ui,&mut v["source"]);
    ui.label("Confirm unassigned rows are ideal zero-increment constraints");changed|=review::checked(ui,&mut v["unassigned_rows_are_ideal"]);
    ui.small("Kinematic coordinates are not automatically manufacturing errors; size coordinates represent a proposed bounded model, not a process distribution.");
    let ids=v["inputs"].as_array().into_iter().flatten().map(|r|r["variable"]["id"].as_str().unwrap_or("?").to_owned()).collect::<Vec<_>>();
    ui.collapsing("Kinematic and size variable bounds",|ui|{
        if let Some(rows)=v["inputs"].as_array_mut(){for (i,r) in rows.iter_mut().enumerate(){
            ui.push_id(("joint_var",i),|ui|{
                ui.label(format!("{} · {}",r["variable"]["id"],r["variable"]["unit"]));
                ui.label("Source");changed|=review::text(ui,&mut r["variable"]["source"]);
                ui.label("Lower");changed|=review::number(ui,&mut r["variable"]["lower"]);
                ui.label("Upper");changed|=review::number(ui,&mut r["variable"]["upper"]);
                ui.collapsing("Read-only mate channels",|ui|{
                    for c in r["channels"].as_array().into_iter().flatten(){ui.small(format!("{} · {} · {}",c["row_id"],c["rhs_unit"],c["coefficient_per_unit"]));}
                });
            });
        }}
    });
    ui.collapsing("Planar targets",|ui|{
        if let Some(rows)=v["planar_measurements"].as_array_mut(){for (i,r) in rows.iter_mut().enumerate(){
            ui.push_id(("joint_planar",i),|ui|{
                ui.label(r["id"].as_str().unwrap_or("?"));review::face(ui,&r["a"],selection);review::face(ui,&r["b"],selection);
                let c=review::limits(ui,&mut r["limits_mm"]);if c{r["confirmed"]=json!(false);}changed|=c;
                ui.label("Confirmed planar target");changed|=review::checked(ui,&mut r["confirmed"]);
            });
        }}
    });
    ui.collapsing("Diameter model and signed coefficients",|ui|{
        if let Some(rows)=v["diameters"].as_array_mut(){for (i,r) in rows.iter_mut().enumerate(){
            ui.push_id(("joint_size",i),|ui|{
                review::face(ui,&r["face"],selection);
                ui.label(format!("Reviewed diameter limits mm: {}",r["diameter_limits_mm"]));
                ui.label("Diameter binding evidence");let mut c=review::text(ui,&mut r["source"]);
                ui.collapsing("Diameter change per variable unit",|ui|{
                    if let Some(a)=r["coefficients_mm_per_unit"].as_array_mut(){for (j,x) in a.iter_mut().enumerate(){
                        ui.push_id(("coef",j),|ui|{ui.label(ids.get(j).map(String::as_str).unwrap_or("?"));c|=review::number(ui,x);});
                    }}
                });
                if c{r["confirmed"]=json!(false);}changed|=c;
                ui.label("Confirmed diameter model");changed|=review::checked(ui,&mut r["confirmed"]);
            });
        }}
    });
    ui.collapsing("Projected clearance and axis-position requirements",|ui|{
        ui.colored_label(Color32::YELLOW,"These requirements are not copied from coaxial size-only clearance.");
        if let Some(rows)=v["fits"].as_array_mut(){for (i,r) in rows.iter_mut().enumerate(){
            ui.push_id(("joint_fit",i),|ui|{
                ui.label(r["id"].as_str().unwrap_or("?"));review::face(ui,&r["hole"],selection);review::face(ui,&r["shaft"],selection);
                ui.label("Projected clearance requirement source");let mut c=review::text(ui,&mut r["source"]);
                ui.label("Minimum projected radial clearance mm");c|=review::number(ui,&mut r["minimum_projected_radial_clearance_mm"]);
                ui.label("Optional maximum axis-position diameter mm");c|=review::number(ui,&mut r["maximum_axis_position_diameter_mm"]);
                if c{r["confirmed"]=json!(false);}changed|=c;
                ui.label("Confirmed projection requirement");changed|=review::checked(ui,&mut r["confirmed"]);
            });
        }}
    });
    changed
}
