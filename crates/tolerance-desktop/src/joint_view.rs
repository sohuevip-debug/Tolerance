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

fn num(v:&Value)->String{v.as_f64().filter(|x|x.is_finite()).map(|x|format!("{x:+.6}")).unwrap_or_else(||"—".into())}
/// Present actual solver constraint margins; size and projected constraints
/// remain distinct. A finite recorded fraction is not a production yield.
pub fn show(ui:&mut egui::Ui,v:&Value,selection:&mut Option<FaceKey>)->bool{
    let old=selection.clone();let analysis=&v["analysis"];
    ui.heading("Mixed ideal-mate model");
    ui.small(v["limitations"].as_str().unwrap_or("First-order reviewed model; no physical collision or release claim."));
    let mobility=&v["constraint_system"]["mobility"];
    ui.label(format!("Constraint rank: {} · Remaining infinitesimal DOF: {}",mobility["independent_constraint_rank"],mobility["remaining_infinitesimal_dof"]));
    ui.label(format!("Projection equation residual: {}",v["projection_equation_residual"]));
    ui.collapsing("Planar target and diameter bindings",|ui|{
        for d in v["planar_bindings"].as_array().into_iter().flatten().take(64){
            ui.label(format!("{} · {}",d["functional_id"],d["id"]));review::face(ui,&d["a"],selection);review::face(ui,&d["b"],selection);
        }
        for d in v["diameter_bindings"].as_array().into_iter().flatten().take(64){
            ui.label(format!("{} · nominal {} mm · bounds {}",d["id"],num(&d["nominal_diameter_mm"]),d["limits_mm"]));review::face(ui,&d["face"],selection);
        }
    });
    ui.collapsing("Finite fit stations / exact faces",|ui|{
        for d in v["fit_bindings"].as_array().into_iter().flatten().take(16){
            ui.label(format!("{} · {}",d["id"],d["constraint_prefix"]));review::face(ui,&d["finite_fit"]["hole"],selection);review::face(ui,&d["finite_fit"]["shaft"],selection);
            ui.small(format!("Projected span stations mm: {} · minimum projected radial clearance: {} mm",d["projected_overlap_stations_mm"],num(&d["minimum_projected_radial_clearance_mm"])));
        }
    });
    ui.heading("Worst-case constraints");
    egui::Grid::new("joint_constraint_results").striped(true).show(ui,|ui|{
        for h in ["Constraint","Margin mm","Model decision"]{ui.strong(h);}ui.end_row();
        for row in analysis["constraints"].as_array().into_iter().flatten().take(256){
            ui.label(row["id"].as_str().unwrap_or("?"));ui.label(num(&row["worst_margin_mm"]));
            match row["worst_case_certified_in_linear_model"].as_bool(){
                Some(true)=>{ui.colored_label(Color32::LIGHT_BLUE,"Certified in linear model");}
                Some(false)=>{ui.colored_label(Color32::YELLOW,"Not certified");}
                None=>{ui.label("Unknown");}
            }ui.end_row();
        }
    });
    if let Some(q)=analysis["quality"].as_object(){
        ui.heading("Conditional process evidence");
        ui.small(q.get("source").and_then(Value::as_str).unwrap_or("Unknown source"));
        ui.label(format!("Records: {} · in box: {} · out of box: {}",analysis["quality"]["records"],analysis["quality"]["in_box"],analysis["quality"]["out_of_box"]));
        ui.label(format!("Accepted / rejected in box: {} / {}",analysis["quality"]["accepted_in_box"],analysis["quality"]["rejected_in_box"]));
        ui.label(format!("Conditional fraction: {} · all-record bounds: {}",analysis["quality"]["conditional_pass_fraction"],analysis["quality"]["all_records_pass_fraction_bounds"]));
        ui.small("Finite records and explicit model only. Out-of-box records remain unknown; no production population guarantee.");
    }else{ui.small("No supplied process evidence; quality fraction unavailable.");}
    if let Some(o)=analysis.get("optimization").filter(|x|x.is_object()){
        ui.heading("Mixed allocation proposal (not applied)");
        ui.small(o["status"].as_str().unwrap_or("Requires engineering review"));
        egui::Grid::new("joint_allocations").striped(true).show(ui,|ui|{
            for h in ["Variable","Unit","Proposed half-width","Source"]{ui.strong(h);}ui.end_row();
            for a in o["allocation"]["allocations"].as_array().into_iter().flatten().take(128){
                ui.label(a["variable_id"].as_str().unwrap_or("?"));ui.label(a["unit"].as_str().unwrap_or("?"));ui.label(num(&a["half_width"]));ui.label(a["source"].as_str().unwrap_or(""));ui.end_row();
            }
        });
        ui.label(format!("Surrogate cost: {} · numerical relative gap: {}",num(&o["allocation"]["surrogate_cost"]),num(&o["allocation"]["relative_optimality_gap"])));
        for c in o["final_constraints"].as_array().into_iter().flatten().take(256){ui.label(format!("{} · proposed margin {} mm",c["id"],num(&c["worst_margin_mm"])));}
    }
    *selection!=old
}
