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
    if let Some(frames)=content["datum_frame_traces"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Ordered datum simulator frames");
        ui.small("Potential locator rank is not fixed degrees of freedom. Material-boundary clearances are ideal radial constraints.");
        ui.label(format!("Boundary-excluded boxes: {} · unresolved retained: {}",e["boundary_excluded_boxes"],e["boundary_unresolved_retained_boxes"]));
        for (i,t) in frames.iter().enumerate(){
            ui.group(|ui|{
                ui.strong(t["id"].as_str().unwrap_or("Datum frame"));
                let policy=&content["datum_frames"][i];
                ui.label(format!("Datum occurrence: {} · cumulative potential rank: {}",policy["datum_occurrence"],t["cumulative_potential_rank"]));
                if let Some(stages)=policy["stages"].as_array(){for (j,stage) in stages.iter().enumerate(){
                    ui.horizontal_wrapped(|ui|{
                        ui.label(format!("{} · {}",stage["priority"],stage["model"]["kind"]));
                        if let Some(index)=t["stage_boundary_indices"][j].as_u64(){ui.label(format!("Radial boundary clearance: {}",interval(&e["axis_zones"][index as usize]["gauge"]["outer_radial_clearance_mm"])));}
                        if let Ok(key)=serde_json::from_value::<FaceKey>(stage["face"].clone()){
                            if ui.small_button("Select datum feature").clicked(){*selected=Some(key);navigate=true;}
                        }
                    });
                }}
            });
        }
    }
    if let Some(outputs)=e["outputs"].as_array(){
        egui::Grid::new("floating_envelope_outputs").striped(true).show(ui,|ui|{
            for label in ["Probe","Outer bounds","Reviewed limits","Witness enclosure","Outcome"]{ui.strong(label);}ui.end_row();
            for (i,o) in outputs.iter().take(content["measurements"].as_array().map_or(0,Vec::len)).enumerate(){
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
        for (i,o) in zones.iter().take(content["axis_positions"].as_array().map_or(0,Vec::len)).enumerate(){
            let q=&content["axis_positions"][i];
            ui.group(|ui|{
                ui.strong(q["id"].as_str().unwrap_or("Axis position"));
                ui.label(format!("Outer diameter: {} · limit: {} mm",interval(&o["outer_diameter_mm"]),o["diameter_limit_mm"]));
                ui.label(format!("Largest witnessed diameter enclosure: {}",interval(&o["strongest_witness_diameter_mm"])));
                if let Some(mat)=o.get("material").filter(|v|!v.is_null()){
                    let condition=q["material"]["condition"].as_str().unwrap_or("unknown");
                    ui.strong(format!("Material condition: {condition}"));
                    ui.label(format!("Size envelope: {} · size limits: {}",interval(&mat["outer_size_mm"]),interval(&mat["size_limits_mm"])));
                    ui.label(format!("Bonus envelope: {} · diameter minus allowance: {}",interval(&mat["outer_bonus_mm"]),interval(&mat["outer_margin_mm"])));
                    if mat["witnessed_size_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Joint witness outside size limits");}
                    if mat["witnessed_zone_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Joint witness exceeds effective zone");}
                    if mat["witnessed_size_violation"].as_bool()!=Some(true)&&mat["witnessed_zone_violation"].as_bool()!=Some(true){
                        if mat["outer_joint_within_limits"].as_bool()==Some(true){
                            ui.colored_label(Color32::GREEN,if e["feasible_midpoints"].as_u64().unwrap_or(0)>0||e["fully_feasible_boxes"].as_u64().unwrap_or(0)>0{"Size and effective zone in limits"}else{"Conditional inclusion"});
                        }else{ui.colored_label(Color32::YELLOW,"Joint size / zone verdict unresolved");}
                    }
                    ui.collapsing("Strongest joint margin witness",|ui|{
                        ui.label(format!("Diameter: {} · size: {} · bonus: {}",
                            interval(&mat["strongest_margin_witness_diameter_mm"]),interval(&mat["strongest_margin_witness_size_mm"]),interval(&mat["strongest_margin_witness_bonus_mm"])));
                        ui.label(format!("Diameter minus allowance: {}",interval(&mat["strongest_margin_witness_mm"])));
                    });
                }else if o["witnessed_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Joint witness exceeds zone");}
                else if o["outer_bounds_within_limit"].as_bool()==Some(true){
                    ui.colored_label(Color32::GREEN,if e["feasible_midpoints"].as_u64().unwrap_or(0)>0||e["fully_feasible_boxes"].as_u64().unwrap_or(0)>0{"Envelope in zone"}else{"Conditional inclusion"});
                }else{ui.colored_label(Color32::YELLOW,"Zone verdict unresolved");}
                if let Some(g)=o.get("gauge").filter(|v|!v.is_null()){
                    let trace=&content["axis_traces"][i]["gauge_trace"];
                    ui.separator();ui.strong("Virtual condition / radial gauge");
                    ui.label(format!("{} · theoretical VC {} mm · used gauge {} mm",trace["kind"],trace["virtual_condition_mm"],g["gauge_diameter_mm"]));
                    ui.label(format!("Radial clearance envelope: {}",interval(&g["outer_radial_clearance_mm"])));
                    let status=g["status"].as_str().unwrap_or("unresolved");
                    let color=if status=="all_retained_configurations_radially_interfere"||status=="radial_interference_witness_found"{Color32::RED}
                        else if status=="conditional_radial_clearance_nonnegative"||status=="radial_pass_witness_found"{Color32::GREEN}else{Color32::YELLOW};
                    ui.colored_label(color,status.replace('_'," "));
                    ui.label(format!("Pass witness {} · interference witness {}",interval(&g["passing_witness_clearance_mm"]),interval(&g["interference_witness_clearance_mm"])));
                    ui.small("Radial-only ideal-cylinder model. Size acceptance is independent; no axial insertion result.");
                }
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
    if let Some(patterns)=content["pattern_traces"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Composite pattern / common zone pose");
        ui.small("One shared planar pose for all lower zones. Existence in this reviewed domain is not universal manufacturing-state compliance.");
        for t in patterns{
            let Some(gi)=t["group_index"].as_u64().and_then(|x|usize::try_from(x).ok())else{continue};
            let g=&e["axis_groups"][gi];
            ui.group(|ui|{
                ui.strong(t["id"].as_str().unwrap_or("Pattern"));
                let (label,color)=match g["status"].as_str().unwrap_or("unknown"){
                    "no_joint_configuration_in_reviewed_domain"=>("No joint configuration",Color32::RED),
                    "joint_configuration_witness_found"=>("Joint configuration witness found",Color32::GREEN),
                    "all_retained_configurations_conditionally_included"=>("All retained configurations conditionally included",Color32::GREEN),
                    "assembly_infeasible_in_linear_model"=>("Assembly mate model infeasible",Color32::RED),
                    _=>("Joint configuration unresolved",Color32::YELLOW),
                };
                ui.colored_label(color,label);
                ui.label(format!("Maximum joint excess: {} · excluded {} · included {} · unresolved {}",interval(&g["outer_max_excess_mm"]),g["excluded_boxes"],g["included_boxes"],g["unresolved_boxes"]));
                if let Some(w)=g["joint_pass_witness"].as_array(){
                    let pose:Vec<_>=t["gauge_column_indices"].as_array().into_iter().flatten().filter_map(|x|x.as_u64().and_then(|i|w.get(i as usize))).collect();
                    ui.label(format!("Shared witness [u mm, v mm, rotation rad]: {}",serde_json::json!(pose)));
                }
                if let (Some(upper),Some(lower))=(t["upper_axis_indices"].as_array(),t["lower_axis_indices"].as_array()){
                    for (a,b) in upper.iter().zip(lower){
                        let (Some(ai),Some(bi))=(a.as_u64(),b.as_u64())else{continue};
                        let q=&content["axis_positions"][ai as usize];let z=&e["axis_zones"][bi as usize];
                        ui.horizontal_wrapped(|ui|{
                            ui.label(format!("{} · lower diameter {} / base {} mm",q["id"],interval(&z["outer_diameter_mm"]),z["diameter_limit_mm"]));
                            if let Ok(key)=serde_json::from_value::<FaceKey>(q["target"].clone()){if ui.small_button("Select hole").clicked(){*selected=Some(key);navigate=true;}}
                        });
                    }
                }
            });
        }
    }
    if let Some(gauges)=content["multi_pin_traces"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Common multi-pin radial gauge");
        ui.small("One joint pin-plate pose; no axial insertion, plate obstruction or universal manufacturing pass claim.");
        for t in gauges{
            let Some(gi)=t["group_index"].as_u64()else{continue};let g=&e["axis_groups"][gi as usize];
            ui.group(|ui|{
                ui.strong(t["id"].as_str().unwrap_or("Multi-pin gauge"));
                let status=g["status"].as_str().unwrap_or("unresolved");
                let color=match status{"no_joint_configuration_in_reviewed_domain"|"assembly_infeasible_in_linear_model"=>Color32::RED,
                    "joint_configuration_witness_found"|"all_retained_configurations_conditionally_included"=>Color32::GREEN,_=>Color32::YELLOW};
                ui.colored_label(color,status.replace('_'," "));
                ui.label(format!("Joint maximum diametrical excess: {} · unresolved boxes {}",interval(&g["outer_max_excess_mm"]),g["unresolved_boxes"]));
                if let Some(w)=g["joint_pass_witness"].as_array(){
                    let pose:Vec<_>=t["gauge_column_indices"].as_array().into_iter().flatten().filter_map(|x|x.as_u64().and_then(|i|w.get(i as usize))).collect();
                    ui.label(format!("Shared gauge witness [u mm, v mm, rad]: {}",serde_json::json!(pose)));
                }
                if let (Some(orig),Some(pins))=(t["original_axis_indices"].as_array(),t["gauge_axis_indices"].as_array()){
                    for (a,b) in orig.iter().zip(pins){
                        let (Some(ai),Some(bi))=(a.as_u64(),b.as_u64())else{continue};
                        let q=&content["axis_positions"][ai as usize];let z=&e["axis_zones"][bi as usize]["gauge"];
                        ui.horizontal_wrapped(|ui|{
                            ui.label(format!("{} · pin {} mm · radial clearance {}",q["id"],z["gauge_diameter_mm"],interval(&z["outer_radial_clearance_mm"])));
                            if let Ok(key)=serde_json::from_value::<FaceKey>(q["target"].clone()){if ui.small_button("Select hole").clicked(){*selected=Some(key);navigate=true;}}
                        });
                    }
                }
            });
        }
    }
    if let Some(slabs)=e["slab_zones"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Planar orientation / form zones");
        ui.small("Floating zone width over all finite convex trim vertices; fixed-normal form is not minimum-zone flatness.");
        for (i,o) in slabs.iter().take(content["planar_slabs"].as_array().map_or(0,Vec::len)).enumerate(){
            let q=&content["planar_slabs"][i];let trace=&content["slab_traces"][i];
            ui.group(|ui|{
                ui.strong(format!("{} · {}",q["id"].as_str().unwrap_or("Planar slab"),q["zone"]["kind"].as_str().unwrap_or("unknown")));
                ui.label(format!("Outer width: {} · limit: {} mm",interval(&o["outer_width_mm"]),o["width_limit_mm"]));
                ui.label(format!("Largest witnessed width enclosure: {}",interval(&o["strongest_witness_width_mm"])));
                if o["witnessed_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Joint witness exceeds zone");}
                else if o["outer_bounds_within_limit"].as_bool()==Some(true){
                    ui.colored_label(Color32::GREEN,if e["feasible_midpoints"].as_u64().unwrap_or(0)>0||e["fully_feasible_boxes"].as_u64().unwrap_or(0)>0{"Envelope in zone"}else{"Conditional inclusion"});
                }else{ui.colored_label(Color32::YELLOW,"Zone verdict unresolved");}
                ui.horizontal(|ui|{
                    for (name,label) in [("target","Select target plane"),("reference","Select reference plane")]{
                        if let Ok(key)=serde_json::from_value::<FaceKey>(q[name].clone()){
                            if ui.button(label).clicked(){*selected=Some(key);navigate=true;}
                        }
                    }
                });
                ui.collapsing("Finite trim and witness",|ui|{
                    ui.label(format!("Nominal required width: {} mm",trace["nominal_required_width_mm"]));
                    ui.label(format!("Zone normal: {} · geometry error sum: {} mm (not included)",trace["zone_normal_world"],trace["geometry_error_sum_mm"]));
                    if let Some(idx)=o["governing_pair_index"].as_u64().and_then(|v|usize::try_from(v).ok()){
                        if let Some(pair)=trace["vertex_pairs"].get(idx){ui.label(format!("Governing native vertex indices (zero-based): {pair}"));}
                    }
                    if !o["strongest_witness"].is_null(){ui.small("Joint normalized vector and all vertex pair coefficients are included in the JSON report.");}
                });
            });
        }
    }
    if let Some(fields)=content["cylindrical_field_traces"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Cylindrical radial / derived-axis form fields");
        ui.small("Fixed nominal-axis zones of explicitly reviewed continuous interpolated fields, not minimum-zone or measured surface certification.");
        for t in fields{
            ui.group(|ui|{
                ui.strong(t["id"].as_str().unwrap_or("Cylindrical field"));
                ui.label(format!("Nominal radius {} mm · angular nodes {} · native axial fractions {}",t["nominal_radius_mm"],t["angle_count"],t["axial_fractions"]));
                let mut show_check=|label:&str,o:&Value,width_key:&str,limit_key:&str|{
                    ui.horizontal_wrapped(|ui|{
                        ui.label(format!("{label}: {} / {} mm",interval(&o[width_key]),o[limit_key]));
                        if o["witnessed_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Witness exceeds limit");}
                        else if o["outer_bounds_within_limit"].as_bool()==Some(true){ui.colored_label(Color32::GREEN,"Conditional inclusion");}
                        else{ui.colored_label(Color32::YELLOW,"Unresolved");}
                    });
                };
                if let Some(rings)=t["roundness_slab_indices"].as_array(){for (i,r) in rings.iter().enumerate(){
                    if let Some(j)=r.as_u64(){show_check(&format!("Roundness at station {i}"),&e["slab_zones"][j as usize],"outer_width_mm","width_limit_mm");}
                }}
                if let Some(j)=t["cylindricity_slab_index"].as_u64(){show_check("Cylindricity",&e["slab_zones"][j as usize],"outer_width_mm","width_limit_mm");}
                if let Some(segments)=t["straightness_axis_indices"].as_array(){for (i,r) in segments.iter().enumerate(){
                    if let Some(j)=r.as_u64(){show_check(&format!("Derived-axis straightness segment {i}"),&e["axis_zones"][j as usize],"outer_diameter_mm","diameter_limit_mm");}
                }}
                if let Ok(key)=serde_json::from_value::<FaceKey>(t["face"].clone()){if ui.small_button("Select cylindrical face").clicked(){*selected=Some(key);navigate=true;}}
            });
        }
    }
    if let Some(profiles)=content["profile_field_traces"].as_array().filter(|v|!v.is_empty()){
        ui.separator();ui.heading("Surface / line signed profile");
        ui.small("Corresponding normal envelope with interpolation remainder, not closest-point or actual manufactured surface certification.");
        for t in profiles{
            ui.group(|ui|{
                ui.strong(t["id"].as_str().unwrap_or("Profile field"));
                ui.label(format!("Node outer bounds: {} · limits: {}",interval(&t["outer_node_bounds_mm"]),interval(&t["limits_mm"])));
                if t["confirmed_interpolation_model"].as_bool()==Some(true){
                    ui.label(format!("Modeled interpolated profile outer bounds: {}",interval(&t["outer_profile_bounds_mm"])));
                }else{ui.colored_label(Color32::YELLOW,"Interpolation model not confirmed; node-only evidence.");}
                ui.label(format!("Angular interpolation remainder: {} mm · exported geometry error (separate): {} mm",t["interpolation_remainder_mm"],t["geometry_error_mm"]));
                if t["witnessed_node_violation"].as_bool()==Some(true){ui.colored_label(Color32::RED,"Joint witness violates a profile node");}
                else if t["confirmed_interpolation_model"].as_bool()==Some(true)&&t["outer_bounds_within_limits"].as_bool()==Some(true){ui.colored_label(Color32::GREEN,"Conditional inclusion of modeled profile");}
                else if t["node_outer_within_limits"].as_bool()==Some(true){ui.colored_label(Color32::YELLOW,"Node bounds included; whole-field verdict unresolved");}
                else{ui.colored_label(Color32::YELLOW,"Profile unresolved");}
                if let Ok(key)=serde_json::from_value::<FaceKey>(t["face"].clone()){if ui.small_button("Select profile face").clicked(){*selected=Some(key);navigate=true;}}
            });
        }
    }
    ui.small("Witnesses and bounds apply to the linear model only. Outer bounds beyond limits do not prove a violation; absence of a witness does not prove infeasibility.");
    navigate
}
