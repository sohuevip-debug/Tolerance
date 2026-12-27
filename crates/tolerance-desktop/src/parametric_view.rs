//! Reviewed parametric knowledge, datum targets and signed contribution UI.
//! All displayed values come from stamped analysis JSON, not geometry guesses.
use eframe::egui::{self,Color32};
use serde_json::Value;
use std::collections::BTreeMap;
use tolerance_drafton_bridge::exchange::FaceKey;
use tolerance_workbench::{Geometry,Job};
fn text(v:&Value)->String{v.as_str().map(str::to_owned).unwrap_or_else(||if v.is_null(){"—".into()}else{v.to_string()})}
fn key(v:&Value)->Option<FaceKey>{serde_json::from_value(v.clone()).ok()}
pub fn face_map(item:&Value,g:&Geometry)->BTreeMap<FaceKey,f64>{
    let mut map=BTreeMap::new();
    if let Some(faces)=item["face_indicators"].as_array(){for f in faces.iter().take(4096){
        let Some(k)=key(&f["face"])else{continue};let Some(id)=f["occt_tshape_id"].as_u64()else{continue};
        let Some(x)=f["dominant_signed_share"].as_f64().filter(|v|v.is_finite())else{continue};
        if g.parametric_patches.iter().any(|p|p.key==k&&p.occt_tshape_id==id){map.insert(k,x);}
    }}map
}
pub fn show(ui:&mut egui::Ui,job:Job,report:&Value,item:&Value,selected:&mut Option<FaceKey>)->bool{
    let mut show_geometry=false;
    match job{
        Job::ParametricKnowledge=>{
            ui.heading("Reviewed knowledge suggestion");
            ui.label(format!("Catalog {} · revision {}",text(&report["catalog_id"]),text(&report["catalog_revision"])));
            ui.label(format!("{} · nominal {} {}",text(&item["id"]),text(&item["nominal_lookup_size"]),text(&item["characteristic_unit"])));
            ui.colored_label(Color32::YELLOW,"Suggestion only; standard edition, applicability and design intent require review.");
            for (label,key) in [("Tolerance source","standard_rule"),("Process observations","process_rule")]{
                if let Some(rule)=item.get(key).filter(|r|!r.is_null()){
                    ui.collapsing(label,|ui|{
                        for k in ["id","specification","sample_count","mean_signed_offset","sample_sigma","observed_signed_offset_range","cost_per_feature","cost_unit"]{
                            if let Some(v)=rule.get(k){ui.label(format!("{k}: {}",text(v)));}
                        }
                        for k in ["document","edition","clause_or_table","evidence"]{
                            if let Some(v)=rule["source"].get(k){ui.label(format!("{k}: {}",text(v)));}
                        }
                    });
                }
            }
            ui.label(format!("Suggested size limits: {}",text(&item["suggested_absolute_size_limits"])));
            ui.label(format!("Observed process range inside deviation: {}",text(&item["observed_process_range_inside_suggested_deviation"])));
        }
        Job::ParametricDatumTargets=>{
            ui.heading("Unconfirmed 3-2-1 datum target hypotheses");
            ui.label(format!("Geometry checks: {} · search truncated: {}",text(&report["geometry_checks"]),text(&report["hypothesis_search_truncated"])));
            if item.get("primary_targets").is_some(){
                ui.label(format!("{} · row ranks {}/{}/{}",text(&item["id"]),text(&item["primary_row_rank"]),
                    text(&item["primary_secondary_row_rank"]),text(&item["total_row_rank"])));
                for (label,k) in [("Primary target points","primary_targets"),("Secondary target points","secondary_targets")]{
                    if let Some(list)=item[k].as_array(){ui.group(|ui|{ui.label(label);for t in list{
                        if let Some(f)=key(&t["face"]){if ui.selectable_label(selected.as_ref()==Some(&f),format!("{} #{} · UV {}",f.occurrence_key,f.topology_id,text(&t["uv"]))).clicked(){*selected=Some(f);show_geometry=true;}}
                    }});}
                }
                if let Some(f)=key(&item["tertiary_target"]["face"]){
                    if ui.selectable_label(selected.as_ref()==Some(&f),format!("Tertiary · {} #{}",f.occurrence_key,f.topology_id)).clicked(){*selected=Some(f);show_geometry=true;}
                }
            }
            if let Some(list)=report["feature_hypotheses"].as_array(){ui.collapsing("Feature tolerance hypotheses",|ui|{
                for f in list.iter().take(128){if let Some(k)=key(&f["face"]){
                    if ui.selectable_label(selected.as_ref()==Some(&k),format!("{} #{} · {}",k.occurrence_key,k.topology_id,text(&f["categories"]))).clicked(){*selected=Some(k);show_geometry=true;}
                }}
            });}
            ui.small("Point-normal rank only; neither a standards-compliant datum frame nor an approved tolerance.");
        }
        Job::ParametricContribution=>{
            ui.heading(format!("Signed contribution · {}",text(&item["measurement_id"])));
            ui.label(format!("In-box records {} · outside {}",text(&report["in_box_records"]),text(&report["outside_records"])));
            ui.label(format!("Linearized σ: {} mm",text(&item["linearized_sigma_mm"])));
            ui.label(text(&item["status"]));
            if let Some(list)=item["contributions"].as_array(){
                let mut sorted:Vec<_>=list.iter().take(128).collect();
                sorted.sort_by(|a,b|b["signed_share"].as_f64().unwrap_or(0.0).abs().total_cmp(&a["signed_share"].as_f64().unwrap_or(0.0).abs()));
                let max=sorted.iter().filter_map(|v|v["signed_share"].as_f64().filter(|v|v.is_finite())).map(f64::abs).fold(0.0_f64,f64::max);
                for v in sorted{
                    let name=text(&v["variable_id"]);let slope=text(&v["slope_mm_per_unit"]);
                    if let Some(x)=v["signed_share"].as_f64().filter(|x|x.is_finite()){
                        let color=if x<0.0{Color32::from_rgb(80,160,235)}else{Color32::from_rgb(240,130,80)};
                        ui.add(egui::ProgressBar::new((x.abs()/max.max(1e-15)) as f32).fill(color)
                            .text(format!("{name}: {:+.2}% · slope {slope}",x*100.0)));
                    }else{ui.label(format!("{name}: unavailable · {}",text(&v["slope_status"])));}
                    if let Some(faces)=v["associated_faces"].as_array(){ui.horizontal_wrapped(|ui|{
                        for f in faces.iter().take(32){if let Some(k)=key(&f["face"]){
                            if ui.small_button(format!("{} #{}",k.occurrence_key,k.topology_id)).clicked(){*selected=Some(k);show_geometry=true;}
                        }}
                    });}
                }
            }
            ui.small("Signed local variance shares may be negative or exceed 100%. Shared-variable face colors are nonadditive indicators, not displacement.");
            if item["face_indicators"].as_array().is_some_and(|a|a.iter().any(|f|f["dominant_signed_share"].as_f64().is_some()))&&
                ui.button("Show linked-face contribution map").clicked(){show_geometry=true;}
        }
        _=>{}
    }show_geometry
}
