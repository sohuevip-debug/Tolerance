//! Native solid-common evidence. Selection identifies whole occurrences,
//! not Boolean intersection faces or contact points.
use eframe::egui::{self,Color32};
use tolerance_workbench::NativeCheck;
pub fn show(ui:&mut egui::Ui,c:&NativeCheck,index:&mut usize,only_findings:&mut bool)->Option<[String;2]>{
    let s=&c.summary;
    ui.heading("Native OCCT interference evidence");
    ui.label(c.scope.label());
    ui.label(format!("Status: {}",s.status));
    if s.above_threshold_pairs>0{ui.colored_label(Color32::LIGHT_RED,format!("{} pairs above threshold",s.above_threshold_pairs));}
    if !s.complete_eligible_pair_coverage{ui.colored_label(Color32::YELLOW,"Incomplete coverage: no assembly-wide clearance conclusion.");}
    else if s.above_threshold_pairs==0{ui.label("No common solid volume above threshold among eligible checked pairs.");}
    ui.horizontal_wrapped(|ui|{
        ui.label(format!("Eligible pairs: {}",s.eligible_pairs));
        ui.label(format!("Evaluated: {}",s.evaluated_pairs));
        ui.label(format!("Unexamined: {}",s.unexamined_pairs));
        ui.label(format!("Failed: {}",s.failed_pairs));
    });
    ui.label(format!("Usable solid instances: {} · posed: {} · skipped: {} · uncovered display models: {}",s.eligible_occurrences,s.posed_occurrences,s.skipped_occurrences,s.uncovered_viewport_models));
    ui.label(format!("Threshold: {} mm³ · max observed common volume: {}",c.request["volume_threshold_mm3"],s.max_common_volume_mm3.map(|x|format!("{x:.8} mm³")).unwrap_or_else(||"—".into())));
    ui.small("Solid-common volume only. Unposed occurrences use nominal placement. Representative process pose does not include local manufactured face offsets.");
    ui.collapsing("Source provenance",|ui|{
        ui.label(c.origin.source_step.path.display().to_string());
        ui.monospace(&c.origin.source_step.sha256);
        ui.label(c.origin.drafton_executable.path.display().to_string());
        ui.monospace(&c.origin.drafton_executable.sha256);
        if let Some(h)=&c.analysis_sha256{ui.label("Bound analysis envelope SHA-256");ui.monospace(h);}
    });
    if let Some(skipped)=c.native_report["skipped_occurrences"].as_array(){if !skipped.is_empty(){
        ui.collapsing(format!("Skipped solids ({})",skipped.len()),|ui|{
            for item in skipped.iter().take(128){ui.label(format!("{}: {}",item["occurrence_key"],item["reason"]));}
            if skipped.len()>128{ui.small("Display capped; full native evidence in export.");}
        });
    }}
    ui.checkbox(only_findings,"Show above-threshold and failed pairs only");
    let Some(rows)=c.native_report["pairs"].as_array()else{return None};
    let filtered:Vec<_>=rows.iter().filter(|r|!*only_findings||matches!(r["status"].as_str(),Some("interference_above_threshold"|"not_evaluated"))).collect();
    if filtered.is_empty(){ui.label("No pairs in selected filter.");return None}
    *index=(*index).min(filtered.len()-1);
    ui.horizontal(|ui|{ui.label(format!("Pair / {}",filtered.len()));ui.add(egui::DragValue::new(index).range(0..=filtered.len()-1));});
    let item=filtered[*index];
    ui.label(format!("A: {}",item["a"]));ui.label(format!("B: {}",item["b"]));
    ui.label(format!("Status: {}",item["status"]));
    if let Some(v)=item["common_volume_mm3"].as_f64(){ui.label(format!("Common volume: {v:.8} mm³ · common solids: {}",item["common_solid_count"]));}
    if let Some(e)=item["error"].as_str(){ui.colored_label(Color32::YELLOW,e);}
    if ui.button("Highlight both occurrences").clicked(){
        return Some([item["a"].as_str()?.to_owned(),item["b"].as_str()?.to_owned()])
    }None
}
