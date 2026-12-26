//! Finite scenario comparison. Vertical bars are unresolved pass bounds,
//! not confidence intervals. Selecting a point only changes the report row.
use eframe::egui::{self,Color32,Pos2,Stroke,Vec2};
use serde_json::Value;
fn scalar(v:&Value)->String{v.as_f64().map(|x|format!("{x:.6}")).unwrap_or_else(||"—".into())}
pub fn show(ui:&mut egui::Ui,report:&Value,selected:&mut usize){
    let Some(rows)=report["designs"].as_array()else{return};
    let points:Vec<_>=rows.iter().enumerate().filter_map(|(i,r)|{
        let c=r["cost_per_attempt"].as_f64()?;
        let lo=r["pass_fraction_bounds"][0].as_f64()?;
        let hi=r["pass_fraction_bounds"][1].as_f64()?;
        (c.is_finite()&&lo.is_finite()&&hi.is_finite()).then_some((i,c,lo,hi,r))
    }).collect();
    if points.is_empty(){return}
    let currency=report["currency"].as_str().unwrap_or("cost units");
    ui.heading("Nonlinear process option trade-offs");
    ui.label(format!("{} designs · {} paired records · baseline #{}",rows.len(),report["process"]["records"],report["baseline_design_id"]));
    ui.small("Pareto: lower attempt cost and higher verified-pass lower bound; vertical extent is unresolved outcome range, not sampling confidence.");
    if let Some(i)=report["recommended_design_id"].as_u64(){
        if ui.button(format!("Inspect recommended design #{i}")).clicked(){*selected=i as usize;}
    }else{ui.colored_label(Color32::YELLOW,"No qualifying finite-cost design meets the conservative target.");}
    let min=points.iter().map(|x|x.1).fold(f64::INFINITY,f64::min);
    let max=points.iter().map(|x|x.1).fold(f64::NEG_INFINITY,f64::max);
    let span=(max-min).max(1e-9);
    let (response,painter)=ui.allocate_painter(Vec2::new(ui.available_width().max(220.),230.),egui::Sense::click());
    let rect=response.rect.shrink2(Vec2::new(34.,18.));
    let project=|x:f64,y:f64|Pos2::new(rect.left()+((x-min)/span).clamp(0.,1.) as f32*rect.width(),
        rect.bottom()-y.clamp(0.,1.) as f32*rect.height());
    painter.line_segment([rect.left_top(),rect.left_bottom()],Stroke::new(1.,Color32::GRAY));
    painter.line_segment([rect.left_bottom(),rect.right_bottom()],Stroke::new(1.,Color32::GRAY));
    for f in [0.,0.25,0.5,0.75,1.]{
        let at=project(min,f);
        painter.line_segment([at,Pos2::new(rect.right(),at.y)],Stroke::new(0.5,Color32::DARK_GRAY));
        painter.text(at-Vec2::new(4.,0.),egui::Align2::RIGHT_CENTER,format!("{:.0}%",100.*f),egui::FontId::proportional(10.),ui.visuals().text_color());
    }
    if let Some(target)=report["minimum_verified_pass_fraction"].as_f64(){
        let at=project(min,target);
        painter.line_segment([at,Pos2::new(rect.right(),at.y)],Stroke::new(1.5,Color32::YELLOW));
    }
    let mut nearest=None::<(f32,usize)>;
    for (i,c,lo,hi,r) in points{
        let a=project(c,lo);let b=project(c,hi);
        let color=if r["conservative_pareto"].as_bool()==Some(true){Color32::LIGHT_GREEN}else{Color32::from_rgb(106,144,194)};
        painter.line_segment([a,b],Stroke::new(1.5,color));
        painter.circle_filled(a,if i==*selected{6.}else{4.},color);
        if i==*selected||r["is_baseline"].as_bool()==Some(true){painter.circle_stroke(a,8.,Stroke::new(1.5,if i==*selected{Color32::YELLOW}else{Color32::WHITE}));}
        if response.clicked(){if let Some(pos)=response.interact_pointer_pos(){
            let d=pos.distance(a).min(pos.distance(b));
            if d<=14.&&nearest.as_ref().is_none_or(|(old,_)|d<*old){nearest=Some((d,i));}
        }}
    }
    if let Some((_,i))=nearest{*selected=i;}
    ui.small(format!("Attempt cost ({currency}): {min:.4}–{max:.4} · green: conservative Pareto · yellow horizontal line: required pass fraction"));
}
pub fn design(ui:&mut egui::Ui,report:&Value,item:&Value){
    if item.get("design_id").is_none(){return}
    ui.heading(format!("Design #{}",item["design_id"]));
    ui.label(format!("Attempt cost: {} {} · cost per accepted unit bounds: {}",scalar(&item["cost_per_attempt"]),
        report["currency"].as_str().unwrap_or(""),item["cost_per_accepted_unit_bounds"]));
    ui.label(format!("Pass fraction bounds: {} · unknown: {}",item["pass_fraction_bounds"],item["unknown"]));
    ui.label(format!("Paired baseline change: {} · known improvements {} · known degradations {}",
        item["paired_against_baseline"]["pass_fraction_delta_bounds"],item["paired_against_baseline"]["known_improvements"],item["paired_against_baseline"]["known_degradations"]));
    ui.small("Review all process assumptions and costs before adopting. No CAD tolerance or process specification is changed automatically.");
    if let Some(choices)=item["choices"].as_array(){
        egui::Grid::new("optimization_option_choices").striped(true).show(ui,|ui|{
            for label in ["Variable","Process / grade","Manufacturing interval","Scale","Cost"]{ui.strong(label);}ui.end_row();
            for c in choices{
                let o=&c["option"];
                ui.label(format!("{} {}",c["variable_id"],c["unit"]));
                ui.label(format!("{} / {}",o["process"],o["grade"]));
                ui.label(o["manufacturing_interval"].to_string());ui.label(scalar(&o["relative_scale"]));ui.label(scalar(&o["cost_per_attempt"]));ui.end_row();
            }
        });
    }
    ui.collapsing("Workflow outcome counts",|ui|{
        for k in ["manufacturing_interval_miss_records","manufacturing_screen_rejects","functional_rejects","radial_size_rejects","out_of_domain","nonphysical_size_unknown","local_pose_unverified","evaluation_error"]{
            ui.label(format!("{k}: {}",item[k]));
        }
    });
}
