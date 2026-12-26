//! Report-driven visualization. Never synthesize probability distributions.
use eframe::egui::{self,Color32,Pos2,Stroke,Vec2};
use serde_json::Value;
fn n(v:&Value,k:&str)->Option<f64>{v[k].as_f64().filter(|x|x.is_finite())}
pub fn show(ui:&mut egui::Ui,item:&Value,report:&Value){
    let interval=n(item,"worst_min_mm").zip(n(item,"worst_max_mm"))
        .or_else(||item["worst_radial_interval_mm"].as_array().filter(|a|a.len()==2).and_then(|a|Some((a[0].as_f64()?,a[1].as_f64()?))));
    if let Some((lo,hi))=interval.filter(|(a,b)|a.is_finite()&&b.is_finite()&&a<=b){
        let limits=item["acceptance_limits_mm"].as_array().or_else(||item["radial_limits_mm"].as_array()).filter(|a|a.len()==2)
            .and_then(|a|Some((a[0].as_f64()?,a[1].as_f64()?))).filter(|(a,b)|a.is_finite()&&b.is_finite()&&a<=b);
        let nominal=n(item,"nominal_mm").or_else(||n(item,"nominal_radial_clearance_mm"));
        let min=limits.map(|l|l.0.min(lo)).unwrap_or(lo).min(nominal.unwrap_or(lo));
        let max=limits.map(|l|l.1.max(hi)).unwrap_or(hi).max(nominal.unwrap_or(hi));
        ui.heading("Worst-case interval");
        let (r,_)=ui.allocate_exact_size(Vec2::new(ui.available_width().max(180.),70.),egui::Sense::hover());
        let x=|v:f64|r.left()+16.+((v-min)/(max-min).max(1e-12)) as f32*(r.width()-32.);
        let painter=ui.painter();let y=r.center().y;
        if let Some((l,h))=limits{painter.line_segment([Pos2::new(x(l),y),Pos2::new(x(h),y)],Stroke::new(16.,Color32::from_rgb(49,94,75)));}
        let color=if limits.is_some_and(|(l,h)|lo<l||hi>h){Color32::from_rgb(225,113,100)}else{Color32::from_rgb(111,175,228)};
        painter.line_segment([Pos2::new(x(lo),y),Pos2::new(x(hi),y)],Stroke::new(7.,color));
        for v in [lo,hi]{painter.line_segment([Pos2::new(x(v),y-10.),Pos2::new(x(v),y+10.)],Stroke::new(1.5,color));}
        if let Some(v)=nominal{painter.line_segment([Pos2::new(x(v),y-13.),Pos2::new(x(v),y+13.)],Stroke::new(2.,Color32::WHITE));}
        ui.label(format!("Calculated [{lo:.6}, {hi:.6}] mm"));
        if let Some((l,h))=limits{ui.label(format!("Acceptance [{l:.6}, {h:.6}] mm"));}
    }
    if let Some(edges)=item["edges"].as_array().or_else(||item["approval_template"]["edges"].as_array()){
        let widths:Option<Vec<f64>>=edges.iter().map(|e|{
            let a=n(e,"lower_deviation_mm")?;let b=n(e,"upper_deviation_mm")?;(b>=a).then_some(b-a)
        }).collect();
        if let Some(widths)=widths.filter(|w|w.iter().all(|x|x.is_finite())){
            let total:f64=widths.iter().sum();
            if total.is_finite()&&total>0.{
                ui.heading("Interval width share (not statistical variance)");
                for (i,w) in widths.into_iter().take(128).enumerate(){ui.add(egui::ProgressBar::new((w/total) as f32).text(format!("Edge {} · {:.1}%",i+1,100.*w/total)));}
            }
        }
    }
    if let Some(c)=report["analysis"]["constraints"].as_array(){
        let max=c.iter().filter_map(|v|n(v,"worst_margin_mm")).map(f64::abs).fold(0.0_f64,f64::max);
        ui.heading("Functional margin");
        for v in c.iter().take(64){if let Some(m)=n(v,"worst_margin_mm"){
            let color=if m<0.{Color32::LIGHT_RED}else{Color32::LIGHT_GREEN};
            ui.colored_label(color,format!("{}  {m:+.6} mm",v["id"].as_str().unwrap_or("Constraint")));
            ui.add(egui::ProgressBar::new((m.abs()/max.max(1e-12)) as f32).fill(color));
        }}
    }
    let quality=&report["analysis"]["quality"];
    if let (Some(total),Some(ok),Some(bad),Some(unknown))=(quality["records"].as_u64(),quality["accepted_in_box"].as_u64(),quality["rejected_in_box"].as_u64(),quality["out_of_box"].as_u64()){
        if total>0&&ok.checked_add(bad).and_then(|x|x.checked_add(unknown))==Some(total){
            ui.heading("Joint process scenario");
            for (label,count,color) in [("Accepted",ok,Color32::LIGHT_GREEN),("Rejected",bad,Color32::LIGHT_RED),("Outside model / unknown",unknown,Color32::YELLOW)]{
                ui.add(egui::ProgressBar::new(count as f32/total as f32).fill(color).text(format!("{label}: {count}/{total}")));
            }
            ui.small("Scenario records only · unknown samples are not classified.");
        }
    }
}
