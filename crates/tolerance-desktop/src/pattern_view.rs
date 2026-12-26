//! Transverse nominal pattern plot and reviewed endpoint residual display.
use eframe::egui::{self,Color32,Pos2,Stroke,Vec2};
use serde_json::Value;
use tolerance_drafton_bridge::exchange::FaceKey;
type P=[f64;2];
fn pair(v:&Value)->Option<P>{let a=v.as_array()?;let p=[a.first()?.as_f64()?,a.get(1)?.as_f64()?];p.iter().all(|x|x.is_finite()).then_some(p)}
fn scalar(v:&Value)->String{v.as_f64().map(|v|format!("{v:.6}")).unwrap_or_else(||"—".into())}
pub fn show(ui:&mut egui::Ui,item:&Value,selected:&mut Option<FaceKey>)->bool{
    let Some(members)=item["members"].as_array()else{return false};
    let reviewed=item.get("common_translation_mm").is_some();
    ui.heading(if reviewed{"Reviewed pattern position"}else{"Nominal hole group"});
    if reviewed{
        ui.label(format!("Fixed tier: {} · Common pose tier: {}",item["fixed_status"],item["floating_status"]));
        ui.label(format!("Common translation (mm): {} · Radial excess at witness: {} mm",item["common_translation_mm"],scalar(&item["floating_maximum_radial_excess_at_witness_mm"])));
        if let Some(r)=item.get("shared_rotation").filter(|v|!v.is_null()){
            ui.label(format!("Common rotation: {} rad · angular evaluations {} · estimated gap {} mm",scalar(&r["angle_rad"]),r["angle_evaluations"],scalar(&r["estimated_objective_gap_mm"])));
            if r["gap_reached"].as_bool()!=Some(true){ui.colored_label(Color32::YELLOW,"Requested global search gap not reached; unresolved remains under review.");}
        }
        ui.small("Observed line segments only; least-excess common-pose numerical estimate, not a complete composite-position inspection.");
    }else{
        ui.label(format!("{} · {} members",item["classification"]["kind"],members.len()));
        ui.small("Nominal pattern hypothesis. Engineering pattern intent, datum, and tolerances remain unconfirmed.");
    }
    let rows:Vec<_>=members.iter().filter_map(|m|{
        let center=pair(&m[if reviewed{"nominal_center_mm"}else{"center_in_pattern_plane_mm"}])?;
        let key:FaceKey=serde_json::from_value(m["face"].clone()).ok()?;
        Some((m,center,key))
    }).collect();
    if rows.is_empty(){return false}
    let mut lo=[f64::INFINITY;2];let mut hi=[f64::NEG_INFINITY;2];let mut max_r=0.0_f64;
    let mut max_residual=0.0_f64;
    for (m,p,_) in &rows{
        let r=m["nominal_diameter_mm"].as_f64().unwrap_or(0.)/2.;
        if r.is_finite(){max_r=max_r.max(r)}
        for j in 0..2{lo[j]=lo[j].min(p[j]);hi[j]=hi[j].max(p[j]);}
        if reviewed{for key in ["fixed_endpoint_residuals_mm","floating_endpoint_residuals_mm"]{
            if let Some(a)=m[key].as_array(){for v in a{if let Some(p)=pair(v){max_residual=max_residual.max(p[0].hypot(p[1]));}}}
        }}
    }
    let span=(hi[0]-lo[0]).max(hi[1]-lo[1]).max(2.*max_r).max(1e-6);
    let padding=(span*0.12).max(max_r);
    let span=span+2.*padding;
    let amp=if max_residual>0.{(span*0.12/max_residual).clamp(1.,1e6)}else{1.};
    let width=ui.available_width().clamp(180.,600.);
    let (response,painter)=ui.allocate_painter(Vec2::new(width,250.),egui::Sense::click());
    let rect=response.rect;let factor=(rect.width().min(rect.height()) as f64-32.).max(1.)/span;
    let center=[lo[0]/2.+hi[0]/2.,lo[1]/2.+hi[1]/2.];
    let project=|p:P|Pos2::new(rect.center().x+((p[0]-center[0])*factor) as f32,rect.center().y-((p[1]-center[1])*factor) as f32);
    let mut picked=false;
    let mut nearest=None::<(f32,FaceKey)>;
    for (i,(m,p,key)) in rows.iter().enumerate(){
        let at=project(*p);
        let chosen=selected.as_ref()==Some(key);
        let radius=if reviewed{5.}else{((m["nominal_diameter_mm"].as_f64().unwrap_or(0.)/2.*factor) as f32).max(4.)};
        painter.circle_stroke(at,radius,Stroke::new(if chosen{2.5}else{1.2},if chosen{Color32::YELLOW}else{Color32::LIGHT_BLUE}));
        painter.circle_filled(at,2.,Color32::LIGHT_BLUE);
        painter.text(at+Vec2::new(5.,-6.),egui::Align2::LEFT_BOTTOM,format!("{}",i+1),egui::FontId::monospace(11.),ui.visuals().text_color());
        if let Some(pos)=response.interact_pointer_pos(){let dist=at.distance(pos);if dist<=radius.max(12.)&&nearest.as_ref().is_none_or(|(d,_)|dist<*d){nearest=Some((dist,key.clone()));}}
        if reviewed{for (name,color) in [("fixed_endpoint_residuals_mm",Color32::LIGHT_RED),("floating_endpoint_residuals_mm",Color32::LIGHT_GREEN)]{
            if let Some(a)=m[name].as_array(){for point in a{if let Some(v)=pair(point){
                let end=project([p[0]+v[0]*amp,p[1]+v[1]*amp]);
                painter.line_segment([at,end],Stroke::new(1.6,color));painter.circle_filled(end,2.,color);
            }}}
        }}
    }
    if response.clicked(){if let Some((_,key))=nearest{*selected=Some(key);picked=true}}
    if reviewed{ui.small(format!("Residual vectors ×{amp:.1} (red: fixed, green: common-shift). Nominal center markers are not tolerance zone circles."));}
    else{ui.small("Circle outlines show nominal diameters, not tolerance zones.");}
    egui::Grid::new("pattern_members").striped(true).show(ui,|ui|{
        ui.strong("Member");ui.strong("Nominal center (mm)");
        if reviewed{ui.strong("Fixed / floating diameter (mm)");}else{ui.strong("Diameter (mm)");}ui.end_row();
        for (i,(m,p,key)) in rows.iter().enumerate(){
            if ui.selectable_label(selected.as_ref()==Some(key),format!("{} · #{}",i+1,key.topology_id)).clicked(){*selected=Some(key.clone());picked=true}
            ui.label(format!("{:.4}, {:.4}",p[0],p[1]));
            if reviewed{ui.label(format!("{} / {}",scalar(&m["fixed_zone_diameter_mm"]),scalar(&m["floating_zone_diameter_mm"])));}
            else{ui.label(scalar(&m["nominal_diameter_mm"]));}ui.end_row();
        }
    });
    picked
}
