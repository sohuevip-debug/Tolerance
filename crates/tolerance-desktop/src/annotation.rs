//! Screen-space presentation of exact nominal dimension witnesses.
//! The measurement is supplied by B-Rep; projected length is only display.
use eframe::egui::{self,Color32,Pos2,Rect,Stroke,Vec2};
use tolerance_workbench::Annotation;
pub fn draw(p:&egui::Painter,rect:Rect,a:&Annotation,map:impl Fn([f64;3])->Pos2){
    let x=map(a.point_a_mm);let y=map(a.point_b_mm);
    if [x.x,x.y,y.x,y.y].iter().any(|v|!v.is_finite()){return}
    let p=p.with_clip_rect(rect);let c=Color32::from_rgb(255,195,90);let stroke=Stroke::new(1.5,c);
    let delta=y-x;let length=delta.length();
    let label=format!("{:+.5} mm{}",a.nominal_mm,if a.support_only{" · support only"}else{" · nominal"});
    if length<4.{
        p.circle_stroke(x,5.,stroke);p.text(x+Vec2::new(12.,-12.),egui::Align2::LEFT_BOTTOM,label,egui::FontId::proportional(14.),c);return
    }
    let u=delta/length;let v=Vec2::new(-u.y,u.x);let off=v*22.;
    let s=x+off;let e=y+off;
    p.line_segment([x,s+v*5.],stroke);p.line_segment([y,e+v*5.],stroke);p.line_segment([s,e],stroke);
    let tip=8.0f32.min(length/3.);
    for (at,dir) in [(s,u),(e,-u)]{
        p.line_segment([at,at+dir*tip+v*4.],stroke);p.line_segment([at,at+dir*tip-v*4.],stroke);
    }
    p.text(s+(e-s)*0.5+v*8.,egui::Align2::CENTER_CENTER,label,egui::FontId::proportional(14.),c);
}

/// Actual native witnesses and dimension projection are deliberately distinct.
pub struct ParametricAnnotation{pub a:[f64;3],pub b:[f64;3],pub start:[f64;3],pub end:[f64;3],pub value:f64}
pub fn draw_parametric(p:&egui::Painter,rect:Rect,a:&ParametricAnnotation,map:impl Fn([f64;3])->Pos2){
    draw_parametric_labeled(p,rect,a,"nominal",map)
}
pub fn draw_parametric_labeled(p:&egui::Painter,rect:Rect,a:&ParametricAnnotation,phase:&str,map:impl Fn([f64;3])->Pos2){
    let [wa,wb,x,y]=[a.a,a.b,a.start,a.end].map(map);
    if [wa,wb,x,y].iter().any(|q|!q.x.is_finite()||!q.y.is_finite()){return}
    let p=p.with_clip_rect(rect);
    let gold=Color32::from_rgb(255,195,90);let teal=Color32::from_rgb(90,220,195);
    let stroke=Stroke::new(1.5,gold);let witness=Stroke::new(1.0,teal);
    p.circle_stroke(wa,4.,witness);p.circle_stroke(wb,4.,witness);
    p.line_segment([wb,y],witness);
    let d=y-x;let len=d.length();
    let label=format!("{:+.5} mm · {}",a.value,phase);
    if len<4.{
        p.circle_stroke(x,6.,stroke);
        p.text(x+Vec2::new(12.,-12.),egui::Align2::LEFT_BOTTOM,label,egui::FontId::proportional(14.),gold);return
    }
    let u=d/len;let v=Vec2::new(-u.y,u.x);let s=x+v*22.;let e=y+v*22.;
    p.line_segment([x,s+v*5.],stroke);p.line_segment([y,e+v*5.],stroke);p.line_segment([s,e],stroke);
    let tip=8.0_f32.min(len/3.);
    for (at,dir) in [(s,u),(e,-u)]{
        p.line_segment([at,at+dir*tip+v*4.],stroke);p.line_segment([at,at+dir*tip-v*4.],stroke);
    }
    p.text(s+(e-s)*0.5+v*8.,egui::Align2::CENTER_CENTER,label,egui::FontId::proportional(14.),gold);
}
