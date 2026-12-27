//! Structured axial / radial approval editor. Retains original engine schema:
//! no default confirmation, source or functional limit is added on load.
use eframe::egui::{self,Color32};
use serde_json::{json,Value};
use tolerance_drafton_bridge::exchange::FaceKey;
fn key(v:&Value)->Option<FaceKey>{serde_json::from_value(v.clone()).ok()}
pub(crate) fn face(ui:&mut egui::Ui,v:&Value,selection:&mut Option<FaceKey>){
    if let Some(k)=key(v){
        if ui.selectable_label(selection.as_ref()==Some(&k),format!("{} #{}",k.occurrence_key,k.topology_id)).clicked(){*selection=Some(k)}
    }else{ui.label("Unbound face");}
}
pub(crate) fn text(ui:&mut egui::Ui,v:&mut Value)->bool{
    let mut s=v.as_str().unwrap_or_default().to_owned();
    if ui.text_edit_singleline(&mut s).changed(){*v=json!(s);true}else{false}
}
pub(crate) fn checked(ui:&mut egui::Ui,v:&mut Value)->bool{
    let mut b=v.as_bool().unwrap_or(false);
    if ui.checkbox(&mut b,"").changed(){*v=json!(b);true}else{false}
}
pub(crate) fn number(ui:&mut egui::Ui,v:&mut Value)->bool{
    if let Some(mut x)=v.as_f64(){
        let mut changed=false;
        ui.horizontal(|ui|{
            if ui.add(egui::DragValue::new(&mut x).speed(0.001).fixed_decimals(6)).changed()&&x.is_finite(){*v=json!(x);changed=true}
            if ui.small_button("×").on_hover_text("Clear unresolved value").clicked(){*v=Value::Null;changed=true}
        });changed
    }else{
        // Missing remains null until an explicit finite number is entered.
        let id=ui.next_auto_id().with("explicit_number");
        let mut entered=ui.data_mut(|d|d.get_temp::<String>(id)).unwrap_or_default();
        let mut commit=false;
        ui.horizontal(|ui|{
            ui.add(egui::TextEdit::singleline(&mut entered).desired_width(76.).hint_text("Missing"));
            let next=entered.trim().parse::<f64>().ok().filter(|x|x.is_finite());
            if ui.add_enabled(next.is_some(),egui::Button::new("Apply")).clicked(){
                if let Some(x)=next{*v=json!(x);entered.clear();commit=true;}
            }
        });
        if commit{ui.data_mut(|d|d.remove::<String>(id));}
        else{ui.data_mut(|d|d.insert_temp(id,entered));}
        commit
    }
}
pub(crate) fn limits(ui:&mut egui::Ui,v:&mut Value)->bool{
    if v.as_array().map_or(true,|a|a.len()!=2){
        if ui.button("Enter functional limits").clicked(){*v=json!([null,null]);return true}
        return false
    }
    let a=v.as_array_mut().unwrap();let mut changed=false;
    ui.horizontal(|ui|{ui.label("Lower");changed|=number(ui,&mut a[0]);ui.label("Upper");changed|=number(ui,&mut a[1]);});changed
}
fn source(ui:&mut egui::Ui,o:&mut Value)->bool{
    let mut changed=false;
    let catalog=o["kind"].as_str()==Some("catalog");
    if catalog{
        ui.label(format!("Catalog: {}",o["rule_id"].as_str().unwrap_or("?")));
        ui.label(o["source"].as_str().unwrap_or(""));
        if ui.small_button("Use manual source").clicked(){*o=json!({"kind":"manual","source":""});changed=true}
    }else{
        if !o.is_object(){return false}
        changed|=text(ui,&mut o["source"]);
    }changed
}
/// Render the selected report path as ordered face nodes. Nominal labels are
/// read-only because the engine recomputes them from B-Rep, not UI geometry.
pub fn chain(ui:&mut egui::Ui,item:&Value,selection:&mut Option<FaceKey>){
    let edges=item["approval_template"]["edges"].as_array().or_else(||item["edges"].as_array());
    let Some(edges)=edges.filter(|e|!e.is_empty())else{return};
    ui.heading("Dimension chain");
    egui::ScrollArea::horizontal().show(ui,|ui|{ui.horizontal(|ui|{
        face(ui,&edges[0]["from"],selection);
        for e in edges.iter().take(128){
            let v=e["nominal_mm"].as_f64();
            ui.label(v.map(|x|format!("— {x:+.4} mm →")).unwrap_or_else(||"→".into()));
            face(ui,&e["to"],selection);
        }
        if edges.len()>128{ui.label("… display limited");}
    });});
}
/// Return true only if the user edits a field.
pub fn edit(ui:&mut egui::Ui,v:&mut Value,selection:&mut Option<FaceKey>)->bool{
    let axial=v["edges"].is_array()&&v.get("acceptance_limits_mm").is_some();
    let radial=v["hole"].is_object()&&v["shaft"].is_object()&&v.get("radial_limits_mm").is_some();
    if !axial&&!radial{return false}
    let mut changed=false;
    ui.horizontal(|ui|{ui.label("Reviewer");changed|=text(ui,&mut v["reviewer"]);});
    if axial{ui.label("Functional acceptance limits (mm)");changed|=limits(ui,&mut v["acceptance_limits_mm"]);}
    if radial{
        ui.label("Radial clearance limits (mm)");changed|=limits(ui,&mut v["radial_limits_mm"]);
        ui.horizontal(|ui|{ui.label("Fit source");let source_changed=text(ui,&mut v["fit_source"]);if source_changed{v["confirmed_fit"]=json!(false);}changed|=source_changed;ui.label("Confirmed fit");changed|=checked(ui,&mut v["confirmed_fit"]);});
    }
    let draw_row=|ui:&mut egui::Ui,e:&mut Value,selection:&mut Option<FaceKey>,radial:bool|->bool{
        let mut c=false;
        ui.vertical(|ui|{
            if radial{face(ui,&e["face"],selection);}else{face(ui,&e["from"],selection);face(ui,&e["to"],selection);}
        });
        let nominal=if radial{&e["nominal_diameter_mm"]}else{&e["nominal_mm"]};
        ui.label(nominal.as_f64().map(|x|format!("{x:.6}")).unwrap_or_else(||"—".into()));
        let bounds_changed=number(ui,&mut e["lower_deviation_mm"])|number(ui,&mut e["upper_deviation_mm"]);
        let mut source_changed=false;ui.vertical(|ui|{source_changed=source(ui,&mut e["origin"]);});
        if bounds_changed||source_changed{e["confirmed"]=json!(false);}
        c|=bounds_changed||source_changed;c|=checked(ui,&mut e["confirmed"]);ui.end_row();c
    };
    egui::ScrollArea::horizontal().show(ui,|ui|{
        egui::ScrollArea::vertical().max_height(320.).show(ui,|ui|{
            egui::Grid::new("review_table").striped(true).show(ui,|ui|{
                for h in ["Topology","Nominal mm","Lower mm","Upper mm","Evidence","Confirmed"]{ui.strong(h);}ui.end_row();
                if axial{
                    if let Some(edges)=v["edges"].as_array_mut(){for e in edges.iter_mut().take(512){changed|=draw_row(ui,e,selection,false)}
                        if edges.len()>512{ui.label("Additional rows in raw JSON.");ui.end_row();}}
                }else{
                    changed|=draw_row(ui,&mut v["hole"],selection,true);changed|=draw_row(ui,&mut v["shaft"],selection,true);
                }
            });
        });
    });
    ui.colored_label(Color32::LIGHT_BLUE,"Changing a deviation or evidence clears that row's confirmation. Backend verifies every approved row.");
    changed
}
