//! Occurrence graph visualization. Cycles are candidate relations, not solved
//! constraints. Face selection uses exact reference keys from the report.
use eframe::egui::{self,Color32,Pos2,Rect,Stroke,Vec2};
use serde_json::Value;
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::FaceKey;
#[derive(Default)]
pub struct State{cycle:Option<usize>,edge:usize,show_abstained:bool}
fn face(v:&Value)->Option<FaceKey>{serde_json::from_value(v.clone()).ok()}
pub fn show(ui:&mut egui::Ui,graph:&Value,state:&mut State,selected:&mut Option<FaceKey>)->bool{
    let (Some(nodes),Some(edges),Some(cycles))=(graph["nodes"].as_array(),graph["edges"].as_array(),graph["cycles"].as_array())else{ui.label("No usable network.");return false};
    ui.heading("Assembly relationship network");
    ui.label(format!("{} instances · {} hypotheses · {} fundamental cycles",nodes.len(),edges.len(),graph["fundamental_cycle_count"]));
    ui.horizontal(|ui|{
        ui.checkbox(&mut state.show_abstained,"Abstained links");
        let label=state.cycle.map(|i|format!("Cycle {i}")).unwrap_or("All".into());
        egui::ComboBox::from_id_salt("network_cycle").selected_text(label).show_ui(ui,|ui|{
            ui.selectable_value(&mut state.cycle,None,"All");
            for(i,_)in cycles.iter().enumerate(){ui.selectable_value(&mut state.cycle,Some(i),format!("Cycle {i}"));}
        });
    });
    if state.cycle.is_some_and(|i|i>=cycles.len()){state.cycle=None;}
    let cycle_edges:BTreeSet<_>=state.cycle.and_then(|i|cycles.get(i)).and_then(|c|c["steps"].as_array())
        .into_iter().flatten().filter_map(|s|s["edge_id"].as_u64()).collect();
    let cycle_nodes:BTreeSet<_>=state.cycle.and_then(|i|cycles.get(i)).and_then(|c|c["steps"].as_array())
        .into_iter().flatten().flat_map(|s|[s["from_occurrence"].as_str(),s["to_occurrence"].as_str()]).flatten().collect();
    let shown:Vec<_>=nodes.iter().filter(|n|state.cycle.is_none()||n["occurrence_key"].as_str().is_some_and(|k|cycle_nodes.contains(k))).take(80).collect();
    let h=if shown.len()<=12{290.}else{420.};let (rect,response)=ui.allocate_exact_size(Vec2::new(ui.available_width().max(240.),h),egui::Sense::click());
    let painter=ui.painter().with_clip_rect(rect);painter.rect_filled(rect,6.,Color32::from_rgb(15,23,35));
    let mut positions=BTreeMap::new();let columns=((shown.len().max(1) as f32).sqrt().ceil() as usize).max(1);let rows=(shown.len()+columns-1)/columns;
    for (i,node) in shown.iter().enumerate(){if let Some(k)=node["occurrence_key"].as_str(){
        let pos=Pos2::new(rect.left()+((i%columns) as f32+0.5)*rect.width()/columns as f32,rect.top()+((i/columns) as f32+0.5)*rect.height()/rows.max(1) as f32);
        positions.insert(k,pos);
    }}
    let mut visible_edges=Vec::new();let mut nearest=None;let click=if response.clicked(){response.interact_pointer_pos()}else{None};
    for (i,e) in edges.iter().enumerate(){
        let Some(id)=e["id"].as_u64()else{continue};
        if state.cycle.is_some()&&!cycle_edges.contains(&id){continue}
        if !state.show_abstained&&e["abstained"].as_bool()==Some(true){continue}
        let Some(x)=e["a"]["occurrence_key"].as_str().and_then(|k|positions.get(k))else{continue};
        let Some(y)=e["b"]["occurrence_key"].as_str().and_then(|k|positions.get(k))else{continue};
        if visible_edges.len()>=200{break}visible_edges.push(i);
        let color=if state.edge==i{Color32::GOLD}else if e["abstained"].as_bool()==Some(true){Color32::DARK_GRAY}
            else if e["spanning_forest_edge"].as_bool()==Some(true){Color32::from_rgb(99,157,219)}else{Color32::from_rgb(100,205,162)};
        painter.line_segment([*x,*y],Stroke::new(if state.edge==i{3.}else{1.5},color));
        if let Some(p)=click{let ab=*y-*x;let f=if ab.length_sq()>0.{((p-*x).dot(ab)/ab.length_sq()).clamp(0.,1.)}else{0.};
            let d=p.distance(*x+ab*f);
            if d<10.&&nearest.as_ref().map_or(true,|(old,_)|d<*old){nearest=Some((d,i))}
        }
    }
    for (key,pos) in &positions{
        let active=selected.as_ref().is_some_and(|f|f.occurrence_key.as_str()==*key);
        let short:String=key.chars().rev().take(19).collect::<Vec<_>>().into_iter().rev().collect();
        let box_rect=Rect::from_center_size(*pos,Vec2::new((rect.width()/columns as f32*0.82).min(132.),26.));
        painter.rect_filled(box_rect,4.,if active{Color32::from_rgb(157,103,42)}else{Color32::from_rgb(38,57,80)});
        painter.text(*pos,egui::Align2::CENTER_CENTER,short,egui::FontId::proportional(10.),Color32::WHITE);
    }
    if let Some((_,i))=nearest{state.edge=i;}
    if shown.len()<nodes.len()&&state.cycle.is_none(){ui.small("Graph display limited to 80 instances; select a cycle or inspect report JSON.");}
    if visible_edges.len()>=200{ui.small("Visible link budget reached.");}
    let label=edges.get(state.edge).map(|e|format!("Relation {}",e["id"])).unwrap_or("Select relation".into());
    egui::ComboBox::from_id_salt("network_relation").selected_text(label).show_ui(ui,|ui|{
        for i in visible_edges{let e=&edges[i];ui.selectable_value(&mut state.edge,i,format!("{} · {}",e["id"],e["kind"].as_str().unwrap_or("relation")));}
    });
    let mut to_geometry=false;
    if let Some(e)=edges.get(state.edge){
        ui.label(format!("{} · score {} · {}",e["kind"].as_str().unwrap_or("relationship"),e["raw_score"],if e["abstained"].as_bool()==Some(true){"abstained"}else{"unconfirmed hypothesis"}));
        for (label,v) in [("Face A",&e["a"]),("Face B",&e["b"])]{
            if let Some(key)=face(v){if ui.button(format!("{label}: {} #{}",key.occurrence_key,key.topology_id)).clicked(){*selected=Some(key);to_geometry=true;}}
        }
    }
    ui.small("Blue: forest · green: alternative link · grey: abstained. Cycles are not mechanical closure proofs.");
    to_geometry
}
