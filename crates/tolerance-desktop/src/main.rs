#![cfg_attr(target_os="windows",windows_subsystem="windows")]
mod viewport;
mod shaded;
mod review;
mod charts;
use eframe::egui::{self,Color32};
use serde_json::Value;
use std::{path::PathBuf,sync::mpsc::{self,Receiver,TryRecvError},thread,time::{Duration,SystemTime,UNIX_EPOCH}};
use tolerance_workbench::{self as wb,Geometry,GeometryFiles,Job,Project,Report};
use tolerance_drafton_bridge::exchange::{FaceKey,AnalyticSurface};
use viewport::{Preview,View};
enum Finished{
    Geometry(Geometry,bool),Imported(GeometryFiles,Geometry),Report(Report),
}
struct Workbench{
    project:Project,path:Option<PathBuf>,geometry:Option<Geometry>,preview:Option<Preview>,shaded:Option<shaded::Shaded>,show_shaded:bool,
    selected:Option<FaceKey>,job:Job,worker:Option<Receiver<Result<Finished,String>>>,
    status:String,report_current:bool,revision:String,view:View,zoom:f32,face_filter:String,
    report_item:usize,editor:String,editor_title:String,show_report:bool,
}
impl Default for Workbench{fn default()->Self{Self{project:Project::default(),path:None,geometry:None,preview:None,shaded:None,show_shaded:true,selected:None,
    job:Job::Inspect,worker:None,status:"Open a project or attach Drafton exchange files.".into(),report_current:false,
    revision:String::new(),view:View::Iso,zoom:1.,face_filter:String::new(),report_item:0,editor:String::new(),editor_title:String::new(),show_report:false}}}
fn pick_json()->Option<PathBuf>{rfd::FileDialog::new().add_filter("JSON",&["json"]).pick_file()}
fn field(ui:&mut egui::Ui,label:&str,path:&mut PathBuf,json:bool)->bool{
    ui.label(label);
    let mut changed=false;
    ui.horizontal(|ui|{
        let display=if path.as_os_str().is_empty(){"Not selected".into()}else{path.display().to_string()};
        ui.add(egui::Label::new(display).truncate()).on_hover_text(path.display().to_string());
        if ui.small_button("Browse").clicked(){
            let result=if json{pick_json()}else{rfd::FileDialog::new().pick_file()};
            if let Some(p)=result{changed=*path!=p;*path=p;}
        }
    });changed
}
fn save_json(title:&str,value:&Value)->Result<Option<PathBuf>,String>{
    let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name(title).save_file()else{return Ok(None)};
    wb::write_json(&path,value)?;Ok(Some(path))
}
fn face_keys(value:&Value,out:&mut Vec<FaceKey>,budget:&mut usize){
    if *budget==0||out.len()>=64{return}*budget-=1;
    match value{
        Value::Object(o)=>{
            if o.contains_key("occurrence_key")&&o.contains_key("geometry_id")&&o.contains_key("topology_id"){
                if let Ok(key)=serde_json::from_value::<FaceKey>(value.clone()){if !out.contains(&key){out.push(key)}}
            }
            for v in o.values(){face_keys(v,out,budget)}
        }
        Value::Array(a)=>for v in a{face_keys(v,out,budget)},
        _=>{}
    }
}
impl Workbench{
    fn clear_geometry(&mut self){self.geometry=None;self.preview=None;self.shaded=None;self.selected=None;self.project.document_key=None;self.project.geometry_stamps.clear();self.invalidate_report()}
    fn invalidate_report(&mut self){self.project.invalidate();self.report_current=false;self.editor.clear();self.editor_title.clear();}
    fn start(&mut self,ctx:&egui::Context,f:impl FnOnce()->Result<Finished,String>+Send+'static){
        if self.worker.is_some(){return}
        let (tx,rx)=mpsc::channel();let ctx=ctx.clone();
        thread::spawn(move||{let result=std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).unwrap_or_else(|_|Err("background operation panicked".into()));let _=tx.send(result);ctx.request_repaint();});
        self.worker=Some(rx);self.status="Working in background…".into();
    }
    fn load(&mut self,ctx:&egui::Context){
        let p=self.project.clone();self.report_current=false;
        self.start(ctx,move||{let g=wb::load_geometry(&p.geometry)?;let current=p.report_current().unwrap_or(false);Ok(Finished::Geometry(g,current))});
    }
    fn poll(&mut self,ctx:&egui::Context){
        let Some(rx)=&self.worker else{return};
        let result=match rx.try_recv(){Ok(v)=>v,Err(TryRecvError::Empty)=>{ctx.request_repaint_after(Duration::from_millis(100));return},
            Err(TryRecvError::Disconnected)=>Err("background worker disconnected".into())};
        self.worker=None;
        match result{
            Ok(Finished::Geometry(g,current))=>{
                self.project.bind(&g);self.preview=Some(Preview::new(&g));self.shaded=g.display.as_ref().map(shaded::Shaded::new);self.selected=None;
                self.status=format!("Loaded {} analytic faces{}",g.scene.faces.len(),if g.coverage_warning{" · incomplete or unsupported trim coverage"}else{""});
                self.geometry=Some(g);self.report_current=current&&self.project.report.is_some();
            }
            Ok(Finished::Imported(files,g))=>{
                self.project.geometry=files;self.invalidate_report();self.project.bind(&g);self.preview=Some(Preview::new(&g));self.shaded=g.display.as_ref().map(shaded::Shaded::new);
                self.status=format!("Drafton export loaded: {} analytic faces",g.scene.faces.len());self.geometry=Some(g);self.selected=None;
            }
            Ok(Finished::Report(r))=>{
                self.status=format!("{} completed. Review result and limitations.",r.job.label());self.project.report=Some(r);
                self.report_current=true;self.report_item=0;self.editor.clear();self.show_report=true;
            }
            Err(e)=>{self.status=e;self.report_current=false;}
        }
    }
    fn save_project(&mut self,as_new:bool){
        let path=if !as_new{self.path.clone()}else{None}.or_else(||rfd::FileDialog::new().add_filter("Tolerance project",&["json"]).set_file_name("project.tolerance.json").save_file());
        if let Some(p)=path{match self.project.save(&p){Ok(())=>{self.status=format!("Saved {}",p.display());self.path=Some(p)},Err(e)=>self.status=e}}
    }
    fn begin_import(&mut self,ctx:&egui::Context){
        if self.revision.trim().is_empty(){self.status="Enter a document revision key before import.".into();return}
        let Some(step)=rfd::FileDialog::new().add_filter("STEP",&["step","stp"]).pick_file()else{return};
        let Some(parent)=rfd::FileDialog::new().pick_folder()else{return};
        let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_millis()).unwrap_or(0);
        let dir=parent.join(format!("tolerance-export-{clock}"));
        let p=self.project.clone();let rev=self.revision.clone();
        self.start(ctx,move||{let(files,g)=wb::import_step(&p,&step,&dir,&rev)?;Ok(Finished::Imported(files,g))});
    }
    fn tree(&mut self,ui:&mut egui::Ui){
        ui.heading("Assembly");
        ui.text_edit_singleline(&mut self.face_filter).on_hover_text("Filter occurrence or topology ID");
        let Some(g)=&self.geometry else{ui.label("No geometry loaded.");return};
        ui.label(format!("{} verified analytic faces",g.scene.faces.len()));
        let filter=self.face_filter.to_lowercase();
        let mut groups=std::collections::BTreeMap::<&str,Vec<_>>::new();
        for f in &g.scene.faces{
            let label=format!("{} {}",f.key.occurrence_key,f.key.topology_id);
            if filter.is_empty()||label.to_lowercase().contains(&filter){groups.entry(f.key.occurrence_key.as_str()).or_default().push(f);}
        }
        egui::ScrollArea::vertical().show(ui,|ui|{
            let mut count=0;
            for (key,faces) in groups{
                if count>=10_000{ui.label("Use filter to inspect remaining faces.");break}
                ui.collapsing(format!("{key} · {}",faces.len()),|ui|{
                    for f in faces{
                        if count>=10_000{break}count+=1;
                        let kind=match &f.surface{AnalyticSurface::Plane(_)=>"Plane",AnalyticSurface::Cylinder(_)=>"Cylinder"};
                        if ui.selectable_label(self.selected.as_ref()==Some(&f.key),format!("{kind}  #{}",f.key.topology_id)).clicked(){self.selected=Some(f.key.clone())}
                    }
                });
            }
        });
    }
    fn inspector(&mut self,ui:&mut egui::Ui){
        ui.heading("Geometry");
        if field(ui,"Exact exchange",&mut self.project.geometry.exchange,true){self.clear_geometry()}
        if field(ui,"Planar trim",&mut self.project.geometry.planes,true){self.clear_geometry()}
        if field(ui,"Cylindrical trim",&mut self.project.geometry.cylinders,true){self.clear_geometry()}
        let mut mesh_path=self.project.geometry.display.clone().unwrap_or_default();
        if field(ui,"Display mesh (optional)",&mut mesh_path,true){self.project.geometry.display=Some(mesh_path);self.shaded=None;}
        if self.project.geometry.display.is_some()&&ui.small_button("Detach display mesh").clicked(){self.project.geometry.display=None;self.shaded=None;}
        if ui.button("Load verified geometry").clicked(){let ctx=ui.ctx().clone();self.load(&ctx)}
        ui.separator();
        ui.heading("Native bridge");
        if field(ui,"Tolerance CLI",&mut self.project.cli,false){self.invalidate_report()}
        field(ui,"Drafton executable",&mut self.project.drafton,false);
        ui.label("Document revision key");ui.text_edit_singleline(&mut self.revision);
        if ui.button("Import STEP via Drafton").clicked(){let ctx=ui.ctx().clone();self.begin_import(&ctx)}
        ui.separator();
        ui.heading("Analysis");
        egui::ComboBox::from_id_salt("analysis_job").selected_text(self.job.label()).show_ui(ui,|ui|{
            for j in Job::ALL{ui.selectable_value(&mut self.job,j,j.label());}
        });
        let mut changed=false;
        for (role,path) in self.job.roles().iter().zip(self.project.args_mut(self.job)){changed|=field(ui,role,path,true);}
        if changed{self.invalidate_report();}
        if ui.add_enabled(self.geometry.is_some(),egui::Button::new("Run analysis")).clicked(){
            let p=self.project.clone();let j=self.job;let ctx=ui.ctx().clone();
            self.report_current=false;self.start(&ctx,move||wb::run(&p,j).map(Finished::Report));
        }
        ui.separator();
        if let (Some(g),Some(key))=(&self.geometry,&self.selected){
            if let Some(f)=g.scene.faces.iter().find(|f|&f.key==key){
                ui.heading("Selected face");ui.label(&key.occurrence_key);ui.label(format!("Geometry {} · topology {}",key.geometry_id,key.topology_id));
                ui.label(format!("Recovery error: {:.6} mm",f.geometric_error_mm));
                match &f.surface{
                    AnalyticSurface::Plane(p)=>{ui.label(format!("Normal: {:.4?}",p.normal));ui.label(format!("Point: {:.4?} mm",p.point_mm));}
                    AnalyticSurface::Cylinder(c)=>{ui.label(format!("Radius: {:.6} mm",c.radius_mm));ui.label(format!("Axis: {:.4?}",c.axis_direction));}
                }
            }
        }
    }
    fn report_ui(&mut self,ui:&mut egui::Ui){
        let Some(r)=&self.project.report else{ui.label("No analysis report.");return};
        if !self.report_current{ui.colored_label(Color32::YELLOW,"Report freshness not established. Reload geometry or rerun analysis.");return}
        let content=&r.payload;
        ui.heading(r.job.label());ui.label(format!("Revision: {}",r.document_key));
        ui.small("Input digests checked at load / run. External edits require reloading; export checks again.");
        if let Some(s)=content["status"].as_str(){ui.label(s);}
        ui.horizontal(|ui|{
            if ui.button("Export report + provenance").clicked(){
                match self.project.report_current().and_then(|ok|if ok{serde_json::to_value(r).map_err(|e|e.to_string()).and_then(|v|save_json("report.json",&v))}else{Err("report inputs changed; rerun analysis".into())}){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}
            }
            if ui.button("Export raw JSON").clicked(){match self.project.report_current().and_then(|ok|if ok{save_json("analysis.json",content)}else{Err("report inputs changed; rerun analysis".into())}){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}}
        });
        let list=["targets","candidates","edges","pairs","outputs","fit_bindings"].into_iter().find_map(|k|content.get(k).and_then(Value::as_array));
        let item=if let Some(list)=list.filter(|l|!l.is_empty()){
            self.report_item=self.report_item.min(list.len()-1);
            ui.horizontal(|ui|{ui.label(format!("Record / {}",list.len()));ui.add(egui::DragValue::new(&mut self.report_item).range(0..=list.len()-1));});
            &list[self.report_item]
        }else{content};
        for key in ["nominal_mm","worst_min_mm","worst_max_mm","nominal_radial_clearance_mm","worst_case_pass","worst_margin_mm","status"]{
            if let Some(v)=item.get(key){ui.label(format!("{key}: {v}"));}
        }
        review::chain(ui,item,&mut self.selected);
        charts::show(ui,item,content);
        let mut keys=Vec::new();let mut budget=10_000;face_keys(item,&mut keys,&mut budget);
        if !keys.is_empty(){
            ui.label("Related exact faces");
            ui.horizontal_wrapped(|ui|{for key in keys{
                if ui.selectable_label(self.selected.as_ref()==Some(&key),format!("{} #{}",key.occurrence_key,key.topology_id)).clicked(){self.selected=Some(key);self.show_report=false}
            }});
        }
        ui.horizontal_wrapped(|ui|{
            for key in ["approval_template","axis_position_template","mate_sdt_template","draft_request"]{
                if let Some(v)=item.get(key).or_else(||content.get(key)){
                    if ui.button(format!("Edit {key}")).clicked(){self.editor=serde_json::to_string_pretty(v).unwrap_or_default();self.editor_title=format!("{key}.json");}
                }
            }
            if let Some(target)=item.get("target"){
                if ui.button("Export target").clicked(){match save_json("target.json",target){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}}
            }
        });
        if !self.editor_title.is_empty(){
            ui.separator();ui.heading("Review template");ui.label("Enter explicit sources, limits and confirmations. Saving does not approve an analysis.");
            if let Ok(mut value)=serde_json::from_str::<Value>(&self.editor){
                if review::edit(ui,&mut value,&mut self.selected){self.editor=serde_json::to_string_pretty(&value).unwrap_or_default();}
            }
            ui.collapsing("Advanced JSON",|ui|{egui::ScrollArea::vertical().max_height(300.).show(ui,|ui|{ui.add(egui::TextEdit::multiline(&mut self.editor).code_editor().desired_width(f32::INFINITY));});});
            if ui.button("Save edited JSON").clicked(){
                match serde_json::from_str::<Value>(&self.editor).map_err(|e|e.to_string()).and_then(|v|save_json(&self.editor_title,&v)){
                    Ok(Some(p))=>self.status=format!("Saved {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}
            }
        }
        ui.separator();ui.heading("Record JSON");
        let raw=serde_json::to_string_pretty(item).unwrap_or_default();
        let text:String=raw.chars().take(50_000).collect();
        if text.len()<raw.len(){ui.label("Display capped; export contains complete report.");}
        egui::ScrollArea::vertical().show(ui,|ui|{ui.monospace(text);});
    }
}
impl eframe::App for Workbench{
    fn ui(&mut self,ui:&mut egui::Ui,_frame:&mut eframe::Frame){
        let ctx=ui.ctx().clone();self.poll(&ctx);let busy=self.worker.is_some();
        egui::Panel::top("header").resizable(false).show(ui,|ui|{
            ui.horizontal(|ui|{
                ui.heading("Tolerance");
                ui.separator();
                ui.add_enabled_ui(!busy,|ui|{
                    if ui.button("New").clicked(){*self=Self::default()}
                    if ui.button("Open").clicked(){
                        if let Some(p)=pick_json(){
                            match Project::open(&p){Ok(project)=>{*self=Self{project,path:Some(p),..Self::default()};self.load(&ctx)},Err(e)=>self.status=e}
                        }
                    }
                    if ui.button("Save").clicked(){self.save_project(false)}
                    if ui.button("Save as").clicked(){self.save_project(true)}
                    ui.text_edit_singleline(&mut self.project.title).on_hover_text("Project title");
                });
                if busy{ui.spinner();}
            });
        });
        egui::Panel::bottom("status").resizable(false).show(ui,|ui|{ui.label(&self.status);});
        egui::Panel::left("assembly").default_size(250.).resizable(true).show(ui,|ui|{self.tree(ui);});
        egui::Panel::right("workflow").default_size(330.).min_size(260.).resizable(true).show(ui,|ui|{
            egui::ScrollArea::vertical().show(ui,|ui|{ui.add_enabled_ui(!busy,|ui|self.inspector(ui));});
        });
        egui::CentralPanel::default().show(ui,|ui|{
            ui.horizontal(|ui|{
                ui.selectable_value(&mut self.show_report,false,"Geometry");
                ui.selectable_value(&mut self.show_report,true,"Report / review");
                if !self.show_report{
                    ui.separator();if self.shaded.is_some(){ui.checkbox(&mut self.show_shaded,"Shaded");}for v in View::ALL{ui.selectable_value(&mut self.view,v,v.label());}
                    ui.add(egui::Slider::new(&mut self.zoom,0.3..=4.).text("Zoom"));
                    if ui.small_button("Fit").clicked(){self.zoom=1.;}
                }
            });
            ui.separator();
            if self.show_report{ui.add_enabled_ui(!busy,|ui|self.report_ui(ui));}
            else if self.show_shaded&&self.shaded.is_some(){
                if let Some(shaded)=self.shaded.as_mut(){if shaded.diagnostics>0{ui.colored_label(Color32::YELLOW,format!("Display mesh diagnostics: {}",shaded.diagnostics));}shaded.show(ui,self.view,self.zoom,&mut self.selected);}
            }
            else if let Some(preview)=&self.preview{
                if preview.truncated{ui.colored_label(Color32::YELLOW,"Preview segment budget reached.");}
                preview.show(ui,self.view,self.zoom,&mut self.selected);
            }else{ui.centered_and_justified(|ui|{ui.label("Attach the three Drafton exchange files or import STEP to begin.");});}
        });
    }
}
fn main()->eframe::Result<()>{
    let options=eframe::NativeOptions{renderer:eframe::Renderer::Wgpu,viewport:egui::ViewportBuilder::default().with_inner_size([1440.,900.]).with_min_inner_size([1000.,650.]),..Default::default()};
    eframe::run_native("Tolerance — Engineering Workbench",options,Box::new(|cc|{
        cc.egui_ctx.set_visuals(egui::Visuals::dark());Ok(Box::new(Workbench::default()))
    }))
}
