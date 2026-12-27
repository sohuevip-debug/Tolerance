#![cfg_attr(target_os="windows",windows_subsystem="windows")]
mod viewport;
mod parametric_view;
mod shaded;
mod review;
mod charts;
mod annotation;
mod network;
mod constraint_view;
mod pattern_view;
mod quality_view;
mod optimization_view;
mod allocation_view;
mod shared_view;
mod joint_view;
mod native_view;
use eframe::egui::{self,Color32};
use serde_json::Value;
mod floating_view;
mod floating_case_view;
use std::{collections::BTreeSet,path::PathBuf,sync::mpsc::{self,Receiver,TryRecvError},thread,time::{Duration,SystemTime,UNIX_EPOCH}};
use tolerance_workbench::{self as wb,Geometry,GeometryFiles,Job,Project,Report};
use tolerance_drafton_bridge::exchange::{FaceKey,AnalyticSurface};
use viewport::{Preview,View};
use wb::{candidate_review::{self,Kind,ReviewSession},casebook::{self,Case},shared_review,joint_review,catalog::Family,guided::{Goal,Phase}};
#[derive(Clone,Copy,PartialEq,Eq)]
enum Page { Model, Target, Analyze, Optimize, Report }
impl Page{
    const ALL:[Self;5]=[Self::Model,Self::Target,Self::Analyze,Self::Optimize,Self::Report];
    fn label(self)->&'static str{match self{Self::Model=>"Open model",Self::Target=>"Analysis target",Self::Analyze=>"Automatic analysis",Self::Optimize=>"Tolerance optimization",Self::Report=>"Engineering report"}}
}
enum Finished{
    Geometry(Geometry,bool,bool),Imported(GeometryFiles,Geometry,wb::NativeOrigin),Report(Report),Guided(Vec<Report>),Overview(wb::guided::Overview),CandidateReview(ReviewSession),CandidateAttachment(Case),CaseActivated(casebook::Activation),CaseCalculated(casebook::Completed),CaseSummary(casebook::Summary),CaseExport(PathBuf),SharedDraft(shared_review::Draft),SharedAttachment(shared_review::Attachment),SharedPolicy(shared_review::PolicyDraft),SharedPolicyAttachment(shared_review::Attachment),SpatialReview(joint_review::SpatialDraft),SpatialAttachment(joint_review::Attachment),JointReview(joint_review::JointDraft),JointAttachment(joint_review::Attachment),JointPolicy(shared_review::PolicyDraft),JointPolicyAttachment(joint_review::Attachment),JointProcess(joint_review::ProcessDraft),GdtHandoff(wb::gdt_handoff::Completed),GdtMatrix(wb::gdt_matrix::Review),SensitivityReview(Value),RiskReview(Value),Selection(wb::SelectedDraft),Native(wb::NativeCheck),
}
struct Workbench{
    project:Project,path:Option<PathBuf>,geometry:Option<Geometry>,preview:Option<Preview>,shaded:Option<shaded::Shaded>,show_shaded:bool,pose_shaded:Option<shaded::Shaded>,show_pose:bool,pose_error:Option<String>,replay_nominal:bool,
    selected:Option<FaceKey>,job:Job,page:Page,goal:Goal,phase:Phase,expert:bool,family:Family,acknowledged:bool,overview:Option<wb::guided::Overview>,candidate_review:Option<ReviewSession>,case_summary:Option<casebook::Summary>,show_case_summary:bool,shared_selected:BTreeSet<PathBuf>,shared_draft:Option<shared_review::Draft>,shared_reviewer:String,shared_source:String,shared_confirmed:bool,shared_policy:Option<shared_review::PolicyDraft>,policy_confirmed:bool,joint_selected:BTreeSet<PathBuf>,joint_rotation:String,spatial_draft:Option<joint_review::SpatialDraft>,spatial_confirmed:bool,joint_draft:Option<joint_review::JointDraft>,joint_confirmed:bool,policy_route:Job,joint_process:Option<joint_review::ProcessDraft>,process_confirmed:bool,worker:Option<Receiver<Result<Finished,String>>>,
    status:String,report_current:bool,revision:String,view:View,zoom:f32,face_filter:String,
    report_item:usize,editor:String,editor_title:String,show_report:bool,
    start_face:Option<FaceKey>,end_face:Option<FaceKey>,reverse_dimension:bool,target_source:String,dimension:Option<wb::SelectedDraft>,
    report_section:usize,network_state:network::State,gdt_matrix:Option<wb::gdt_matrix::Review>,matrix_frontier_only:bool,matrix_row:usize,sensitivity_review:Option<Value>,sensitivity_row:usize,risk_review:Option<Value>,risk_row:usize,
    show_native:bool,native_current:bool,native_scope:wb::NativeScope,native_threshold:String,native_budget:u64,native_index:usize,native_only_findings:bool,native_pair:Option<[String;2]>,
}
impl Default for Workbench{fn default()->Self{Self{project:Project::default(),path:None,geometry:None,preview:None,shaded:None,show_shaded:true,pose_shaded:None,show_pose:false,pose_error:None,replay_nominal:false,selected:None,
    job:Job::Inspect,page:Page::Model,goal:Goal::Unified,phase:Phase::Draft,expert:false,family:Family::Geometry,acknowledged:false,overview:None,candidate_review:None,case_summary:None,show_case_summary:false,shared_selected:BTreeSet::new(),shared_draft:None,shared_reviewer:String::new(),shared_source:String::new(),shared_confirmed:false,shared_policy:None,policy_confirmed:false,joint_selected:BTreeSet::new(),joint_rotation:String::new(),spatial_draft:None,spatial_confirmed:false,joint_draft:None,joint_confirmed:false,policy_route:Job::OptimizeShared,joint_process:None,process_confirmed:false,worker:None,status:"Open a project or attach Drafton exchange files.".into(),report_current:false,
    revision:String::new(),view:View::Iso,zoom:1.,face_filter:String::new(),report_item:0,editor:String::new(),editor_title:String::new(),show_report:false,start_face:None,end_face:None,reverse_dimension:false,target_source:String::new(),dimension:None,
    report_section:0,network_state:network::State::default(),gdt_matrix:None,matrix_frontier_only:false,matrix_row:0,sensitivity_review:None,sensitivity_row:0,risk_review:None,risk_row:0,show_native:false,native_current:false,native_scope:wb::NativeScope::Nominal,native_threshold:String::new(),native_budget:1000,native_index:0,native_only_findings:true,native_pair:None}}}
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
    fn clear_geometry(&mut self){self.joint_selected.clear();self.shared_selected.clear();self.geometry=None;self.preview=None;self.shaded=None;self.selected=None;self.start_face=None;self.end_face=None;self.dimension=None;self.project.document_key=None;self.project.casebook.active=None;self.project.geometry_stamps.clear();self.project.native_origin=None;self.invalidate_report()}
    fn invalidate_report(&mut self){self.gdt_matrix=None;self.sensitivity_review=None;self.risk_review=None;self.joint_process=None;self.process_confirmed=false;self.spatial_draft=None;self.joint_draft=None;self.spatial_confirmed=false;self.joint_confirmed=false;self.shared_policy=None;self.policy_confirmed=false;self.shared_draft=None;self.shared_confirmed=false;self.case_summary=None;self.show_case_summary=false;self.candidate_review=None;self.acknowledged=false;self.overview=None;self.native_current=false;self.native_pair=None;self.show_native=false;self.pose_shaded=None;self.show_pose=false;self.pose_error=None;self.project.invalidate();self.report_current=false;self.editor.clear();self.editor_title.clear();}
    fn refresh_pose_preview(&mut self){
        self.pose_shaded=None;self.show_pose=false;self.pose_error=None;self.replay_nominal=false;
        if !self.report_current{return}
        let (Some(report),Some(g))=(&self.project.report,&self.geometry)else{return};
        if !matches!(report.job,Job::RigidContact|Job::RigidQuality|Job::ParametricPose|Job::ParametricReplay){return}
        match wb::pose_display(report,g){
            Ok(field)=>{if let Some(mesh)=g.display.as_ref(){self.pose_shaded=Some(shaded::Shaded::new_pose(mesh,&field));}},
            Err(e)=>self.pose_error=Some(e),
        }
    }
    fn start(&mut self,ctx:&egui::Context,f:impl FnOnce()->Result<Finished,String>+Send+'static){
        if self.worker.is_some(){return}
        let (tx,rx)=mpsc::channel();let ctx=ctx.clone();
        thread::spawn(move||{let result=std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).unwrap_or_else(|_|Err("background operation panicked".into()));let _=tx.send(result);ctx.request_repaint();});
        self.worker=Some(rx);self.status="Working in background…".into();
    }
    fn load(&mut self,ctx:&egui::Context){self.gdt_matrix=None;self.sensitivity_review=None;self.risk_review=None;
        self.joint_process=None;self.process_confirmed=false;
        self.joint_selected.clear();self.spatial_draft=None;self.joint_draft=None;self.spatial_confirmed=false;self.joint_confirmed=false;
        self.shared_policy=None;self.policy_confirmed=false;
        self.shared_selected.clear();self.shared_draft=None;self.shared_confirmed=false;
        self.case_summary=None;self.show_case_summary=false;self.candidate_review=None;
        let p=self.project.clone();self.acknowledged=false;self.overview=None;self.report_current=false;self.native_current=false;self.native_pair=None;
        self.start(ctx,move||{let g=wb::load_geometry(&p.geometry)?;let current=p.report_current().unwrap_or(false);let native=p.native_check_current().unwrap_or(false);Ok(Finished::Geometry(g,current,native))});
    }
    fn poll(&mut self,ctx:&egui::Context){
        let Some(rx)=&self.worker else{return};
        let result=match rx.try_recv(){Ok(v)=>v,Err(TryRecvError::Empty)=>{ctx.request_repaint_after(Duration::from_millis(100));return},
            Err(TryRecvError::Disconnected)=>Err("background worker disconnected".into())};
        self.worker=None;
        match result{
            Ok(Finished::Geometry(g,current,native))=>{
                self.start_face=None;self.end_face=None;self.dimension=None;self.project.bind(&g);self.preview=Some(Preview::new(&g));self.shaded=g.display.as_ref().map(shaded::Shaded::new);self.selected=None;
                self.status=format!("Loaded {} analytic and {} reviewed parametric faces{}",g.scene.faces.len(),g.parametric_patches.len(),if g.coverage_warning{" · incomplete or unsupported trim coverage"}else{""});
                self.geometry=Some(g);self.report_current=current&&self.project.report.is_some();self.native_current=native&&self.project.native_check.is_some();self.refresh_pose_preview();
            }
            Ok(Finished::Imported(files,g,origin))=>{
                self.project.geometry=files;self.invalidate_report();self.start_face=None;self.end_face=None;self.dimension=None;self.project.bind(&g);self.project.native_origin=Some(origin);self.preview=Some(Preview::new(&g));self.shaded=g.display.as_ref().map(shaded::Shaded::new);
                self.status=format!("Drafton export loaded: {} analytic and {} reviewed parametric faces",g.scene.faces.len(),g.parametric_patches.len());self.geometry=Some(g);self.selected=None;
            }
            Ok(Finished::CandidateReview(session))=>{
                self.selected=Some(session.candidate.faces[0].clone());
                self.candidate_review=Some(session);self.page=Page::Target;self.show_report=false;self.show_native=false;self.show_pose=false;
                self.status="Candidate source verified. Complete engineering review; no calculation yet.".into();
            }
            Ok(Finished::CandidateAttachment(c))=>{
                match self.project.casebook.add(c.clone()){
                    Ok(())=>{self.apply_case(c,None,None);self.status="Reviewed target saved as an independent case. Run calculation explicitly.".into();}
                    Err(e)=>self.status=e,
                }
            }
            Ok(Finished::CaseActivated(a))=>self.apply_case(a.case,a.report,a.notice),
            Ok(Finished::CaseCalculated(c))=>{
                if let Some(case)=self.project.casebook.cases.iter_mut().find(|a|a.directory==c.id){
                    case.result=Some(c.result);
                    self.project.record_report(c.report);self.finish_report();
                    self.status="Case calculation archived independently. Review results and save the project.".into();
                }else{self.status="Case no longer exists in project; report file retained.".into();}
            }
            Ok(Finished::SpatialReview(d))=>{
                self.spatial_draft=Some(d);self.spatial_confirmed=false;self.page=Page::Target;self.show_report=false;self.show_native=false;
                self.status="Spatial draft request prepared from audited mobility and axial cases.".into();
            }
            Ok(Finished::SpatialAttachment(a))=>self.apply_joint_attachment(Job::DraftSpatial,Phase::Draft,a),
            Ok(Finished::JointReview(d))=>{
                self.joint_draft=Some(d);self.joint_confirmed=false;self.goal=Goal::Joint;self.page=Page::Target;self.show_report=false;self.show_native=false;self.show_pose=false;
                self.status="Mixed model candidate prepared; confirm coordinates, diameter bindings and projected clearance requirements.".into();
            }
            Ok(Finished::JointAttachment(a))=>self.apply_joint_attachment(Job::JointFit,Phase::Analysis,a),
            Ok(Finished::JointProcess(d))=>{
                self.joint_process=Some(d);self.process_confirmed=false;self.page=Page::Report;self.status="External joint record packet checked; confirm source scope before attachment.".into();
            }
            Ok(Finished::JointPolicy(policy))=>{
                self.shared_policy=Some(policy);self.policy_route=Job::OptimizeJointFit;self.policy_confirmed=false;self.goal=Goal::Joint;self.page=Page::Optimize;self.show_report=false;
                self.status="Joint allocation policy template prepared in actual variable units and order.".into();
            }
            Ok(Finished::JointPolicyAttachment(a))=>self.apply_joint_attachment(Job::OptimizeJointFit,Phase::Optimization,a),
            Ok(Finished::SharedPolicy(policy))=>{
                self.shared_policy=Some(policy);self.policy_route=Job::OptimizeShared;self.policy_confirmed=false;self.goal=Goal::SharedAxial;self.page=Page::Optimize;self.show_report=false;self.show_native=false;
                self.status="Allocation template prepared in solver variable order. Enter sourced manufacturing bounds and cost data.".into();
            }
            Ok(Finished::SharedPolicyAttachment(a))=>{
                if a.paths.len()!=Job::OptimizeShared.roles().len(){self.status="Allocation attachment schema mismatch".into();return}
                self.invalidate_report();self.project.jobs.insert(Job::OptimizeShared,a.paths);
                self.goal=Goal::SharedAxial;self.page=Page::Optimize;self.job=Job::OptimizeShared;self.family=Job::OptimizeShared.family();self.show_report=false;
                self.status=format!("Reviewed allocation policy attached from {}. Calculate proposal explicitly.",a.directory.display());
            }
            Ok(Finished::SharedDraft(draft))=>{
                self.shared_draft=Some(draft);self.shared_reviewer.clear();self.shared_source.clear();self.shared_confirmed=false;
                self.page=Page::Target;self.show_report=false;self.show_native=false;self.show_pose=false;
                self.status="Shared variable candidates prepared; review identities and any conflicts.".into();
            }
            Ok(Finished::SharedAttachment(a))=>{
                if a.paths.len()!=Job::Shared.roles().len(){self.status="Shared scenario attachment mismatch".into();return}
                self.invalidate_report();self.project.casebook.active=None;
                self.project.jobs.insert(Job::Shared,a.paths);
                self.goal=Goal::SharedAxial;self.phase=Phase::Analysis;self.page=Page::Analyze;self.job=Job::Shared;self.family=Job::Shared.family();self.show_report=false;
                self.status=format!("Reviewed shared scenario attached from {}. Run existing shared calculation explicitly.",a.directory.display());
            }
            Ok(Finished::CaseSummary(v))=>{
                self.case_summary=Some(v);self.show_case_summary=true;self.show_report=true;self.show_native=false;self.page=Page::Report;
                self.status="Reviewed case summary refreshed; counts are independent, not joint yield.".into();
            }
            Ok(Finished::RiskReview(v))=>{
                self.risk_review=Some(v);self.risk_row=0;self.page=Page::Report;self.show_report=true;self.show_native=false;self.show_case_summary=false;
                self.status="Risk and knowledge evidence refreshed. No specifications or semantic labels changed.".into();
            }
            Ok(Finished::SensitivityReview(v))=>{
                self.sensitivity_review=Some(v);self.sensitivity_row=0;self.page=Page::Report;self.show_report=true;self.show_native=false;self.show_case_summary=false;
                self.status="Local dimensional conflict screening refreshed; no specifications or production records modified.".into();
            }
            Ok(Finished::GdtMatrix(v))=>{
                self.status=format!("Matrix archive content matched: {}. Review only.",v.path.display());
                self.gdt_matrix=Some(v);self.matrix_frontier_only=false;self.matrix_row=0;self.page=Page::Report;self.show_report=true;self.show_native=false;self.show_case_summary=false;
            }
            Ok(Finished::GdtHandoff(c))=>{
                self.project.casebook.active=None;
                self.project.jobs.insert(c.job,c.paths);
                self.job=c.job;self.family=c.job.family();
                self.project.record_report(c.report);self.finish_report();
                self.status=format!("{} completed; handoff archive: {}. Calculation only, not engineering release.",c.job.label(),c.directory.display());
            }
            Ok(Finished::CaseExport(p))=>self.status=format!("Exported refreshed engineering evidence {}",p.display()),
            Ok(Finished::Overview(v))=>{self.overview=Some(v);self.status="Evidence inventory refreshed; current means source stamps matched, not engineering approval.".into();}
            Ok(Finished::Guided(reports))=>{
                let count=reports.len();for r in reports{self.project.record_report(r);}
                self.status=format!("{count} workflow stages completed; inspect evidence and limitations.");
                self.finish_report();
            }
            Ok(Finished::Report(r))=>{
                self.status=format!("{} completed. Review result and limitations.",r.job.label());self.project.record_report(r);
                self.finish_report();
            }
            Ok(Finished::Native(c))=>{self.status=format!("Native check: {}",c.summary.status);self.project.native_check=Some(c);self.native_current=true;self.native_pair=None;self.native_index=0;self.show_native=true;self.show_report=false;},
            Ok(Finished::Selection(d))=>{self.status=if d.path.is_some(){"Nominal dimension and candidate path created; not approved.".into()}else{format!("Nominal annotation only: {}",d.path_error.as_deref().unwrap_or("no path"))};self.dimension=Some(d);self.show_report=false;}
            Err(e)=>{self.status=e;self.report_current=false;self.native_current=false;self.native_pair=None;}
        }
    }
    fn apply_joint_attachment(&mut self,job:Job,phase:Phase,a:joint_review::Attachment){
        if a.paths.len()!=job.roles().len(){self.status="Joint attachment schema mismatch".into();return}
        self.invalidate_report();self.project.casebook.active=None;self.project.jobs.insert(job,a.paths);
        self.goal=Goal::Joint;self.phase=if phase==Phase::Optimization{Phase::Analysis}else{phase};self.job=job;self.family=job.family();self.page=if phase==Phase::Optimization{Page::Optimize}else{Page::Analyze};self.show_report=false;
        self.status=format!("{} request attached from {}. Run explicitly.",job.label(),a.directory.display());
    }
    fn apply_case(&mut self,c:Case,report:Option<Report>,notice:Option<String>){
        let job=c.job;
        self.invalidate_report();
        self.project.jobs.insert(job,c.paths());
        self.project.casebook.active=Some(c.directory.clone());
        self.goal=if job==Job::ApprovedAxial{Goal::Axial}else{Goal::Radial};
        self.phase=Phase::Analysis;self.job=job;self.family=job.family();self.page=Page::Analyze;
        self.show_report=false;self.acknowledged=false;
        self.status=notice.unwrap_or_else(||format!("Opened reviewed target {}",c.label));
        if let Some(r)=report{self.project.record_report(r);self.finish_report();}
    }
    fn finish_report(&mut self){self.gdt_matrix=None;self.sensitivity_review=None;self.risk_review=None;
        self.joint_process=None;self.process_confirmed=false;
        self.spatial_draft=None;self.joint_draft=None;self.spatial_confirmed=false;self.joint_confirmed=false;
        self.shared_policy=None;self.policy_confirmed=false;
        self.shared_draft=None;self.shared_confirmed=false;
        self.case_summary=None;self.show_case_summary=false;self.candidate_review=None;
        self.overview=None;
        if self.project.native_check.as_ref().is_some_and(|c|c.scope!=wb::NativeScope::Nominal){self.native_current=false;self.native_pair=None;}
        self.show_native=false;self.report_current=self.project.report.is_some();self.refresh_pose_preview();
        self.report_item=0;self.report_section=0;self.network_state=network::State::default();
        self.editor.clear();self.editor_title.clear();self.show_report=true;self.page=Page::Report;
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
        self.start(ctx,move||{let(files,g,origin)=wb::import_step_traced(&p,&step,&dir,&rev)?;Ok(Finished::Imported(files,g,origin))});
    }
    fn tree(&mut self,ui:&mut egui::Ui){
        ui.heading("Assembly");
        ui.text_edit_singleline(&mut self.face_filter).on_hover_text("Filter occurrence or topology ID");
        let Some(g)=&self.geometry else{ui.label("No geometry loaded.");return};
        ui.label(format!("{} analytic · {} reviewed parametric",g.scene.faces.len(),g.parametric_patches.len()));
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
            if !g.parametric_patches.is_empty(){
                ui.collapsing("Reviewed parametric faces",|ui|{
                    for p in &g.parametric_patches{
                        if count>=10_000{ui.label("Use filter for remaining faces.");break}
                        let label=format!("{} #{}",p.key.occurrence_key,p.key.topology_id);
                        if !filter.is_empty()&&!label.to_lowercase().contains(&filter){continue}
                        count+=1;
                        let kind=match &p.patch.surface{
                            tolerance_drafton_bridge::parametric::Surface::Cone{..}=>"Cone",
                            tolerance_drafton_bridge::parametric::Surface::Sphere{..}=>"Sphere",
                            tolerance_drafton_bridge::parametric::Surface::Torus{..}=>"Torus",
                            tolerance_drafton_bridge::parametric::Surface::Nurbs{..}=>"NURBS",
                        };
                        if ui.selectable_label(self.selected.as_ref()==Some(&p.key),format!("{kind} {label}")).clicked(){
                            self.selected=Some(p.key.clone());self.show_pose=false;self.show_shaded=false;
                        }
                    }
                });
            }
        });
    }
    fn target_tools(&mut self,ui:&mut egui::Ui){
        ui.heading("Select dimension faces");
        let plane_selected=self.geometry.as_ref().zip(self.selected.as_ref()).is_some_and(|(g,k)|g.scene.faces.iter().any(|f|&f.key==k&&matches!(&f.surface,AnalyticSurface::Plane(_))));
        ui.horizontal(|ui|{
            if ui.add_enabled(plane_selected,egui::Button::new("Set start")).clicked(){self.start_face=self.selected.clone();self.dimension=None;}
            if ui.add_enabled(plane_selected,egui::Button::new("Set end")).clicked(){self.end_face=self.selected.clone();self.dimension=None;}
            if ui.small_button("Clear").clicked(){self.start_face=None;self.end_face=None;self.dimension=None;}
        });
        for (label,k) in [("Start",&self.start_face),("End",&self.end_face)]{
            if let Some(k)=k{if ui.selectable_label(self.selected.as_ref()==Some(k),format!("{label}: {} #{}",k.occurrence_key,k.topology_id)).clicked(){self.selected=Some(k.clone())}}else{ui.label(format!("{label}: not selected"));}
        }
        if ui.checkbox(&mut self.reverse_dimension,"Reverse direction").changed(){self.dimension=None;}
        ui.label("Functional target source / intent");if ui.text_edit_singleline(&mut self.target_source).changed(){self.dimension=None;}
        if ui.add_enabled(self.start_face.is_some()&&self.end_face.is_some()&&!self.target_source.trim().is_empty(),egui::Button::new("Create nominal chain")).clicked(){
            let a=self.start_face.clone().unwrap();let b=self.end_face.clone().unwrap();let reverse=self.reverse_dimension;let source=self.target_source.clone();let p=self.project.clone();let ctx=ui.ctx().clone();self.dimension=None;
            self.start(&ctx,move||wb::selected_target(&p,&a,&b,reverse,&source).map(Finished::Selection));
        }
        if let Some(d)=&self.dimension{
            ui.label(format!("Nominal: {:+.6} mm",d.annotation.nominal_mm));
            if d.annotation.support_only{ui.small("Support-only dimension witness; no finite overlap certified.");}
            if let Some(path)=&d.path{ui.label(format!("{} nominal chain edges",path.edges.len()));}else{ui.small(d.path_error.as_deref().unwrap_or("No path"));}
            if ui.button("Export target JSON").clicked(){match serde_json::to_value(&d.target).map_err(|e|e.to_string()).and_then(|v|save_json("target.json",&v)){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}}
            if ui.button("Save AI axial request").clicked(){match save_json("selected-target-request.json",&d.draft_request){
                Ok(Some(p))=>{self.job=Job::DraftAxial;self.goal=Goal::Axial;self.phase=Phase::Draft;self.page=Page::Analyze;self.family=self.job.family();self.acknowledged=false;self.project.args_mut(self.job)[0]=p;self.status="Selected target request attached. Choose model, catalog and context.".into();self.project.invalidate();self.report_current=false;self.overview=None;self.native_current=false;self.native_pair=None;},
                Ok(None)=>{},Err(e)=>self.status=e}}
        }
        if let Some(key)=&self.project.document_key{
            if ui.button("Create unified AI request").clicked(){
                // These are explicit search budgets, not manufacturing tolerances or functional limits.
                let targets=self.dimension.as_ref().and_then(|d|d.draft_request["targets"].as_array()).cloned().unwrap_or_default();
                let request=serde_json::json!({"document_key":key,"network":{"max_edges":20000,"max_cycles":128,"max_cycle_length":128},
                    "gap_policy":{"document_key":key,"min_gap_mm":0.001,"max_gap_mm":100.0,"min_overlap_mm2":0.01,
                    "max_pair_checks":200000,"max_path_checks":32,"max_targets":20},
                    "radial":{"document_key":key,"max_targets":50},"explicit_targets":targets});
                self.editor=serde_json::to_string_pretty(&request).unwrap_or_default();self.editor_title="auto-model-request.json".into();
                match save_json("auto-model-request.json",&request){
                    Ok(Some(p))=>{self.job=Job::AutoModel;self.goal=Goal::Unified;self.phase=Phase::Draft;self.page=Page::Analyze;self.family=self.job.family();self.acknowledged=false;self.project.args_mut(self.job)[0]=p;self.status="AI request attached (search budgets only). Review JSON and attach ranked model and catalogs.".into();self.project.invalidate();self.report_current=false;self.overview=None;self.candidate_review=None;self.native_current=false;self.native_pair=None;},
                    Ok(None)=>{},Err(e)=>self.status=e
                }
            }
            ui.small("Unified request defaults are editable search bounds, not tolerance requirements.");
        }
    }
    fn refresh_case_summary(&mut self,ui:&mut egui::Ui){
        let p=self.project.clone();let ctx=ui.ctx().clone();
        self.case_summary=None;
        self.start(&ctx,move||Ok(Finished::CaseSummary(casebook::summarize(&p))));
    }
    fn case_summary_ui(&mut self,ui:&mut egui::Ui){
        ui.heading("Independent reviewed target results");
        ui.horizontal_wrapped(|ui|{
            if ui.button("Refresh evidence").clicked(){self.refresh_case_summary(ui);}
            if ui.button("Export refreshed JSON").clicked(){
                if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("reviewed-case-summary.json").save_file(){
                    let p=self.project.clone();let ctx=ui.ctx().clone();
                    self.start(&ctx,move||{
                        wb::write_json(&path,&casebook::summarize(&p))?;
                        Ok(Finished::CaseExport(path))
                    });
                }
            }
            if ui.button("Current analysis report").clicked(){self.show_case_summary=false;}
        });
        let Some(summary)=&self.case_summary else{ui.label("Refresh the independent case inventory.");return};
        ui.small("Snapshot verified at refresh. External edits require another refresh.");
        ui.label(format!("Current: {} · No result: {} · Unavailable: {}",summary.current_count,summary.no_result_count,summary.unavailable_count));
        ui.label(format!("Individual worst-case checks: {} within limits · {} outside limits",summary.individual_within_limits,summary.individual_outside_limits));
        ui.small(summary.limitations);
        let mut open=None;
        egui::ScrollArea::both().show(ui,|ui|{
            egui::Grid::new("case_result_table").striped(true).show(ui,|ui|{
                for h in ["Target","State","Nominal mm","Worst interval mm","Limits mm","Lower / upper margin mm","Evidence"]{ui.strong(h);}
                ui.end_row();
                for row in &summary.cases{
                    ui.vertical(|ui|{ui.label(&row.label);ui.small(row.job.label());});
                    match &row.limits{
                        Some(m)=>{
                            ui.colored_label(if m.worst_case_pass{Color32::LIGHT_BLUE}else{Color32::YELLOW},if m.worst_case_pass{"Within individual limits"}else{"Outside individual limits"});
                            ui.label(format!("{:+.6}",m.nominal_mm));
                            ui.label(format!("[{:+.6}, {:+.6}]",m.worst_interval_mm[0],m.worst_interval_mm[1]));
                            ui.label(format!("[{:+.6}, {:+.6}]",m.acceptance_limits_mm[0],m.acceptance_limits_mm[1]));
                            ui.label(format!("{:+.6} / {:+.6}",m.lower_margin_mm,m.upper_margin_mm));
                            if ui.small_button("Open result").on_hover_text(m.interpretation).clicked(){open=Some(row.directory.clone());}
                        }
                        None=>{
                            ui.vertical(|ui|{
                                ui.label(match row.state{casebook::ResultState::NoResult=>"No result",casebook::ResultState::Unavailable=>"Unavailable",casebook::ResultState::Current=>"No metrics"});
                                if let Some(reason)=&row.reason{ui.small(reason);}
                            });
                            for _ in 0..5{ui.label("—");}
                        }
                    }
                    ui.end_row();
                }
            });
        });
        if let Some(id)=open{
            let p=self.project.clone();let ctx=ui.ctx().clone();
            self.start(&ctx,move||casebook::activate(&p,&id).map(Finished::CaseActivated));
        }
    }
    fn prepare_joint_policy(&mut self,ui:&mut egui::Ui){
        let p=self.project.clone();let ctx=ui.ctx().clone();self.shared_policy=None;self.policy_confirmed=false;
        self.start(&ctx,move||joint_review::prepare_policy(&p).map(Finished::JointPolicy));
    }
    fn risk_review_controls(&mut self,ui:&mut egui::Ui){
        if !wb::risk_review::available(&self.project){return}
        let mut refresh=false;let mut export=false;
        ui.collapsing("Risk, knowledge and semantic review evidence",|ui|{
            ui.small("Links current reviewed target witnesses to separately supplied knowledge and measured capability. No causal attribution or automatic limits.");
            if ui.button("Refresh risk evidence").clicked(){refresh=true;}
            if ui.button("Export risk and knowledge review").clicked(){export=true;}
        });
        if refresh{
            let p=self.project.clone();let ctx=ui.ctx().clone();self.risk_review=None;
            self.start(&ctx,move||wb::risk_review::build(&p).map(Finished::RiskReview));
        }else if export{
            if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("risk-knowledge-review.json").save_file(){
                let p=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{let v=wb::risk_review::build(&p)?;wb::write_json(&path,&v)?;Ok(Finished::CaseExport(path))});
            }
        }
    }
    fn risk_review_view(&mut self,ui:&mut egui::Ui){
        let Some(v)=&self.risk_review else{return};
        let mut close=false;let mut face=None;
        ui.horizontal(|ui|{ui.heading("Risk and knowledge evidence");if ui.small_button("Close").clicked(){close=true;}});
        ui.small("Snapshot checked at refresh. Model sample risk, actual measurement capability and rule suggestions are distinct.");
        let metric=|x:&Value|x.as_f64().map(|n|format!("{n:.5}")).unwrap_or_else(||"—".into());
        ui.label(format!("Joint pass shortfall: {} · unresolved excess: {}",metric(&v["joint_risk"]["joint_pass_shortfall"]),metric(&v["joint_risk"]["unknown_fraction_excess"])));
        if let Some(rows)=v["targets"].as_array(){
            egui::ComboBox::from_id_salt("risk_target_review").selected_text(rows.get(self.risk_row).and_then(|r|r["measurement_id"].as_str()).unwrap_or("Select target")).show_ui(ui,|ui|{
                for (i,r) in rows.iter().enumerate(){ui.selectable_value(&mut self.risk_row,i,r["measurement_id"].as_str().unwrap_or(""));}
            });
            if let Some(r)=rows.get(self.risk_row){
                let q=&r["risk"];
                ui.label(format!("Functional limits {} … {} mm",metric(&r["functional_limits_mm"][0]),metric(&r["functional_limits_mm"][1])));
                ui.small(r["functional_source"].as_str().unwrap_or(""));
                ui.label(format!("Finite sample pass bounds {} … {} · required {}",metric(&q["pass_fraction_bounds"][0]),metric(&q["pass_fraction_bounds"][1]),metric(&q["required_pass_fraction"])));
                if let Some(flags)=q["risk_flags"].as_array(){for f in flags{ui.colored_label(Color32::YELLOW,f.as_str().unwrap_or("Risk flag"));}}
                let measured=&q["measured_capability"];
                if measured.is_object(){
                    ui.collapsing("Separate measured capability",|ui|{
                        ui.label(format!("Subgroups {} · measured records {}",measured["subgroup_count"],measured["sample_count"]));
                        ui.label(format!("Cp {} · Cpk {} · Pp {} · Ppk {}",metric(&measured["cp_cpk"]["spread"]),metric(&measured["cp_cpk"]["centered"]),metric(&measured["pp_ppk"]["spread"]),metric(&measured["pp_ppk"]["centered"])));
                        ui.small(measured["status"].as_str().unwrap_or(""));
                        ui.small(measured["source"].as_str().unwrap_or(""));
                    });
                }else{ui.small("No separately supplied measured capability for this target.");}
                if let Some(s)=r["direct_witness_face_knowledge"].as_array(){
                    ui.collapsing(format!("Native witness rule suggestions ({})",s.len()),|ui|{
                        ui.small("Feature characteristic limits do not equal functional target limits; independent engineering confirmation required.");
                        for item in s{
                            ui.label(format!("{} · {}",item["id"].as_str().unwrap_or(""),item["status"].as_str().unwrap_or("")));
                            ui.small(format!("Characteristic nominal: {} {}",metric(&item["nominal_characteristic"]),item["characteristic_unit"].as_str().unwrap_or("")));
                            ui.small(format!("Suggested characteristic limits {} … {}",metric(&item["suggested_absolute_size_limits"][0]),metric(&item["suggested_absolute_size_limits"][1])));
                            ui.small(format!("Rule: {} · {}",item["standard_rule"]["source"]["document"].as_str().unwrap_or(""),item["standard_rule"]["source"]["clause_or_table"].as_str().unwrap_or("")));
                        }
                    });
                }
                let mut faces=Vec::new();let mut budget=256;face_keys(&r["witnesses"],&mut faces,&mut budget);
                for f in faces{
                    let exists=self.project.document_key.as_deref()==v["document_key"].as_str()&&self.geometry.as_ref().is_some_and(|g|
                        g.scene.faces.iter().any(|p|p.key==f)||g.parametric_patches.iter().any(|p|p.key==f));
                    if ui.add_enabled(exists,egui::Button::new(format!("Locate witness {} #{}",f.occurrence_key,f.topology_id))).clicked(){face=Some(f);}
                }
            }
        }
        let sem=&v["semantic_context"];
        ui.small(format!("AI review context: {}",sem["status"].as_str().unwrap_or("unavailable")));
        if sem["model_id"].is_string(){ui.small(format!("Reviewed model: {} · reviewer: {} · deferred feedback: {}",sem["model_id"].as_str().unwrap_or(""),sem["reviewer"].as_str().unwrap_or(""),sem["feedback_context"]["deferred"].as_u64().map(|n|n.to_string()).unwrap_or_else(||"—".into())));}
        ui.small("Use the reviewed engineering model edit handoff to propose independently evidenced changes; prior risk results do not transfer to a revised model.");
        if let Some(f)=face{self.selected=Some(f);self.show_report=false;self.show_native=false;self.show_pose=false;}
        if close{self.risk_review=None;}
        ui.separator();
    }
    fn sensitivity_review_controls(&mut self,ui:&mut egui::Ui){
        if !wb::sensitivity_review::available(&self.project){return}
        let mut refresh=false;let mut export=false;
        ui.collapsing("Dimensional sensitivity and target conflicts",|ui|{
            ui.small("Uses stable nominal dimensional derivatives within the reviewed probe. Unstable or missing probes remain unresolved.");
            if ui.button("Refresh local target conflict review").clicked(){refresh=true;}
            if ui.button("Export dimensional review evidence").clicked(){export=true;}
            ui.small("For explicit nonlinear follow-up, use the reviewed offset case handoff. No automatic tolerance or cost change.");
        });
        if refresh{
            let p=self.project.clone();let ctx=ui.ctx().clone();self.sensitivity_review=None;
            self.start(&ctx,move||wb::sensitivity_review::build(&p).map(Finished::SensitivityReview));
        }else if export{
            if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("dimensional-conflict-review.json").save_file(){
                let p=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{let v=wb::sensitivity_review::build(&p)?;wb::write_json(&path,&v)?;Ok(Finished::CaseExport(path))});
            }
        }
    }
    fn sensitivity_review_view(&mut self,ui:&mut egui::Ui){
        let Some(v)=&self.sensitivity_review else{return};
        let mut close=false;let mut face=None;
        ui.horizontal(|ui|{ui.heading("Local dimensional conflict review");if ui.small_button("Close").clicked(){close=true;}});
        ui.small("Single-variable linear screen within the original probe, other offsets held nominal. Inputs checked at refresh; not a nonlinear feasibility proof.");
        let interval=|x:&Value|match (x[0].as_f64(),x[1].as_f64()){(Some(a),Some(b))=>format!("[{a:+.6}, {b:+.6}]"),_=>"—".into()};
        if let Some(vars)=v["variables"].as_array(){
            egui::ComboBox::from_id_salt("sensitivity_review_var").selected_text(vars.get(self.sensitivity_row).and_then(|q|q["variable_id"].as_str()).unwrap_or("Select variable")).show_ui(ui,|ui|{
                for (i,q) in vars.iter().enumerate(){ui.selectable_value(&mut self.sensitivity_row,i,q["variable_id"].as_str().unwrap_or(""));}
            });
            if let Some(q)=vars.get(self.sensitivity_row){
                let unit=q["unit"].as_str().unwrap_or("");
                ui.label(format!("Probe: {} {} · known intersection: {} {}",interval(&q["probe_interval"]),unit,interval(&q["known_intersection"]),unit));
                let status=match q["status"].as_str().unwrap_or(""){
                    "fixed_zero_interval_not_adjustable"=>"Fixed variable, not adjustable",
                    "unprobed_no_advice"=>"Not probed; no adjustment advice",
                    "one_or_more_targets_no_linear_offset_in_probe"=>"One or more targets have no linear offset in the probe",
                    "known_targets_disjoint_in_single_variable_probe"=>"Known target intervals are disjoint",
                    "partial_screen_unresolved_targets"=>"Partial screen; unresolved targets remain",
                    "local_single_variable_interval_for_review"=>"Local interval available for engineering review",
                    _=>"Unresolved screen",
                };
                ui.label(status);
                let action=match q["review_action"].as_str().unwrap_or(""){
                    "retain_fixed_variable"=>"Retain the fixed variable.",
                    "review_probe_coverage_before_any_adjustment"=>"Review probe coverage before proposing an adjustment.",
                    "review_nominal_geometry_and_multiple_variables_with_nonlinear_solver"=>"Review nominal geometry and multiple variables with the nonlinear solver.",
                    "choose_explicit_offset_vector_for_independent_nonlinear_recalculation"=>"Choose an explicit offset vector for independent nonlinear recalculation.",
                    _=>"Review source evidence.",
                };
                ui.small(action);
                ui.label(format!("Unresolved targets: {} · independently unreachable in probe: {}",q["unresolved_targets"].as_u64().unwrap_or(0),q["independently_unreachable_targets"].as_u64().unwrap_or(0)));
                if let Some(targets)=q["target_results"].as_array(){
                    egui::Grid::new("sensitivity_conflict_grid").striped(true).show(ui,|ui|{
                        for t in ["Dimensional target","Nominal status","Local offset interval"]{ui.strong(t);}ui.end_row();
                        for t in targets{
                            ui.label(t["measurement_id"].as_str().unwrap_or(""));
                            ui.label(t["nominal_condition"].as_str().unwrap_or(""));
                            ui.label(interval(&t["linear_offset_interval"]));ui.end_row();
                        }
                    });
                }
                if let Some(conflicts)=q["pair_conflicts"].as_array(){
                    for c in conflicts{ui.colored_label(Color32::YELLOW,format!("Disjoint local intervals: {} / {}",c["first_measurement_id"].as_str().unwrap_or(""),c["second_measurement_id"].as_str().unwrap_or("")));}
                }
                let metric=|x:&Value|x.as_f64().map(|n|format!("{n:+.6}")).unwrap_or_else(||"—".into());
                let contribution=&v["process_contribution_context"];
                if contribution["status"].as_str()==Some("same_probe_model_external_process_context_only"){
                    ui.collapsing("External process: signed variable contribution",|ui|{
                        ui.small(format!("In-domain records: {} · outside domain: {}",contribution["in_box_records"].as_u64().unwrap_or(0),contribution["outside_records"].as_u64().unwrap_or(0)));
                        ui.small("Separate empirical population; signed covariance terms are not per-face or process cost shares.");
                        if let Some(targets)=contribution["targets"].as_array(){
                            egui::Grid::new("sensitivity_contribution_context").striped(true).show(ui,|ui|{
                                for label in ["Target","Slope mm/unit","Signed variance mm²","Signed share"]{ui.strong(label);}ui.end_row();
                                for t in targets{
                                    if let Some(c)=t["contributions"].as_array().and_then(|a|a.iter().find(|c|c["variable_id"].as_str()==q["variable_id"].as_str())){
                                        ui.label(t["measurement_id"].as_str().unwrap_or(""));
                                        ui.label(metric(&c["slope_mm_per_unit"]));
                                        ui.label(metric(&c["signed_variance_mm2"]));
                                        ui.label(metric(&c["signed_share"]));ui.end_row();
                                    }
                                }
                            });
                        }
                    });
                }
                let route=&v["route_record_context"];
                if route["status"].as_str()==Some("same_model_dimensional_record_context_only"){
                    ui.collapsing("Observed routes: dimensional target outcomes",|ui|{
                        ui.small("Same dimensional model, different explicit offsets from the nominal probes. Not a variable-level causal attribution.");
                        if let Some(routes)=route["routes"].as_array(){
                            for r in routes{
                                ui.strong(r["route_id"].as_str().unwrap_or(""));
                                ui.small(format!("Records: {} · unrepresented: {}",r["record_count"].as_u64().unwrap_or(0),r["unrepresented_records"].as_u64().unwrap_or(0)));
                                if let Some(targets)=r["dimensional_targets"].as_array(){
                                    for t in targets{
                                        ui.label(format!("{} · pass bounds {} · required lower {}",t["id"].as_str().unwrap_or(""),interval(&t["pass_fraction_bounds"]),metric(&t["required_pass_fraction"])));
                                        ui.small(format!("Pass {} · observed failure {} · unknown {} · numerical estimate {}",
                                            t["count"]["pass"].as_u64().unwrap_or(0),t["count"]["observed_failure"].as_u64().unwrap_or(0),
                                            t["count"]["unknown"].as_u64().unwrap_or(0),t["count"]["numerical_estimate"].as_u64().unwrap_or(0)));
                                    }
                                }
                            }
                        }
                    });
                }
                let mut faces=Vec::new();let mut budget=256;face_keys(&q["bound_faces"],&mut faces,&mut budget);
                for f in faces{
                    let exists=self.project.document_key.as_deref()==v["document_key"].as_str()&&self.geometry.as_ref().is_some_and(|g|
                        g.scene.faces.iter().any(|p|p.key==f)||g.parametric_patches.iter().any(|p|p.key==f));
                    if ui.add_enabled(exists,egui::Button::new(format!("Locate binding {} #{}",f.occurrence_key,f.topology_id))).clicked(){face=Some(f);}
                }
            }
        }
        ui.small(format!("Route context: {}",v["route_record_context"]["status"].as_str().unwrap_or("unavailable")));
        ui.small(format!("External process contribution: {}",v["process_contribution_context"]["status"].as_str().unwrap_or("unavailable")));
        if let Some(f)=face{self.selected=Some(f);self.show_report=false;self.show_native=false;self.show_pose=false;}
        if close{self.sensitivity_review=None;}
        ui.separator();
    }
    fn gdt_matrix_controls(&mut self,ui:&mut egui::Ui){
        use wb::gdt_matrix as matrix;
        let available=matrix::available(&self.project);
        let mut export=false;let mut run=false;let mut open=false;
        ui.collapsing("Specification and route comparison",|ui|{
            ui.small("Individual zones only. Compare the same route observations under reviewed base-zone limits. Original costs and records remain fixed.");
            if available{
                if ui.button("Export matrix candidate selection").clicked(){export=true;}
                if ui.button("Calculate reviewed candidate matrix").clicked(){run=true;}
                ui.small("Select 1–8 evaluated candidates in the exported JSON. The original specification is included automatically.");
            }
            if ui.button("Open archived matrix").clicked(){open=true;}
        });
        if export{
            if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("gdt-matrix-selection.json").save_file(){
                let p=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{wb::write_json(&path,&matrix::selection(&p)?)?;Ok(Finished::CaseExport(path))});
            }
        }else if run{
            if let Some(path)=pick_json(){
                if let Some(parent)=rfd::FileDialog::new().set_title("Select matrix archive parent directory").pick_folder(){
                    let p=self.project.clone();let ctx=ui.ctx().clone();self.gdt_matrix=None;
                    self.start(&ctx,move||{let output=matrix::calculate(&p,&path,&parent)?;matrix::review(&p,&output).map(Finished::GdtMatrix)});
                }
            }
        }else if open{
            if let Some(path)=pick_json(){let p=self.project.clone();let ctx=ui.ctx().clone();self.gdt_matrix=None;
                self.start(&ctx,move||matrix::review(&p,&path).map(Finished::GdtMatrix));}
        }
    }
    fn gdt_matrix_view(&mut self,ui:&mut egui::Ui){
        let Some(v)=&self.gdt_matrix else{return};
        let mut close=false;let mut selected_face=None;
        ui.horizontal(|ui|{ui.heading("Specification × route evidence");if ui.small_button("Close").clicked(){close=true;}});
        ui.small(format!("Archived revision: {}",v.document_key));
        if !v.archive_matches_active_geometry{ui.colored_label(Color32::YELLOW,"Archive geometry does not match the active loaded model. Historical review only.");}
        ui.small("Content checks matched when opened; not a signature or engineering approval. Pooled specification screening is separate from route eligibility.");
        ui.checkbox(&mut self.matrix_frontier_only,"Show eligible Pareto frontier only");
        let unit=v.summary["cost_unit"].as_str().unwrap_or("");
        let metric=|x:&Value|x.as_f64().map(|n|format!("{n:.5}")).unwrap_or_else(||"—".into());
        if let Some(rows)=v.summary["rows"].as_array(){
            ui.label(format!("{} specification/route combinations",rows.len()));
            egui::ScrollArea::horizontal().show(ui,|ui|{
                egui::Grid::new("gdt_matrix_grid").striped(true).show(ui,|ui|{
                    for title in ["Specification","Route","Pass lower / upper","Unresolved","Objective","Spec change","Status"]{ui.strong(title);}ui.end_row();
                    for (i,r) in rows.iter().enumerate(){
                        let frontier=r["nondominated_among_eligible"].as_bool()==Some(true);
                        if self.matrix_frontier_only&&!frontier{continue}
                        if ui.selectable_label(self.matrix_row==i,r["specification_id"].as_str().unwrap_or("")).clicked(){self.matrix_row=i;}
                        ui.label(r["route_id"].as_str().unwrap_or(""));
                        ui.label(format!("{} / {}",metric(&r["pass_fraction_bounds"][0]),metric(&r["pass_fraction_bounds"][1])));
                        ui.label(metric(&r["unknown_fraction"]));ui.label(format!("{} {}",metric(&r["objective_value"]),unit));
                        ui.label(metric(&r["weighted_absolute_change"]));
                        if frontier{ui.colored_label(Color32::GREEN,"Eligible frontier");}
                        else if r["eligible_for_frontier"].as_bool()==Some(true){ui.label("Eligible");}
                        else{ui.colored_label(Color32::YELLOW,"Not eligible");}ui.end_row();
                    }
                });
            });
        }
        if let Some(detail)=v.diagnostics.get(self.matrix_row){
            ui.separator();
            ui.strong(format!("{} / {}",detail["specification_id"].as_str().unwrap_or(""),detail["route_id"].as_str().unwrap_or("")));
            if detail["nominal_dimensional_failure"].as_bool()==Some(true){ui.colored_label(Color32::YELLOW,"Nominal dimensional limits not met");}
            if detail["objective_unavailable"].as_bool()==Some(true){ui.colored_label(Color32::YELLOW,"Conservative cost objective unavailable");}
            if detail["within_reviewed_specification_bounds"].as_bool()==Some(false){ui.colored_label(Color32::YELLOW,"Outside reviewed specification bounds");}
            ui.label(format!("Joint lower-bound shortfall: {} · unresolved fraction excess: {}",metric(&detail["joint_lower_bound_shortfall"]),metric(&detail["unknown_fraction_excess"])));
            ui.small(format!("Pooled specification policy: {}",detail["pooled_specification_policy_status"].as_str().unwrap_or("")));
            if let Some(targets)=detail["targets"].as_array(){
                for t in targets{
                    let short=t["lower_bound_shortfall"].as_f64();
                    ui.collapsing(format!("{} · {} · lower {}",t["kind"].as_str().unwrap_or(""),t["id"].as_str().unwrap_or(""),metric(&t["pass_fraction_bounds"][0])),|ui|{
                        ui.label(format!("Required lower: {} · shortfall: {}",metric(&t["required_pass_fraction"]),metric(&t["lower_bound_shortfall"])));
                        if short.is_some_and(|x|x>0.0){ui.colored_label(Color32::YELLOW,"Target finite policy not met");}
                        let mut faces=Vec::new();let mut budget=256;face_keys(&t["faces"],&mut faces,&mut budget);
                        if v.archive_matches_active_geometry{
                            for f in faces{
                                let exists=self.geometry.as_ref().is_some_and(|g|g.scene.faces.iter().any(|p|p.key==f)||g.parametric_patches.iter().any(|p|p.key==f));
                                if ui.add_enabled(exists,egui::Button::new(format!("Locate {} #{}",f.occurrence_key,f.topology_id))).clicked(){selected_face=Some(f);}
                            }
                        }
                    });
                }
            }
        }
        ui.small("Finite recorded cases only. Specification preference weights are not monetary costs. No production yield or approval.");
        if let Some(f)=selected_face{self.selected=Some(f);self.show_report=false;self.show_native=false;self.show_pose=false;}
        if close{self.gdt_matrix=None;}
        ui.separator();
    }
    fn gdt_handoff_controls(&mut self,ui:&mut egui::Ui){
        use wb::gdt_handoff::{self,Stage};
        let stages:Vec<_>=gdt_handoff::available(&self.project).collect();
        if stages.is_empty(){return}
        let mut export:Option<Stage>=None;let mut acquire=false;let mut calculate=false;
        ui.collapsing("Reviewed analysis workflow",|ui|{
            ui.small("Reuse current source reports and exact request bytes. Geometry, cases and specifications stay locked except for the explicitly editable fields.");
            ui.menu_button("Export next reviewed handoff",|ui|{
                for category in ["Functional targets and GD&T","AI semantic review","Knowledge and engineering revision","Sensitivity and follow-up","Dimensional process allocation","Quality, capability and replay","GD&T acquisition and route comparison"]{
                    if stages.iter().any(|s|s.category()==category){
                        ui.menu_button(category,|ui|{
                            for stage in stages.iter().filter(|s|s.category()==category){
                                if ui.button(format!("{} · from {}",stage.label(),stage.source().label())).clicked(){export=Some(*stage);ui.close();}
                            }
                        });
                    }
                }
            });
            if stages.contains(&Stage::Intake)&&ui.button("Export external acquisition instructions").clicked(){acquire=true;}
            ui.small("Complete only editable fields. New process hypotheses or limits require explicit evidence; missing GD&T observations stay unknown.");
            if ui.button("Run completed handoff (confirm reviewed inputs)").clicked(){calculate=true;}
            ui.small("Running evaluates the supplied evidence only. It does not approve PMI, specifications, manufacturing routes or production yield.");
        });
        if let Some(stage)=export{
            if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("gdt-reviewed-handoff.json").save_file(){
                let p=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{let draft=gdt_handoff::prepare(&p,stage)?;wb::write_json(&path,&draft)?;Ok(Finished::CaseExport(path))});
            }
        }else if acquire{
            if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("gdt-acquisition-instructions.json").save_file(){
                let p=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{let packet=gdt_handoff::acquisition_packet(&p)?;wb::write_json(&path,&packet)?;Ok(Finished::CaseExport(path))});
            }
        }else if calculate{
            if let Some(path)=pick_json(){
                if let Some(parent)=rfd::FileDialog::new().set_title("Select evidence archive parent directory").pick_folder(){
                    let p=self.project.clone();let ctx=ui.ctx().clone();
                    self.start(&ctx,move||gdt_handoff::calculate(&p,&path,&parent).map(Finished::GdtHandoff));
                }
            }
        }
    }
    fn joint_process_controls(&mut self,ui:&mut egui::Ui){
        let available=self.project.report.iter().chain(self.project.report_history.iter()).any(|r|r.job==Job::JointFit);
        if !available{return}
        let mut template=false;let mut intake=false;let mut attach=false;
        ui.collapsing("External joint manufacturing records",|ui|{
            ui.small("No predicted or synthetic observations are generated. Provide complete measured or external simulation records in the exact solver order and units.");
            if ui.button("Export blank observation contract").clicked(){template=true;}
            if ui.button("Attach external joint observation JSON").clicked(){intake=true;}
            if let Some(d)=&self.joint_process{
                ui.label(format!("{} complete records · {}",d.record_count,d.source_kind));ui.small(&d.source);
                ui.checkbox(&mut self.process_confirmed,"Confirm record provenance and scope for conditional quality analysis");
                if ui.add_enabled(self.process_confirmed,egui::Button::new("Save and attach observed joint scenario")).clicked(){attach=true;}
            }
        });
        if template{
            if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("joint-observation-template.json").save_file(){
                let p=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{let v=joint_review::observation_template(&p)?;wb::write_json(&path,&v)?;Ok(Finished::CaseExport(path))});
            }
        }else if intake{
            if let Some(path)=pick_json(){let p=self.project.clone();let ctx=ui.ctx().clone();self.joint_process=None;self.process_confirmed=false;
                self.start(&ctx,move||joint_review::process_draft(&p,&path).map(Finished::JointProcess));}
        }else if attach{
            if let (Some(parent),Some(d))=(rfd::FileDialog::new().pick_folder(),self.joint_process.clone()){
                let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_nanos()).unwrap_or(0);
                let dir=parent.join(format!("joint-observations-{clock}"));let p=self.project.clone();let ctx=ui.ctx().clone();let confirmed=self.process_confirmed;
                self.start(&ctx,move||joint_review::attach_process(&p,&d,confirmed,&dir).map(Finished::JointAttachment));
            }
        }
    }
    fn prepare_shared_policy(&mut self,ui:&mut egui::Ui){
        let p=self.project.clone();let ctx=ui.ctx().clone();self.shared_policy=None;self.policy_confirmed=false;
        self.start(&ctx,move||shared_review::prepare_policy(&p).map(Finished::SharedPolicy));
    }
    fn shared_policy_controls(&mut self,ui:&mut egui::Ui){
        let route=if self.goal==Goal::Joint{Job::OptimizeJointFit}else{Job::OptimizeShared};
        if self.policy_route!=route{self.shared_policy=None;self.policy_confirmed=false;}
        self.policy_route=route;
        let mut prepare=false;let mut attach=false;
        ui.collapsing("Reviewed allocation policy",|ui|{
            if ui.button("Prepare from current calculation").clicked(){prepare=true;}
            if let Some(policy)=self.shared_policy.as_mut(){
                ui.small("Current deviations are references, not process capability or approved new widths. The existing optimizer uses symmetric intervals and a reciprocal cost surrogate.");
                ui.label("Cost model source");let mut changed=ui.text_edit_multiline(&mut policy.cost_model_source).changed();
                for row in &mut policy.rows{
                    ui.push_id(&row.id,|ui|{
                        ui.label(format!("{} · current [{:+.6}, {:+.6}] {}",row.id,row.current_bounds[0],row.current_bounds[1],row.unit));
                        ui.label("Process/cost evidence");changed|=ui.text_edit_singleline(&mut row.source).changed();
                        for (label,value) in [("Minimum half-width (variable unit)",&mut row.min_half_width),("Maximum half-width (variable unit)",&mut row.max_half_width),("Cost coefficient",&mut row.cost_coefficient)]{
                            ui.label(label);changed|=ui.text_edit_singleline(value).changed();
                        }
                    });
                }
                if changed{self.policy_confirmed=false;}
                ui.checkbox(&mut self.policy_confirmed,"Confirm explicit cost evidence and symmetric allocation assumptions");
                let ready=shared_review::policy_value(policy);
                if let Err(e)=&ready{ui.colored_label(Color32::YELLOW,e);}
                if ui.add_enabled(ready.is_ok()&&self.policy_confirmed,egui::Button::new("Save and attach allocation policy")).clicked(){attach=true;}
            }
        });
        if prepare{if route==Job::OptimizeJointFit{self.prepare_joint_policy(ui)}else{self.prepare_shared_policy(ui)}}
        else if attach{
            if let (Some(parent),Some(policy))=(rfd::FileDialog::new().pick_folder(),self.shared_policy.clone()){
                let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_nanos()).unwrap_or(0);
                let dir=parent.join(format!("shared-allocation-{clock}"));
                let p=self.project.clone();let confirmed=self.policy_confirmed;let ctx=ui.ctx().clone();
                if route==Job::OptimizeJointFit{
                    self.start(&ctx,move||joint_review::attach_policy(&p,&policy,confirmed,&dir).map(Finished::JointPolicyAttachment));
                }else{self.start(&ctx,move||shared_review::attach_policy(&p,&policy,confirmed,&dir).map(Finished::SharedPolicyAttachment));}
            }
        }
    }
    fn joint_controls(&mut self,ui:&mut egui::Ui){
        let before=self.joint_selected.len();let p=&self.project;
        self.joint_selected.retain(|id|p.casebook.get(id).is_some_and(|c|c.result.is_some()&&p.document_key.as_ref()==Some(&c.document_key)&&c.inputs.get(..3)==Some(p.geometry_stamps.as_slice())));
        if before!=self.joint_selected.len(){self.spatial_draft=None;self.joint_draft=None;self.spatial_confirmed=false;self.joint_confirmed=false;}
        let mut audit=false;let mut prepare_spatial=false;let mut save_spatial=false;let mut prepare_joint=false;let mut save_joint=false;
        let mut axial=Vec::new();let mut radial=Vec::new();let mut changed=false;
        ui.collapsing("Joint axial / radial assembly",|ui|{
            ui.small("Use an explicitly confirmed mobility model and calculated size/axial cases. No automatic fixation or clearance requirement.");
            if ui.button("Open reviewed mobility audit task").clicked(){audit=true;}
            for c in &self.project.casebook.cases{
                if c.result.is_none()||self.project.document_key.as_ref()!=Some(&c.document_key)||c.inputs.get(..3)!=Some(self.project.geometry_stamps.as_slice()){continue}
                let mut checked=self.joint_selected.contains(&c.directory);
                if ui.checkbox(&mut checked,&c.label).changed(){
                    changed=true;if checked{self.joint_selected.insert(c.directory.clone());}else{self.joint_selected.remove(&c.directory);}
                }
                if checked{if c.job==Job::ApprovedAxial{axial.push(c.directory.clone());}else if c.job==Job::ApprovedRadial{radial.push(c.directory.clone());}}
            }
            ui.label("Explicit small-rotation domain (rad)");
            if ui.text_edit_singleline(&mut self.joint_rotation).changed(){changed=true;}
            if changed{self.spatial_draft=None;self.spatial_confirmed=false;self.joint_draft=None;self.joint_confirmed=false;}
            let rotation=self.joint_rotation.trim().parse::<f64>().ok().filter(|x|x.is_finite()&&*x>0.&&*x<=0.05);
            let audit_available=self.project.report.iter().chain(self.project.report_history.iter()).any(|r|r.job==Job::ConstraintAudit);
            if ui.add_enabled(audit_available&&(1..=64).contains(&axial.len())&&rotation.is_some(),egui::Button::new("Prepare spatial target draft")).clicked(){prepare_spatial=true;}
            if let Some(d)=&self.spatial_draft{
                ui.small("Proposed planar targets retain original axial limits; finite witnesses are calculated by the existing spatial engine.");
                for t in d.request["targets"].as_array().into_iter().flatten(){ui.label(format!("{} · {}",t["id"],t["limits_mm"]));}
                ui.checkbox(&mut self.spatial_confirmed,"Confirm these targets for spatial drafting");
                if ui.add_enabled(self.spatial_confirmed,egui::Button::new("Attach spatial draft request")).clicked(){save_spatial=true;}
            }
            let spatial_available=self.project.report.iter().chain(self.project.report_history.iter()).any(|r|r.job==Job::DraftSpatial);
            if ui.add_enabled(spatial_available&&(1..=16).contains(&radial.len()),egui::Button::new("Prepare mixed model from spatial draft + radial cases")).clicked(){prepare_joint=true;}
            if let Some(d)=self.joint_draft.as_mut(){
                for r in &d.radial_reference{ui.small(format!("{}: size-only reference {} (not projected limit)",r["id"],r["reviewed_size_only_limits_mm"]));}
                if joint_view::edit(ui,&mut d.edited,&mut self.selected){self.joint_confirmed=false;}
                let ready=joint_review::joint_ready(d);
                if let Err(e)=&ready{ui.colored_label(Color32::YELLOW,e);}
                ui.checkbox(&mut self.joint_confirmed,"Confirm joint bounded model and reviewed bindings");
                if ui.add_enabled(ready.is_ok()&&self.joint_confirmed,egui::Button::new("Attach reviewed mixed model")).clicked(){save_joint=true;}
            }
        });
        let ctx=ui.ctx().clone();
        if audit{self.job=Job::ConstraintAudit;self.family=self.job.family();self.expert=true;self.page=Page::Analyze;self.show_report=false;}
        else if prepare_spatial{
            if let Ok(rotation)=self.joint_rotation.trim().parse::<f64>(){
                self.spatial_draft=None;self.spatial_confirmed=false;
                let p=self.project.clone();self.start(&ctx,move||joint_review::spatial_draft(&p,&axial,rotation).map(Finished::SpatialReview));
            }
        }else if save_spatial{
            if let (Some(parent),Some(d))=(rfd::FileDialog::new().pick_folder(),self.spatial_draft.clone()){
                let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_nanos()).unwrap_or(0);let dir=parent.join(format!("joint-spatial-{clock}"));let confirmed=self.spatial_confirmed;
                let p=self.project.clone();self.start(&ctx,move||joint_review::attach_spatial(&p,&d,confirmed,&dir).map(Finished::SpatialAttachment));
            }
        }else if prepare_joint{
            self.joint_draft=None;self.joint_confirmed=false;
            let p=self.project.clone();self.start(&ctx,move||joint_review::joint_draft(&p,&radial).map(Finished::JointReview));
        }else if save_joint{
            if let (Some(parent),Some(d))=(rfd::FileDialog::new().pick_folder(),self.joint_draft.clone()){
                let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_nanos()).unwrap_or(0);let dir=parent.join(format!("joint-review-{clock}"));let confirmed=self.joint_confirmed;
                let p=self.project.clone();self.start(&ctx,move||joint_review::attach_joint(&p,&d,confirmed,&dir).map(Finished::JointAttachment));
            }
        }
    }
    fn shared_controls(&mut self,ui:&mut egui::Ui){
        let before=self.shared_selected.len();
        let p=&self.project;
        self.shared_selected.retain(|id|p.casebook.get(id).is_some_and(|c|c.job==Job::ApprovedAxial&&c.result.is_some()&&p.document_key.as_ref()==Some(&c.document_key)&&c.inputs.get(..3)==Some(p.geometry_stamps.as_slice())));
        if before!=self.shared_selected.len(){self.shared_draft=None;self.shared_confirmed=false;}
        let mut prepare=false;let mut attach=false;let mut selected_face=None;let mut changed=false;
        ui.collapsing("Joint axial targets / shared dimensions",|ui|{
            ui.small("Select calculated axial cases on the same exact model and catalog. Radial cases require an explicit joint fit model.");
            let mut count=0usize;
            for c in &self.project.casebook.cases{
                if c.job!=Job::ApprovedAxial||c.result.is_none()||
                    self.project.document_key.as_ref()!=Some(&c.document_key)||c.inputs.get(..3)!=Some(self.project.geometry_stamps.as_slice()){continue}
                count+=1;let mut selected=self.shared_selected.contains(&c.directory);
                if ui.checkbox(&mut selected,&c.label).changed(){
                    changed=true;
                    if selected{self.shared_selected.insert(c.directory.clone());}else{self.shared_selected.remove(&c.directory);}
                }
            }
            if count<2{ui.small("Calculate at least two reviewed axial cases first.");}
            if changed{self.shared_draft=None;self.shared_confirmed=false;}
            let n=self.shared_selected.len();
            if ui.add_enabled((2..=64).contains(&n)&&self.geometry.is_some(),egui::Button::new(format!("Find shared dimensions ({n} cases)"))).clicked(){prepare=true;}
            if let Some(draft)=&self.shared_draft{
                ui.label(format!("{} targets · {} candidate variables",draft.target_labels.len(),draft.variables.len()));
                for (id,label) in &draft.target_labels{ui.small(format!("{id}: {label}"));}
                if !draft.has_shared_identity(){ui.colored_label(Color32::YELLOW,"No exact shared identity across targets; keep independent cases.");}
                for error in &draft.conflicts{ui.colored_label(Color32::YELLOW,error);}
                ui.collapsing("Variable identities and signed bindings",|ui|{
                    for v in &draft.variables{
                        ui.push_id(&v.id,|ui|{
                            let n=v.occurrences.iter().map(|u|&u.target_id).collect::<BTreeSet<_>>().len();
                            ui.label(format!("{} · {} targets{}",v.id,n,if v.conflict{" · conflict"}else{""}));
                            ui.horizontal_wrapped(|ui|{
                                for face in [&v.identity.a,&v.identity.b]{
                                    if ui.small_button(format!("{} #{}",face.occurrence_key,face.topology_id)).clicked(){selected_face=Some(face.clone());}
                                }
                            });
                            for occurrence in &v.occurrences{
                                ui.small(format!("{} · edge {} · sign {:+.0} · [{:+.6}, {:+.6}] mm · {}",occurrence.target_id,occurrence.edge_index+1,occurrence.sign,occurrence.bounds_mm[0],occurrence.bounds_mm[1],occurrence.kind));
                            }
                        });
                    }
                });
                ui.label("Sharing reviewer");if ui.text_edit_singleline(&mut self.shared_reviewer).changed(){self.shared_confirmed=false;}
                ui.label("Engineering basis for identical physical variables");if ui.text_edit_multiline(&mut self.shared_source).changed(){self.shared_confirmed=false;}
                ui.checkbox(&mut self.shared_confirmed,"Confirm these shared-variable bindings");
                let ready=draft.conflicts.is_empty()&&draft.has_shared_identity()&&self.shared_confirmed&&!self.shared_reviewer.trim().is_empty()&&!self.shared_source.trim().is_empty();
                if ui.add_enabled(ready,egui::Button::new("Save and attach joint axial request")).clicked(){attach=true;}
                ui.small("No process distribution or correlation is inferred. Calculation remains a separate explicit action.");
            }
        });
        if let Some(face)=selected_face{self.selected=Some(face);self.show_report=false;self.show_native=false;self.show_pose=false;}
        if prepare{
            let p=self.project.clone();let ids=self.shared_selected.iter().cloned().collect::<Vec<_>>();let ctx=ui.ctx().clone();
            self.shared_draft=None;self.shared_confirmed=false;
            self.start(&ctx,move||shared_review::prepare(&p,&ids).map(Finished::SharedDraft));
        }else if attach{
            if let (Some(parent),Some(draft))=(rfd::FileDialog::new().pick_folder(),self.shared_draft.clone()){
                let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_nanos()).unwrap_or(0);
                let dir=parent.join(format!("shared-review-{clock}"));
                let p=self.project.clone();let reviewer=self.shared_reviewer.clone();let source=self.shared_source.clone();let confirmed=self.shared_confirmed;let ctx=ui.ctx().clone();
                self.start(&ctx,move||shared_review::attach(&p,&draft,&reviewer,&source,confirmed,&dir).map(Finished::SharedAttachment));
            }
        }
    }
    fn case_controls(&mut self,ui:&mut egui::Ui){
        let mut open=None;
        ui.collapsing(format!("Reviewed target cases ({})",self.project.casebook.cases.len()),|ui|{
            ui.small("Independent target inputs and results; combined manufacturing yield is not inferred.");
            if self.project.casebook.cases.is_empty(){ui.label("Review an axial or radial candidate to create a case.");}
            for c in &self.project.casebook.cases{
                ui.push_id(&c.directory,|ui|{
                    let active=self.project.casebook.active.as_ref()==Some(&c.directory);
                    ui.label(format!("{}{}",c.label,if active{" · active"}else{""}));
                    ui.small(&c.document_key);
                    let same_revision=self.project.document_key.as_ref()==Some(&c.document_key)&&c.inputs.get(..3)==Some(self.project.geometry_stamps.as_slice());
                    if !same_revision{ui.colored_label(Color32::YELLOW,"Different geometry revision");}
                    else if c.result.is_some(){ui.small("Stored result · verify on open");}
                    else{ui.small("Reviewed inputs · no stored result");}
                    if ui.add_enabled(same_revision&&self.geometry.is_some(),egui::Button::new("Open case")).clicked(){open=Some(c.directory.clone());}
                });
            }
        });
        if let Some(id)=open{
            let p=self.project.clone();let ctx=ui.ctx().clone();
            self.start(&ctx,move||casebook::activate(&p,&id).map(Finished::CaseActivated));
        }
    }
    fn candidate_controls(&mut self,ui:&mut egui::Ui){
        if self.candidate_review.is_some(){
            let mut cancel=false;let mut save=false;
            if let Some(session)=self.candidate_review.as_mut(){
                ui.heading(format!("Review {} · {}",session.candidate.kind.label(),session.candidate.id));
                ui.small("Nominal geometry and catalog identity are read-only. Enter engineering limits and confirm each contributor.");
                for face in &session.candidate.faces{
                    if ui.selectable_label(self.selected.as_ref()==Some(face),format!("{} #{}",face.occurrence_key,face.topology_id)).clicked(){self.selected=Some(face.clone());}
                }
                if let Some(n)=session.candidate.nominal_mm{ui.label(format!("Nominal {n:+.6} mm"));}
                review::edit(ui,&mut session.edited,&mut self.selected);
                let ready=candidate_review::readiness(session);
                if let Err(e)=&ready{ui.colored_label(Color32::YELLOW,e);}
                ui.horizontal_wrapped(|ui|{
                    if ui.add_enabled(ready.is_ok(),egui::Button::new("Save and attach reviewed request")).clicked(){save=true;}
                    if ui.button("Close review").clicked(){cancel=true;}
                });
                ui.small("Saving attaches input only; approved calculation still requires explicit execution.");
            }
            if cancel{self.candidate_review=None;}
            else if save{
                if let Some(parent)=rfd::FileDialog::new().pick_folder(){
                    let clock=SystemTime::now().duration_since(UNIX_EPOCH).map(|d|d.as_nanos()).unwrap_or(0);
                    let dir=parent.join(format!("tolerance-review-{clock}"));
                    if let Some(session)=self.candidate_review.clone(){
                        let p=self.project.clone();let ctx=ui.ctx().clone();
                        self.start(&ctx,move||{
                            if p.casebook.cases.len()>=casebook::MAX_CASES{return Err("Reviewed case limit reached".into())}
                            let a=candidate_review::save_review(&p,&session,&dir)?;
                            casebook::from_review(&p,&session,&a).map(Finished::CandidateAttachment)
                        });
                    }
                }
            }
            return
        }
        let mut open=None;let mut selected=None;
        ui.collapsing("AI candidate targets",|ui|{
            ui.small("Nominal candidates from retained draft reports. Select a face to inspect; review checks source freshness.");
            let mut any=false;
            for r in candidate_review::retained(&self.project){
                any=true;
                ui.collapsing(r.job.label(),|ui|{
                    match candidate_review::candidates(r){
                        Ok(rows)=>{
                            if rows.is_empty(){ui.small("No returned candidates.");}
                            for c in rows{
                                ui.push_id((r.job.label(),c.kind.label(),&c.id),|ui|{
                                    ui.label(format!("{} · {}",c.kind.label(),c.id));
                                    if let Some(n)=c.nominal_mm{ui.label(format!("Nominal: {n:+.6} mm"));}
                                    ui.small(&c.status);
                                    if let Some(n)=c.missing_deviations{ui.small(format!("Missing deviation rows: {n}"));}
                                    if let Some(n)=c.semantic_blocked{ui.small(format!("Semantic blocked rows: {n}"));}
                                    ui.horizontal_wrapped(|ui|{
                                        for (i,face) in c.faces.iter().enumerate(){
                                            if ui.small_button(format!("Face {}",i+1)).on_hover_text(format!("{} #{}",face.occurrence_key,face.topology_id)).clicked(){selected=Some(face.clone());}
                                        }
                                        if ui.add_enabled(c.approval.is_some()&&self.geometry.is_some(),egui::Button::new("Review candidate")).clicked(){open=Some((r.job,c.kind,c.id.clone()));}
                                    });
                                });
                            }
                        }
                        Err(e)=>{ui.colored_label(Color32::YELLOW,e);}
                    }
                });
            }
            if !any{ui.small("Run a unified, axial or radial candidate draft first.");}
        });
        if let Some(face)=selected{self.selected=Some(face);self.show_report=false;self.show_native=false;self.show_pose=false;}
        if let Some((job,kind,id))=open{
            let p=self.project.clone();let ctx=ui.ctx().clone();
            self.start(&ctx,move||candidate_review::prepare(&p,job,kind,&id).map(Finished::CandidateReview));
        }
    }
    fn model_controls(&mut self,ui:&mut egui::Ui){
        ui.heading("Geometry");
        if field(ui,"Exact exchange",&mut self.project.geometry.exchange,true){self.clear_geometry()}
        if field(ui,"Planar trim",&mut self.project.geometry.planes,true){self.clear_geometry()}
        if field(ui,"Cylindrical trim",&mut self.project.geometry.cylinders,true){self.clear_geometry()}
        let mut mesh_path=self.project.geometry.display.clone().unwrap_or_default();
        if field(ui,"Display mesh (optional)",&mut mesh_path,true){self.project.geometry.display=Some(mesh_path);self.shaded=None;self.pose_shaded=None;self.show_pose=false;}
        if self.project.geometry.display.is_some()&&ui.small_button("Detach display mesh").clicked(){self.project.geometry.display=None;self.shaded=None;self.pose_shaded=None;self.show_pose=false;}
        if ui.button("Load verified geometry").clicked(){let ctx=ui.ctx().clone();self.load(&ctx)}
        ui.separator();
        ui.heading("Native bridge");
        if field(ui,"Tolerance CLI",&mut self.project.cli,false){self.invalidate_report()}
        if field(ui,"Drafton executable",&mut self.project.drafton,false){self.native_current=false;self.native_pair=None;}
        ui.label("Document revision key");ui.text_edit_singleline(&mut self.revision);
        if ui.button("Import STEP via Drafton").clicked(){let ctx=ui.ctx().clone();self.begin_import(&ctx)}
        ui.separator();
        ui.collapsing("Native solid interference",|ui|{
        ui.heading("Native solid interference");
        if let Some(origin)=&self.project.native_origin{ui.small(format!("Traced source: {}",origin.source_step.path.display()));}
        else{ui.small("Import STEP through Drafton here to bind source bytes. Attached exchange files alone are insufficient.");}
        egui::ComboBox::from_id_salt("native_scope").selected_text(self.native_scope.label()).show_ui(ui,|ui|{
            for scope in wb::NativeScope::ALL{ui.selectable_value(&mut self.native_scope,scope,scope.label());}
        });
        ui.label("Explicit common-volume threshold (mm³)");ui.text_edit_singleline(&mut self.native_threshold);
        ui.add(egui::DragValue::new(&mut self.native_budget).range(1..=10000).prefix("Pair budget "));
        if ui.add_enabled(self.geometry.is_some()&&self.project.native_origin.is_some(),egui::Button::new("Run native interference check")).clicked(){
            match self.native_threshold.parse::<f64>(){
                Ok(threshold) if threshold.is_finite()&&threshold>0.=>{
                    let p=self.project.clone();let scope=self.native_scope;let budget=self.native_budget;let ctx=ui.ctx().clone();
                    self.native_current=false;self.native_pair=None;
                    self.start(&ctx,move||wb::run_native_check(&p,scope,threshold,budget).map(Finished::Native));
                }
                _=>self.status="Enter explicit positive volume threshold in mm³.".into(),
            }
        }
        if self.project.native_check.is_some()&&ui.button("Open native evidence").clicked(){self.show_native=true;self.show_report=false;}
        ui.separator();
        });
    }
    fn goal_picker(&mut self,ui:&mut egui::Ui){
        let previous=self.goal;
        egui::ComboBox::from_id_salt("guided_goal").selected_text(self.goal.label()).show_ui(ui,|ui|{
            for goal in Goal::ALL{ui.selectable_value(&mut self.goal,goal,goal.label());}
        });
        if previous!=self.goal{self.acknowledged=false;self.overview=None;}
    }
    fn guided_controls(&mut self,ui:&mut egui::Ui,optimization:bool){
        self.goal_picker(ui);
        let phase=if optimization{Phase::Optimization}else{
            let previous=self.phase;
            ui.horizontal_wrapped(|ui|{for p in Phase::ANALYSIS{ui.selectable_value(&mut self.phase,p,p.label());}});
            if previous!=self.phase{self.acknowledged=false;}
            self.phase
        };
        let jobs=self.goal.jobs(phase);
        if jobs.is_empty(){ui.label("Choose a specific reviewed engineering target for this phase.");return}
        let mut changed=false;
        for &job in jobs{
            ui.label(job.label());
            for (role,path) in job.roles().iter().zip(self.project.args_mut(job)){changed|=field(ui,role,path,true);}
        }
        if changed{
            self.project.casebook.active=None;self.invalidate_report();
        }
        let case_id=if phase==Phase::Analysis&&jobs.len()==1{casebook::active_for(&self.project,jobs[0]).map(|c|c.directory.clone())}else{None};
        if case_id.is_some(){ui.small("Calculating the active reviewed target case; report will be archived separately.");}
        let gaps=wb::guided::missing(&self.project,self.goal,phase);
        if !gaps.is_empty(){ui.colored_label(Color32::YELLOW,"Required inputs");for gap in &gaps{ui.small(gap);}}
        if phase.requires_confirmation(){
            ui.checkbox(&mut self.acknowledged,"I have reviewed the attached scenario and sources for calculation.");
            ui.small("This does not approve tolerances or certify the assembly.");
        }else{ui.small("Nominal evidence / candidate only; no inferred tolerance is approved.");}
        let ready=self.geometry.is_some()&&gaps.is_empty()&&(!phase.requires_confirmation()||self.acknowledged);
        if ui.add_enabled(ready,egui::Button::new(if optimization{"Calculate optimization proposal"}else{"Run selected analysis stage"})).clicked(){
            let p=self.project.clone();let goal=self.goal;let ack=self.acknowledged;let ctx=ui.ctx().clone();
            self.acknowledged=false;self.report_current=false;
            if let Some(id)=case_id{
                self.start(&ctx,move||casebook::calculate(&p,&id,ack).map(Finished::CaseCalculated));
            }else{
                self.start(&ctx,move||wb::guided::run_guided(&p,goal,phase,ack).map(Finished::Guided));
            }
        }
    }
    fn route_evidence(&mut self,ui:&mut egui::Ui){
        self.goal_picker(ui);
        if ui.button("Refresh route evidence").clicked(){
            let p=self.project.clone();let goal=self.goal;let ctx=ui.ctx().clone();
            self.overview=None;
            self.start(&ctx,move||Ok(Finished::Overview(wb::guided::overview(&p,goal))));
        }
        let mut open=None;
        if let Some(v)=&self.overview{
            ui.small("Snapshot: input stamps checked at refresh; refresh again after external edits.");
            if let Some(key)=&v.document_key{ui.small(key);}
            for row in &v.rows{
                use wb::guided::EvidenceState::*;
                ui.label(format!("{} · {}",row.phase.label(),row.job.label()));
                let (color,label)=match &row.state{
                    Missing=>(Color32::GRAY,"No retained report"),
                    Current=>(Color32::GREEN,"Source stamps matched"),
                    Stale=>(Color32::YELLOW,"Stale"),
                    Unreadable=>(Color32::YELLOW,"Could not verify"),
                };
                ui.colored_label(color,label);
                if let Some(s)=&row.reported_status{ui.small(s);}
                if let Some(s)=&row.detail{ui.small(s);}
                if row.state==Current&&ui.small_button("View evidence").clicked(){open=Some(row.job);}
            }
        }
        if let Some(job)=open{
            let result=if self.project.report.as_ref().is_some_and(|r|r.job==job){
                self.project.report_current().and_then(|ok|if ok{Ok(())}else{Err("Report changed; refresh evidence".into())})
            }else if let Some(i)=self.project.report_history.iter().position(|r|r.job==job){
                self.project.restore_report(i)
            }else{Err("Report no longer retained".into())};
            match result{
                Ok(())=>{self.finish_report();self.native_current=self.project.native_check_current().unwrap_or(false);self.native_pair=None;},
                Err(e)=>{self.status=e;self.overview=None;}
            }
        }
    }
    fn expert_controls(&mut self,ui:&mut egui::Ui){
        let old=self.family;
        egui::ComboBox::from_id_salt("expert_family").selected_text(self.family.label()).show_ui(ui,|ui|{
            for f in Family::ALL{ui.selectable_value(&mut self.family,f,f.label());}
        });
        if old!=self.family||self.job.family()!=self.family{if let Some(j)=self.family.jobs().next(){self.job=j;}}
        egui::ComboBox::from_id_salt("expert_job").selected_text(self.job.label()).show_ui(ui,|ui|{
            for j in self.family.jobs(){ui.selectable_value(&mut self.job,j,j.label());}
        });
        let mut changed=false;
        for (role,path) in self.job.roles().iter().zip(self.project.args_mut(self.job)){changed|=field(ui,role,path,true);}
        if changed{
            if self.project.casebook.active.as_deref().and_then(|id|self.project.casebook.get(id)).is_some_and(|c|c.job==self.job){self.project.casebook.active=None;}
            self.invalidate_report();
        }
        if casebook::active_for(&self.project,self.job).is_some(){
            ui.small("Active reviewed case: use guided reviewed calculation to archive its result.");
            return
        }
        if ui.add_enabled(self.geometry.is_some(),egui::Button::new("Run expert task")).clicked(){
            let p=self.project.clone();let j=self.job;let ctx=ui.ctx().clone();
            self.report_current=false;self.acknowledged=false;self.start(&ctx,move||wb::run(&p,j).map(Finished::Report));
        }
    }
    fn inspector(&mut self,ui:&mut egui::Ui){
        ui.heading(self.page.label());
        match self.page{
            Page::Model=>self.model_controls(ui),
            Page::Target=>{
                self.goal_picker(ui);self.case_controls(ui);self.shared_controls(ui);self.joint_controls(ui);self.candidate_controls(ui);
                if self.candidate_review.is_none(){ui.separator();self.target_tools(ui);}
            },
            Page::Analyze=>self.guided_controls(ui,false),
            Page::Optimize=>{self.guided_controls(ui,true);if matches!(self.goal,Goal::SharedAxial|Goal::Axial|Goal::Joint){self.shared_policy_controls(ui);}},
            Page::Report=>{
                if self.report_current{ui.label("Current calculation evidence available.");}else{ui.label("No current calculation evidence.");}
                ui.small("Review source, limitations and approval state in the report view.");
                if self.project.report.as_ref().is_some_and(|r|matches!(r.job,Job::AutoModel|Job::DraftAxial|Job::DraftRadial))&&ui.button("Review candidate targets").clicked(){self.page=Page::Target;self.show_report=false;self.show_native=false;}
                if self.report_current&&self.project.report.as_ref().is_some_and(|r|r.job==Job::Shared)&&ui.button("Prepare shared allocation policy").clicked(){self.prepare_shared_policy(ui);}
                if self.report_current&&self.project.report.as_ref().is_some_and(|r|r.job==Job::JointFit)&&ui.button("Prepare joint allocation policy").clicked(){self.prepare_joint_policy(ui);}
                self.joint_process_controls(ui);self.gdt_handoff_controls(ui);self.gdt_matrix_controls(ui);self.sensitivity_review_controls(ui);self.risk_review_controls(ui);
                self.case_controls(ui);
                if !self.project.casebook.cases.is_empty()&&ui.button("Independent target summary").clicked(){self.refresh_case_summary(ui);}
                self.route_evidence(ui);
                if ui.button("Show report").clicked(){self.show_report=true;self.show_native=false;self.show_case_summary=false;}
            }
        }
        ui.separator();
        ui.checkbox(&mut self.expert,"Expert tools");
        if self.expert{self.expert_controls(ui);}
        ui.separator();
        if let (Some(g),Some(key))=(&self.geometry,&self.selected){
            if let Some(f)=g.scene.faces.iter().find(|f|&f.key==key){
                ui.heading("Selected face");ui.label(&key.occurrence_key);ui.label(format!("Geometry {} · topology {}",key.geometry_id,key.topology_id));
                ui.label(format!("Recovery error: {:.6} mm",f.geometric_error_mm));
                match &f.surface{
                    AnalyticSurface::Plane(p)=>{ui.label(format!("Normal: {:.4?}",p.normal));ui.label(format!("Point: {:.4?} mm",p.point_mm));}
                    AnalyticSurface::Cylinder(c)=>{ui.label(format!("Radius: {:.6} mm",c.radius_mm));ui.label(format!("Axis: {:.4?}",c.axis_direction));}
                }
            }else if let Some(p)=g.parametric_patches.iter().find(|p|&p.key==key){
                ui.heading("Reviewed parametric face");
                ui.label(format!("{} · geometry {} · topology {}",key.occurrence_key,key.geometry_id,key.topology_id));
                ui.label(format!("Native TShape {} · recovery error {:.6} mm",p.occt_tshape_id,p.geometric_error_mm));
                ui.label(format!("UV ranges {:?} × {:?}",p.patch.u,p.patch.v));
                ui.small(&p.patch.trim_evidence);
                if p.patch.trim_domain.is_none(){ui.colored_label(Color32::YELLOW,"No linear trim classifier; no interior chart preview.");}
            }
        }
    }
    fn export_engineering_bundle(&mut self){
        match wb::engineering_bundle(&self.project).and_then(|v|save_json("engineering-evidence.json",&v)){
            Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e,
        }
    }
    fn native_ui(&mut self,ui:&mut egui::Ui){
        if !self.native_current{ui.colored_label(Color32::YELLOW,"No current native evidence. Reload project or run check.");return}
        if let Some(c)=&self.project.native_check{
            let pair=native_view::show(ui,c,&mut self.native_index,&mut self.native_only_findings);
            if let Some(pair)=pair{
                self.native_pair=Some(pair);self.show_native=false;self.show_report=false;self.selected=None;
                self.show_pose=c.scope!=wb::NativeScope::Nominal&&self.pose_shaded.is_some()&&self.report_current;
                if !self.show_pose&&c.scope!=wb::NativeScope::Nominal{self.status="Pose view unavailable; pair highlighted on nominal geometry only.".into();}
            }
        }
        if ui.button("Export current engineering evidence bundle").clicked(){self.export_engineering_bundle();}
    }
    fn report_ui(&mut self,ui:&mut egui::Ui){
        self.gdt_matrix_view(ui);self.sensitivity_review_view(ui);self.risk_review_view(ui);
        if ui.button("Export current engineering evidence bundle").clicked(){self.export_engineering_bundle();}
        if ui.button("Export multi-stage engineering summary").clicked(){
            if let Some(path)=rfd::FileDialog::new().add_filter("Markdown",&["md"]).set_file_name("engineering-summary.md").save_file(){
                let project=self.project.clone();let ctx=ui.ctx().clone();
                self.start(&ctx,move||{wb::project_report::write_markdown(&path,&project)?;Ok(Finished::CaseExport(path))});
            }
        }
        if !self.project.report_history.is_empty(){
            let mut restore=None;
            ui.collapsing("Previous stages (up to four different jobs)",|ui|{
                for (i,r) in self.project.report_history.iter().enumerate(){
                    if ui.button(r.job.label()).clicked(){restore=Some(i);}
                }
            });
            if let Some(i)=restore{
                match self.project.restore_report(i){
                    Ok(())=>{
                        self.status="Restored revision-checked analysis report.".into();self.report_current=true;
                        self.native_current=self.project.native_check_current().unwrap_or(false);self.native_pair=None;
                        self.report_item=0;self.report_section=0;self.network_state=network::State::default();
                        self.editor.clear();self.editor_title.clear();self.refresh_pose_preview();
                    }
                    Err(e)=>self.status=e,
                }
            }
        }
        let Some(r)=&self.project.report else{ui.label("No analysis report.");return};
        if !self.report_current{ui.colored_label(Color32::YELLOW,"Report freshness not established. Reload geometry or rerun analysis.");return}
        let content=&r.payload;
        ui.heading(r.job.label());ui.label(format!("Revision: {}",r.document_key));
        ui.small("Input digests checked at load / run. External edits require reloading; export checks again.");
        ui.small(format!("Analysis category: {}",r.job.family().label()));
        if let Some(s)=content["status"].as_str(){ui.label(s);}
        ui.horizontal(|ui|{
            if ui.button("Export report + provenance").clicked(){
                match self.project.report_current().and_then(|ok|if ok{serde_json::to_value(r).map_err(|e|e.to_string()).and_then(|v|save_json("report.json",&v))}else{Err("report inputs changed; rerun analysis".into())}){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}
            }
            if ui.button("Export raw JSON").clicked(){match self.project.report_current().and_then(|ok|if ok{save_json("analysis.json",content)}else{Err("report inputs changed; rerun analysis".into())}){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}}
        });
        if r.job==Job::FloatingEnvelope&&floating_view::show(ui,content,&mut self.selected){self.show_report=false;}
        if r.job==Job::ParametricPose{
            ui.label(format!("Local pose satisfied: {}",content["locally_satisfied"]));
            if self.pose_shaded.is_some()&&ui.button("Show parametric rigid-pose displacement").clicked(){self.show_pose=true;self.show_report=false;}
            if let Some(e)=&self.pose_error{ui.small(e);}
        }
        if r.job==Job::RigidContact{
            let verified=content["verified_nominal_feasible"].as_bool()==Some(true);
            ui.label(format!("Analytic mate verification: {}",if verified{"verified in reviewed local model"}else{"unverified candidate"}));
            ui.label(format!("Solver residual: {} mm · iterations: {}",content["solver"]["max_abs_residual"],content["solver"]["iterations"]));
            if let Some(parts)=content["parts"].as_array(){ui.collapsing(format!("Rigid poses ({})",parts.len()),|ui|{
                for p in parts{ui.label(format!("{} · translation {} mm · rotation {} rad",p["occurrence_key"],p["pose"]["translation_mm"],p["pose"]["rotation_vector_rad"]));}
            });}
            if self.pose_shaded.is_some()&&ui.button("Show rigid-pose displacement").clicked(){self.show_pose=true;self.show_report=false;}
            if let Some(e)=&self.pose_error{ui.small(e);}
        }
        if r.job==Job::RigidQuality{
            quality_view::summary(ui,content);
            if self.pose_shaded.is_some()&&ui.button("Show smallest-margin measured record pose").clicked(){self.show_pose=true;self.show_report=false;}
            if let Some(e)=&self.pose_error{ui.small(e);}
        }
        if r.job==Job::OptimizeRigid{optimization_view::show(ui,content,&mut self.report_item);}
        allocation_view::show(ui,r.job,content,&mut self.report_item);
        if matches!(r.job,Job::Shared|Job::OptimizeShared)&&shared_view::show(ui,content,&mut self.selected){self.show_report=false;self.show_pose=false;}
        if matches!(r.job,Job::JointFit|Job::OptimizeJointFit)&&joint_view::show(ui,content,&mut self.selected){self.show_report=false;self.show_pose=false;}
        let content=if r.job==Job::AutoModel{
            let old=self.report_section;
            ui.horizontal_wrapped(|ui|{for (i,label) in ["Network","Axial drafts","Radial drafts","Functional gaps","Datum / GD&T drafts","Hole patterns","Rigid assembly drafts"].into_iter().enumerate(){ui.selectable_value(&mut self.report_section,i,label);}});
            if old!=self.report_section{self.report_item=0;self.editor.clear();self.editor_title.clear();}
            let section=["network","axial","radial","functional_gaps","datum_drafts","hole_patterns","rigid_drafts"][self.report_section.min(6)];
            if self.report_section==0&&network::show(ui,&content[section],&mut self.network_state,&mut self.selected){self.show_report=false;}
            &content[section]
        }else{content};
        if r.job==Job::ConstraintAudit&&constraint_view::show(ui,content,&mut self.selected){self.show_report=false;}
        if r.job==Job::ConstraintAudit{
            if let Some(candidates)=content["axis_position_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft axis-position candidates",|ui|{
                    ui.small("Both datum assignments are unconfirmed. Choose and review one; no tolerance is inferred.");
                    for candidate in candidates{
                        if ui.button(format!("Edit floating envelope with {}",candidate["id"].as_str().unwrap_or("axis candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["axis_positions"]=serde_json::json!([candidate]);
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-axis-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["axis_material_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft MMC / LMC axis candidates",|ui|{
                    ui.small("Native material side determines hole/shaft type, not design intent. Choose a condition and provide size limits and source.");
                    for candidate in candidates{
                        if ui.button(format!("Edit floating envelope with {}",candidate["id"].as_str().unwrap_or("material candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["axis_positions"]=serde_json::json!([candidate]);
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-material-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["axis_gauge_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft virtual-condition gauges",|ui|{
                    ui.small("MMC input and radial-only model require explicit approval; this is not an insertion or whole-solid simulation.");
                    for candidate in candidates{
                        if ui.button(format!("Edit {}",candidate["id"].as_str().unwrap_or("gauge candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["axis_positions"]=serde_json::json!([candidate]);
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-gauge-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["profile_field_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft signed profile fields",|ui|{
                    ui.small("Nominal face/grid only. Review reference, corresponding-normal offsets, limits and interpolation.");
                    for candidate in candidates{
                        if ui.button(format!("Edit {}",candidate["id"].as_str().unwrap_or("profile candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["profile_fields"]=serde_json::json!([candidate]);
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-profile-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["cylindrical_field_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft cylindrical form fields",|ui|{
                    ui.small("Proposed angular/axial grid only. Supply reviewed node offsets, shared effects, limits and interpolation evidence.");
                    for candidate in candidates{
                        if ui.button(format!("Edit {}",candidate["id"].as_str().unwrap_or("cylinder field"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["cylindrical_fields"]=serde_json::json!([candidate]);
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-cylinder-field-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["multi_pin_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft multi-pin functional gauges",|ui|{
                    ui.small("One common radial gauge pose. Review all member diameters and bounds; no physical insertion claim.");
                    for candidate in candidates{
                        if ui.button(format!("Edit {}",candidate["id"].as_str().unwrap_or("multi-pin candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["axis_positions"]=candidate["axis_positions"].clone();
                            draft["multi_pin_gauges"]=candidate["multi_pin_gauges"].clone();
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-multi-pin-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["composite_pattern_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft composite hole patterns",|ui|{
                    ui.small("Confirmed mate groups are candidates only. Validate parallel axes, unique members, upper/lower limits and common pose bounds.");
                    for candidate in candidates{
                        if ui.button(format!("Edit {}",candidate["id"].as_str().unwrap_or("pattern candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();
                            draft["axis_positions"]=candidate["axis_positions"].clone();
                            draft["composite_patterns"]=candidate["composite_patterns"].clone();
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-composite-draft.json".into();
                        }
                    }
                });
            }
            if let Some(candidates)=content["planar_slab_candidates"].as_array().filter(|v|!v.is_empty()){
                ui.collapsing("Draft planar orientation / form candidates",|ui|{
                    ui.small("Reference assignments and form variation require review. No nominal face implies real flatness.");
                    for candidate in candidates{
                        if ui.button(format!("Edit floating envelope with {}",candidate["id"].as_str().unwrap_or("planar candidate"))).clicked(){
                            let mut draft=content["floating_envelope_template"].clone();draft["planar_slabs"]=serde_json::json!([candidate]);
                            self.editor=serde_json::to_string_pretty(&draft).unwrap_or_default();self.editor_title="floating-envelope-planar-draft.json".into();
                        }
                    }
                });
            }
        }
        let list=if r.job==Job::FloatingCaseQualification{content["case_qualification"]["cases"].as_array()}else if r.job==Job::FloatingCaseProcessOptions{content["routes"].as_array()}else if r.job==Job::FloatingCaseSensitivity{content["variables"].as_array()}else if r.job==Job::FloatingCaseInteractions{content["pairs"].as_array()}else if r.job==Job::FloatingCaseCoalitions{content["states"].as_array()}else if r.job==Job::FloatingTargetConflicts{content["target_conflicts"]["attempts"].as_array()}else if r.job==Job::FloatingManufacturingProjection{content["manufacturing_projection"]["slices"].as_array()}else if r.job==Job::FloatingJointProjection{content["joint_projection"]["cells"].as_array()}else if r.job==Job::FloatingJointAllocation{content["joint_allocation"]["options"].as_array()}else if r.job==Job::FloatingAdaptiveProjection{content["adaptive_projection"]["nodes"].as_array()}else if r.job==Job::FloatingBoxExpansion{content["box_expansion"]["attempts"].as_array()}else if r.job==Job::FloatingHighdimensional{content["highdimensional"]["blocks"].as_array()}else if r.job==Job::FloatingObservedCover{content["routes"].as_array()}else if r.job==Job::FloatingObservedRouteOptions{content["routes"].as_array()}else if r.job==Job::FloatingDatumDiagnostics{content["datum_diagnostics"]["comparisons"].as_array()}else if r.job==Job::ParametricGdtSpecOptions{content["options"].as_array()}else if r.job==Job::ParametricGdtObservationIntake{content["coverage"].as_array()}else{["targets","comparisons","selections","suggestions","datum_target_hypotheses","feature_hypotheses","proposed_contacts","review_queue","rows","decisions","candidates","edges","pairs","outputs","fit_bindings","mates","measurements","alternatives","evaluations","routes","designs","audits","groups"].into_iter().find_map(|k|content.get(k).and_then(Value::as_array).filter(|a|!a.is_empty()))};
        let item=if let Some(list)=list.filter(|l|!l.is_empty()){
            self.report_item=self.report_item.min(list.len()-1);
            ui.horizontal(|ui|{ui.label(format!("Record / {}",list.len()));ui.add(egui::DragValue::new(&mut self.report_item).range(0..=list.len()-1));});
            &list[self.report_item]
        }else{content};
        if matches!(r.job,Job::FloatingCaseQualification|Job::FloatingCaseProcessOptions|Job::FloatingCaseSensitivity|Job::FloatingCaseInteractions|Job::FloatingCaseCoalitions|Job::FloatingTargetConflicts|Job::FloatingManufacturingProjection|Job::FloatingJointProjection|Job::FloatingJointAllocation|Job::FloatingJointAllocationReview|Job::FloatingAdaptiveProjection|Job::FloatingBoxExpansion|Job::FloatingJointAllocationRebuild|Job::FloatingHighdimensional|Job::FloatingObservedCover|Job::FloatingObservedRouteOptions|Job::FloatingDatumDiagnostics){
            if floating_case_view::show(ui,r.job,content,item,&mut self.selected){self.show_report=false;self.show_shaded=false;self.show_pose=false;self.native_pair=None;}
        }
        if parametric_view::show(ui,r.job,content,item,&mut self.selected){self.show_report=false;self.show_shaded=false;self.show_pose=false;self.native_pair=None;}
        for key in ["nominal_mm","worst_min_mm","worst_max_mm","nominal_radial_clearance_mm","worst_case_pass","worst_margin_mm","status"]{
            if let Some(v)=item.get(key){ui.label(format!("{key}: {v}"));}
        }
        if r.job==Job::AutoModel&&self.report_section==4&&constraint_view::datum(ui,item,&mut self.selected){self.show_report=false;}
        if ((r.job==Job::AutoModel&&self.report_section==5)||r.job==Job::PatternPosition)&&pattern_view::show(ui,item,&mut self.selected){self.show_report=false;}
        if r.job==Job::RigidQuality{quality_view::measurement(ui,content,self.report_item,item);}
        if r.job==Job::OptimizeRigid{
            optimization_view::design(ui,content,item);
            if item.get("design_id").is_some()&&ui.button("Export selected process option proposal").clicked(){
                let proposal=serde_json::json!({"document_key":r.document_key,"cost_model_source":content["cost_model_source"],
                    "currency":content["currency"],"source_design":item,"requires_engineering_confirmation":true});
                match self.project.report_current().and_then(|ok|if ok{save_json("process-option-proposal.json",&proposal)}else{Err("report inputs changed; rerun analysis".into())}){
                    Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                }
            }
        }
        review::chain(ui,item,&mut self.selected);
        charts::show(ui,item,content);
        let mut keys=Vec::new();let mut budget=10_000;face_keys(item,&mut keys,&mut budget);
        if !keys.is_empty(){
            ui.label("Related exact faces");
            ui.horizontal_wrapped(|ui|{for key in keys{
                if ui.selectable_label(self.selected.as_ref()==Some(&key),format!("{} #{}",key.occurrence_key,key.topology_id)).clicked(){self.selected=Some(key);self.show_report=false;self.show_pose=false;}
            }});
        }
        ui.horizontal_wrapped(|ui|{
            for key in ["approval_template","axis_position_template","mate_sdt_template","draft_request","mobility_template","gdt_template","pattern_template","rigid_template","quality_template","optimization_template","floating_envelope_template","pose_scenario","propagation_scenario","measurement","scenario","feedback_template"]{
                if let Some(v)=item.get(key).or_else(||content.get(key)).filter(|v|!v.is_null()){
                    if ui.button(format!("Edit {key}")).clicked(){self.editor=serde_json::to_string_pretty(v).unwrap_or_default();self.editor_title=format!("{key}.json");}
                }
            }
            if let Some(target)=item.get("target"){
                if ui.button("Export target").clicked(){match save_json("target.json",target){Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e}}
            }
        });
        if r.job==Job::ParametricGdtProcessPlan{
            ui.horizontal_wrapped(|ui|{
                for (label,field,name) in [
                    ("Export blank evaluation request","evaluation_template","gdt-process-evaluation.json"),
                    ("Export observation acquisition manifest","observation_requests","gdt-observation-acquisition.json")
                ]{
                    if ui.button(label).clicked(){
                        match self.project.report_current().and_then(|ok|if ok{save_json(name,&content[field])}else{Err("report inputs changed; rerun planning".into())}){
                            Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                        }
                    }
                }
            });
            if ui.button("Export blank observation intake request").clicked(){
                let template=serde_json::json!({"template":content["evaluation_template"],"reviewer":"","comparability_evidence":"","batches":[]});
                match self.project.report_current().and_then(|ok|if ok{save_json("gdt-observation-intake.json",&template)}else{Err("report inputs changed; rerun planning".into())}){
                    Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                }
            }
            ui.small("Manifest is an acquisition checklist, not directly an observation input. Complete route batches and reviewer/comparability fields in the intake request.");
        }
        if r.job==Job::ParametricGdtObservationIntake{
            if ui.button("Export prepared route evaluation request").clicked(){
                match self.project.report_current().and_then(|ok|if ok{save_json("gdt-process-evaluation.json",&content["evaluation_request"])}else{Err("report inputs changed; rerun observation intake".into())}){
                    Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                }
            }
            ui.small("Export is for subsequent analysis only; missing observations remain unknown.");
        }
        if matches!(r.job,Job::ParametricReview|Job::ParametricScenarioEdit){
            if r.job==Job::ParametricReview{
                if content["requires_scalar_conflict_resolution_before_use"]==true{
                    ui.colored_label(egui::Color32::YELLOW,"Review contains scalar conflicts. Resolve before numerical use.");
                }
                if content["scope_coverage_gaps_reported"]==true{
                    ui.label(format!("Review scope gaps: {} unselected pairs; omitted occurrences: {}",content["unselected_ranked_pairs"],content["unselected_occurrences"]));
                }
            }
            let model=if r.job==Job::ParametricReview{&content["propagation_scenario"]}else{&content["scenario"]};
            if model.is_object(){
                ui.collapsing("Prepare explicit numerical revision",|ui|{
                    ui.small("The attached model is a snapshot. Choose a field, supply new limits, revision IDs and evidence, then attach the saved request to Reviewed numerical scenario revision.");
                    for v in model["variables"].as_array().into_iter().flatten().take(128){
                        if ui.button(format!("Revise variable {}",v["id"])).clicked(){
                            let bounds=serde_json::json!([v["lower"],v["upper"]]);
                            let edit=serde_json::json!({"kind":"variable_bounds","variable_id":v["id"],"expected":bounds,"replacement":bounds,"evidence":""});
                            let request=parametric_view::revision_template(&r.document_key,model,&content["revision_id"],edit);
                            self.editor=serde_json::to_string_pretty(&request).unwrap_or_default();self.editor_title="parametric-scenario-edit.json".into();
                        }
                    }
                    for m in model["measurements"].as_array().into_iter().flatten().take(128){
                        if ui.button(format!("Revise measurement {}",m["id"])).clicked(){
                            let edit=serde_json::json!({"kind":"measurement_limits","measurement_id":m["id"],"expected_mm":m["limits_mm"],"replacement_mm":m["limits_mm"],"evidence":""});
                            let request=parametric_view::revision_template(&r.document_key,model,&content["revision_id"],edit);
                            self.editor=serde_json::to_string_pretty(&request).unwrap_or_default();self.editor_title="parametric-scenario-edit.json".into();
                        }
                    }
                });
            }
        }
        if r.job==Job::ParametricAllocationReview{
            if let Some(v)=content["revised_scenario"].get("scenario").filter(|v|v.is_object()){
                if ui.button("Export independently revised model (requires reanalysis)").clicked(){
                    match self.project.report_current().and_then(|ok|if ok{save_json("revised-propagation-scenario.json",v)}else{Err("report inputs changed; rerun review".into())}){
                        Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                    }
                }
            }
        }
        if r.job==Job::ParametricExtremes{
            if let Some(v)=content.get("controlling_cases").filter(|v|v.as_array().is_some_and(|a|!a.is_empty())){
                if ui.button("Export controlling manufacturing cases").clicked(){
                    let cases=serde_json::json!({"document_key":r.document_key,"variable_order":content["variable_order"],"cases":v});
                    match self.project.report_current().and_then(|ok|if ok{save_json("controlling-manufacturing-cases.json",&cases)}else{Err("report inputs changed; rerun search".into())}){
                        Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                    }
                }
            }
        }
        if r.job==Job::FloatingJointAllocation&&ui.button("Prepare selected allocation engineering review").clicked(){
            match wb::prepare_joint_allocation_review(&self.project,r,self.report_item){
                Ok(v)=>{self.editor=serde_json::to_string_pretty(&v).unwrap_or_default();self.editor_title="joint-allocation-review.json".into();}
                Err(e)=>self.status=e,
            }
        }
        if r.job==Job::FloatingObservedCover&&ui.button("Prepare external route cost comparison").clicked(){
            match wb::prepare_observed_route_options(&self.project,r){
                Ok(v)=>{self.editor=serde_json::to_string_pretty(&v).unwrap_or_default();self.editor_title="observed-route-options.json".into();}
                Err(e)=>self.status=e,
            }
        }
        if r.job==Job::FloatingBoxExpansion{
            if let Some(v)=content["box_expansion"].get("candidate_draft").filter(|v|v.is_object()){
                if ui.button("Export conditional candidate draft (new cost review required)").clicked(){
                    match self.project.report_current().and_then(|ok|if ok{save_json("expanded-tolerance-candidate.json",v)}else{Err("report inputs changed; rerun expansion".into())}){
                        Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                    }
                }
            }
        }
        if r.job==Job::FloatingJointAllocationReview&&ui.button("Prepare independent model rebuild request").clicked(){
            match wb::prepare_joint_allocation_rebuild(&self.project,r){
                Ok(v)=>{self.editor=serde_json::to_string_pretty(&v).unwrap_or_default();self.editor_title="joint-allocation-rebuild.json".into();}
                Err(e)=>self.status=e,
            }
        }
        if r.job==Job::FloatingJointAllocationRebuild{
            if let Some(v)=content.get("revised_model_draft").filter(|v|v.is_object()){
                if ui.button("Export independently reanalyzed model draft").clicked(){
                    match self.project.report_current().and_then(|ok|if ok{save_json("revised-allocation-model-draft.json",v)}else{Err("report inputs changed; rerun independent reconstruction".into())}){
                        Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                    }
                }
            }
        }
        if r.job==Job::FloatingJointAllocationReview{
            if let Some(v)=content.get("proposal").filter(|v|v.is_object()){
                if ui.button("Export versioned change proposal (not release)").clicked(){
                    match self.project.report_current().and_then(|ok|if ok{save_json("joint-allocation-change-proposal.json",v)}else{Err("report inputs changed; rerun engineering review".into())}){
                        Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                    }
                }
            }
        }
        if r.job==Job::ParametricReviewPacket&&ui.button("Prepare complete review round request").clicked(){
            match wb::prepare_semantic_round(&self.project,r){
                Ok(v)=>{self.editor=serde_json::to_string_pretty(&v).unwrap_or_default();self.editor_title="semantic-review-round.json".into();}
                Err(e)=>self.status=e,
            }
        }
        if r.job==Job::ParametricExtremes{
            ui.small("Replay uses the original stamped model and probe offsets. Enter an explicit reproduction difference tolerance for each expected target.");
            for (label,maximum) in [("Prepare minimum replay",false),("Prepare maximum replay",true)]{
                if ui.button(label).clicked(){
                    match wb::prepare_extreme_replay(&self.project,r,self.report_item,maximum){
                        Ok(v)=>{self.editor=serde_json::to_string_pretty(&v).unwrap_or_default();self.editor_title="controlling-case-replay.json".into();}
                        Err(e)=>self.status=e,
                    }
                }
            }
        }
        if r.job==Job::ParametricReviewRound{
            if let Some(v)=content.get("archive").filter(|v|v.is_object()){
                if ui.button("Export reviewed feedback archive").clicked(){
                    match self.project.report_current().and_then(|ok|if ok{save_json("semantic-feedback-archive.json",v)}else{Err("report inputs changed; rerun review".into())}){
                        Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                    }
                }
            }
        }
        if r.job==Job::ParametricWorkflow{
            let correction=content["review"]["requires_scalar_conflict_resolution_before_use"]==true;
            let labels=if correction{["Export pose correction snapshot","Export propagation correction snapshot"]}else{["Export reviewed pose scenario","Export reviewed propagation scenario"]};
            for (label,k) in [(labels[0],"pose_scenario"),(labels[1],"propagation_scenario")]{
                if let Some(v)=content["review"].get(k).filter(|v|v.is_object()){
                    if ui.button(label).clicked(){
                        match self.project.report_current().and_then(|ok|if ok{save_json(&format!("{k}.json"),v)}else{Err("report inputs changed; rerun workflow".into())}){
                            Ok(Some(p))=>self.status=format!("Exported {}",p.display()),Ok(None)=>{},Err(e)=>self.status=e
                        }
                    }
                }
            }
        }
        if r.job==Job::ParametricReplay{
            for (label,nominal) in [("Show solved nominal witnesses",true),("Show replayed case witnesses",false)]{
                let phase=&content[if nominal{"nominal"}else{"case"}];
                if ui.add_enabled(self.geometry.as_ref().and_then(|g|g.display.as_ref()).is_some()&&phase["measurements"].is_array(),egui::Button::new(label)).clicked(){
                    if let Some(g)=&self.geometry{
                        match wb::pose_display_at(r,g,nominal){
                            Ok(field)=>{if let Some(mesh)=g.display.as_ref(){self.pose_shaded=Some(shaded::Shaded::new_pose(mesh,&field));self.replay_nominal=nominal;self.show_pose=true;self.show_report=false;self.pose_error=None;self.native_pair=None;}},
                            Err(e)=>self.pose_error=Some(e),
                        }
                    }
                }
            }
            if let Some(e)=&self.pose_error{ui.small(e);}
        }
        let mut handoff=None;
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
            if let Some((job,index))=wb::guided::template_destination(r.job,&self.editor_title){
                if ui.button(format!("Save and attach to {}",job.label())).clicked(){
                    let result=self.project.report_current().and_then(|current|{
                        if !current{return Err("Source report changed; recreate the template".into())}
                        let value=serde_json::from_str::<Value>(&self.editor).map_err(|e|e.to_string())?;
                        save_json(&self.editor_title,&value)
                    });
                    match result{
                        Ok(Some(path))=>handoff=Some((job,index,path)),
                        Ok(None)=>{},Err(e)=>self.status=e,
                    }
                }
                ui.small("Attachment only; inspect all required inputs before running the destination task.");
            }
        }
        ui.separator();ui.heading("Record JSON");
        let raw=serde_json::to_string_pretty(item).unwrap_or_default();
        let text:String=raw.chars().take(50_000).collect();
        if text.len()<raw.len(){ui.label("Display capped; export contains complete report.");}
        egui::ScrollArea::vertical().show(ui,|ui|{ui.monospace(text);});
        if let Some((job,index,path))=handoff{
            if let Some(slot)=self.project.args_mut(job).get_mut(index){
                *slot=path;
                self.invalidate_report();
                self.job=job;self.family=job.family();self.expert=true;self.page=Page::Analyze;
                self.show_report=false;self.acknowledged=false;
                self.status=format!("Attached draft request for {}. Review remaining inputs and run explicitly.",job.label());
            }
        }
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
            ui.add_enabled_ui(!busy,|ui|{
                ui.horizontal_wrapped(|ui|{
                    for page in Page::ALL{
                        if ui.selectable_label(self.page==page,page.label()).clicked(){
                            self.page=page;self.acknowledged=false;
                            self.show_report=page==Page::Report;self.show_native=false;
                        }
                    }
                });
            });
        });
        egui::Panel::bottom("status").resizable(false).show(ui,|ui|{ui.label(&self.status);});
        egui::Panel::left("assembly").default_size(250.).resizable(true).show(ui,|ui|{self.tree(ui);});
        egui::Panel::right("workflow").default_size(330.).min_size(260.).resizable(true).show(ui,|ui|{
            egui::ScrollArea::vertical().show(ui,|ui|{ui.add_enabled_ui(!busy,|ui|self.inspector(ui));});
        });
        egui::CentralPanel::default().show(ui,|ui|{
            ui.horizontal(|ui|{
                if ui.selectable_label(!self.show_report&&!self.show_native,"Geometry").clicked(){self.show_report=false;self.show_native=false;}
                if ui.selectable_label(self.show_report&&!self.show_native,"Report / review").clicked(){self.show_report=true;self.show_native=false;}
                if ui.selectable_label(self.show_native,"Native interference").clicked(){self.show_native=true;self.show_report=false;}
                if !self.show_report&&!self.show_native{
                    ui.separator();if self.shaded.is_some(){ui.checkbox(&mut self.show_shaded,"Shaded");}if self.report_current&&self.pose_shaded.is_some(){if ui.checkbox(&mut self.show_pose,"Rigid displacement").changed(){self.native_pair=None;}}
                    if self.native_pair.is_some()&&ui.small_button("Clear native pair highlight").clicked(){self.native_pair=None;}for v in View::ALL{ui.selectable_value(&mut self.view,v,v.label());}
                    ui.add(egui::Slider::new(&mut self.zoom,0.3..=4.).text("Zoom"));
                    if ui.small_button("Fit").clicked(){self.zoom=1.;}
                }
            });
            ui.separator();
            if self.show_native{ui.add_enabled_ui(!busy,|ui|self.native_ui(ui));}
            else if self.show_report{ui.add_enabled_ui(!busy,|ui|{if self.show_case_summary{self.case_summary_ui(ui)}else{self.report_ui(ui)}});}
            else if self.show_pose&&self.report_current&&self.pose_shaded.is_some(){
                if self.project.report.as_ref().is_some_and(|r|r.job==Job::RigidQuality){
                    ui.small("Representative measured sample: rigid occurrence motion only; local manufactured face offsets are not applied to display triangles.");
                }
                let replay=self.project.report.as_ref().filter(|r|r.job==Job::ParametricReplay)
                    .and_then(|r|r.payload["targets"].as_array().and_then(|a|a.get(self.report_item)))
                    .zip(self.geometry.as_ref()).and_then(|(t,g)|parametric_view::replay_annotation(&t[if self.replay_nominal{"nominal"}else{"case"}],g));
                if self.project.report.as_ref().is_some_and(|r|r.job==Job::ParametricReplay){
                    ui.small("Rigid occurrence motion only; gold projected dimension and teal perturbed witnesses are exact local model results, not deformed mesh.");
                }
                if let Some(pose)=self.pose_shaded.as_mut(){
                    let phase=if self.replay_nominal{"solved nominal"}else{"local manufactured witness"};
                    pose.show_with_witness(ui,self.view,self.zoom,&mut self.selected,None,self.native_pair.as_ref(),replay.as_ref().map(|a|(a,phase)));
                }
            }
            else if self.show_shaded&&self.shaded.is_some()&&!self.geometry.as_ref().zip(self.selected.as_ref()).is_some_and(|(g,k)|g.parametric_patches.iter().any(|p|&p.key==k)){
                if let Some(shaded)=self.shaded.as_mut(){if shaded.diagnostics>0{ui.colored_label(Color32::YELLOW,format!("Display mesh diagnostics: {}",shaded.diagnostics));}shaded.show(ui,self.view,self.zoom,&mut self.selected,self.dimension.as_ref().map(|d|&d.annotation),self.native_pair.as_ref());}
            }
            else if let Some(preview)=&self.preview{
                if self.geometry.as_ref().is_some_and(|g|!g.parametric_patches.is_empty()){ui.small("Parametric preview: sampled classified interior UV cells only; not full tessellation or trim proof.");}
                if preview.truncated{ui.colored_label(Color32::YELLOW,"Preview segment budget reached.");}
                let contribution=self.project.report.as_ref().filter(|r|self.report_current&&r.job==Job::ParametricContribution)
                    .and_then(|r|r.payload["targets"].as_array().and_then(|v|v.get(self.report_item)))
                    .zip(self.geometry.as_ref()).map(|(item,g)|parametric_view::face_map(item,g));
                if contribution.as_ref().is_some_and(|m|!m.is_empty()){
                    let max=contribution.as_ref().unwrap().values().copied().map(f64::abs).fold(0.0_f64,f64::max);
                    ui.label(format!("Linked-variable share: blue negative · orange positive · gray unavailable · max |share| {:.2}%",max*100.0));
                }
                let nominal=self.project.report.as_ref().filter(|r|self.report_current&&r.job==Job::ParametricTargets)
                    .and_then(|r|r.payload["targets"].as_array().and_then(|v|v.get(self.report_item)))
                    .zip(self.geometry.as_ref()).and_then(|(item,g)|parametric_view::nominal_annotation(item,g));
                if nominal.is_some(){ui.small("Gold: projected nominal dimension · teal: actual native witnesses / projection link.");}
                preview.show(ui,self.view,self.zoom,&mut self.selected,self.dimension.as_ref().map(|d|&d.annotation),self.native_pair.as_ref(),contribution.as_ref(),nominal.as_ref());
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
