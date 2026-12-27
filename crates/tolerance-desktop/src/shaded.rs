//! Bounded desktop software depth buffer over Drafton's actual placed mesh.
//! No numerical analysis uses these display triangles.
use eframe::egui::{self,Color32,Pos2,Rect,Vec2};
use tolerance_drafton_bridge::{display::DisplayMesh,exchange::FaceKey};
use std::collections::BTreeMap;
use crate::viewport::View;
type P=[f64;3];
struct Triangle{p:[P;3],face:u32,occurrence:usize,magnitudes:Option<[f64;3]>}
struct Legend{min:f64,max:f64,posed:usize,unknown:usize,verified:bool}
struct Raster{size:[usize;2],view:View,zoom:f32,selected:Option<FaceKey>,pair:Option<[String;2]>,texture:egui::TextureHandle,pick:Vec<u32>,limited:bool,center:[f64;2],scale:f64}
pub struct Shaded{triangles:Vec<Triangle>,faces:Vec<FaceKey>,occurrences:Vec<String>,cache:Option<Raster>,pub diagnostics:usize,legend:Option<Legend>}
fn camera(v:View,p:P)->P{match v{
    View::XY=>[p[0],-p[1],p[2]],View::XZ=>[p[0],-p[2],-p[1]],View::YZ=>[p[1],-p[2],p[0]],
    View::Iso=>[(p[0]-p[1])/2f64.sqrt(),(p[0]+p[1]-2.*p[2])/6f64.sqrt(),(p[0]+p[1]+p[2])/3f64.sqrt()],
}}
fn edge(a:[f64;2],b:[f64;2],p:[f64;2])->f64{(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])}
fn heat(value:f64,max:f64)->Color32{
    let f=if max>0.{(value/max).clamp(0.,1.)}else{0.};
    let stops=[[32.,96.,220.],[33.,194.,219.],[80.,205.,110.],[245.,210.,58.],[231.,67.,60.]];
    let pos=f*4.;let index=(pos.floor() as usize).min(3);let t=pos-index as f64;
    let rgb:[u8;3]=std::array::from_fn(|i|(stops[index][i]*(1.-t)+stops[index+1][i]*t).round() as u8);
    Color32::from_rgb(rgb[0],rgb[1],rgb[2])
}
impl Shaded{
    pub fn new(mesh:&DisplayMesh)->Self{Self::build(mesh,None)}
    pub fn new_pose(mesh:&DisplayMesh,field:&tolerance_workbench::PoseDisplay)->Self{Self::build(mesh,Some(field))}
    fn build(mesh:&DisplayMesh,field:Option<&tolerance_workbench::PoseDisplay>)->Self{
        let mut triangles=Vec::with_capacity(mesh.triangle_count);let mut faces=Vec::new();let mut index=BTreeMap::new();
        for (i,part) in mesh.parts.iter().enumerate(){
            let posed=field.and_then(|f|f.parts.get(i)).and_then(Option::as_ref);
            for (t,id) in part.triangles.iter().zip(&part.analytic_topology_ids){
                let face=if let Some(id)=id{
                    let k=FaceKey{occurrence_key:part.occurrence_key.clone(),geometry_id:part.geometry_id,topology_id:*id};
                    *index.entry(k.clone()).or_insert_with(||{faces.push(k);faces.len() as u32})
                }else{0};
                let (points,magnitudes)=if let Some(d)=posed{
                    (t.map(|i|d.vertices_mm[i]),Some(t.map(|i|d.magnitudes_mm[i])))
                }else{(t.map(|i|part.vertices_mm[i]),None)};
                triangles.push(Triangle{p:points,face,occurrence:i,magnitudes});
            }
        }
        Self{triangles,faces,occurrences:mesh.parts.iter().map(|p|p.occurrence_key.clone()).collect(),cache:None,diagnostics:mesh.diagnostics.len(),legend:field.map(|f|Legend{min:f.min_mm,max:f.max_mm,posed:f.posed_parts,unknown:f.unmodeled_parts,verified:f.verified})}
    }
    fn render(&self,ctx:&egui::Context,size:[usize;2],view:View,zoom:f32,selected:Option<FaceKey>,pair:Option<[String;2]>)->Raster{
        let [w,h]=size;let mut pixels=vec![Color32::from_rgb(15,23,35);w*h];let mut depth=vec![f64::NEG_INFINITY;w*h];let mut pick=vec![0;w*h];
        let selected_id=selected.as_ref().and_then(|k|self.faces.iter().position(|x|x==k)).map(|i|i as u32+1);
        let(mut lo,mut hi)=([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for t in &self.triangles{for p in t.p{let q=camera(view,p);for j in 0..2{lo[j]=lo[j].min(q[j]);hi[j]=hi[j].max(q[j]);}}}
        let center=[lo[0]/2.+hi[0]/2.,lo[1]/2.+hi[1]/2.];
        let scale=(w as f64*0.88/(hi[0]-lo[0]).max(1e-9)).min(h as f64*0.88/(hi[1]-lo[1]).max(1e-9))*zoom as f64;
        let mut work=0usize;let mut limited=false;
        if scale.is_finite(){'triangles:for t in &self.triangles{
            let q=t.p.map(|p|camera(view,p));
            let p=q.map(|p|[(p[0]-center[0])*scale+w as f64/2.,(p[1]-center[1])*scale+h as f64/2.]);
            let area=edge(p[0],p[1],p[2]);if !area.is_finite()||area.abs()<1e-10{continue}
            let raw_min_x=p.iter().map(|v|v[0]).fold(f64::INFINITY,f64::min);let raw_max_x=p.iter().map(|v|v[0]).fold(f64::NEG_INFINITY,f64::max);
            let raw_min_y=p.iter().map(|v|v[1]).fold(f64::INFINITY,f64::min);let raw_max_y=p.iter().map(|v|v[1]).fold(f64::NEG_INFINITY,f64::max);
            if raw_max_x<0.||raw_max_y<0.||raw_min_x>=w as f64||raw_min_y>=h as f64{continue}
            let x0=raw_min_x.floor().clamp(0.,(w-1) as f64) as usize;let x1=raw_max_x.ceil().clamp(0.,(w-1) as f64) as usize;
            let y0=raw_min_y.floor().clamp(0.,(h-1) as f64) as usize;let y1=raw_max_y.ceil().clamp(0.,(h-1) as f64) as usize;
            work=work.saturating_add((x1-x0+1).saturating_mul(y1-y0+1));
            if work>45_000_000{limited=true;break 'triangles}
            let a:P=std::array::from_fn(|j|q[1][j]-q[0][j]);let b:P=std::array::from_fn(|j|q[2][j]-q[0][j]);
            let n=[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
            let len=n[0].hypot(n[1]).hypot(n[2]);if !len.is_finite()||len<=0.{continue}
            let light=(0.25*n[0]-0.4*n[1]+0.88*n[2]).abs()/len;let f=(0.26+0.74*light.clamp(0.,1.)) as f32;
            let pair_color=pair.as_ref().and_then(|keys|self.occurrences.get(t.occurrence).and_then(|key|{
                if key==&keys[0]{Some(Color32::from_rgb(239,84,75))}
                else if key==&keys[1]{Some(Color32::from_rgb(248,190,65))}else{None}
            }));
            let base=if selected_id==Some(t.face){[250.,177.,72.]}else if t.face==0{[139.,148.,160.]}else{[110.,163.,210.]};
            let color=Color32::from_rgb((base[0]*f) as u8,(base[1]*f) as u8,(base[2]*f) as u8);
            for y in y0..=y1{for x in x0..=x1{
                let pt=[x as f64+0.5,y as f64+0.5];let l0=edge(p[1],p[2],pt)/area;let l1=edge(p[2],p[0],pt)/area;let l2=1.-l0-l1;
                if l0< -1e-10||l1< -1e-10||l2< -1e-10{continue}
                let z=l0*q[0][2]+l1*q[1][2]+l2*q[2][2];let i=y*w+x;
                if z>depth[i]{
                    depth[i]=z;pick[i]=t.face;
                    pixels[i]=if let Some(c)=pair_color{c}else if let Some(legend)=&self.legend{
                        if selected_id==Some(t.face){Color32::from_rgb(250,177,72)}
                        else if let Some(m)=t.magnitudes{heat(l0*m[0]+l1*m[1]+l2*m[2],legend.max)}
                        else{Color32::from_rgb(115,119,130)}
                    }else{color};
                }
            }}
        }}
        let texture=ctx.load_texture("tolerance-shaded",egui::ColorImage::new(size,pixels),egui::TextureOptions::LINEAR);
        Raster{size,view,zoom,selected,pair,texture,pick,limited,center,scale}
    }
    pub fn show(&mut self,ui:&mut egui::Ui,view:View,zoom:f32,selected:&mut Option<FaceKey>,annotation:Option<&tolerance_workbench::Annotation>,pair:Option<&[String;2]>){
        self.show_with_witness(ui,view,zoom,selected,annotation,pair,None)
    }
    pub fn show_with_witness(&mut self,ui:&mut egui::Ui,view:View,zoom:f32,selected:&mut Option<FaceKey>,annotation:Option<&tolerance_workbench::Annotation>,pair:Option<&[String;2]>,witness:Option<(&crate::annotation::ParametricAnnotation,&str)>){
        if let Some(l)=&self.legend{
            ui.label(format!("Rigid-pose displacement (mm), sampled range {:.6} – {:.6} · {} posed mesh parts · {} unmodeled (gray)",l.min,l.max,l.posed,l.unknown));
            ui.horizontal_wrapped(|ui|{
                ui.small("0");for i in 0..5{let (r,_)=ui.allocate_exact_size(Vec2::new(28.,13.),egui::Sense::hover());ui.painter().rect_filled(r,0.,heat(i as f64*l.max/4.,l.max));}ui.small(format!("{:.6} mm",l.max));
                ui.small("Orange: selected analytic face. 1× rigid pose; interpolated sampled magnitude.");
            });
            if !l.verified{ui.colored_label(Color32::YELLOW,"Unverified local solver candidate — not a feasible assembly result.");}
        }
        let (rect,response)=ui.allocate_exact_size(ui.available_size().max(Vec2::new(120.,120.)),egui::Sense::click());
        let ratio=(960./rect.width().max(1.)).min(720./rect.height().max(1.)).min(1.);
        let size=[(rect.width()*ratio).round().max(1.) as usize,(rect.height()*ratio).round().max(1.) as usize];
        if self.cache.as_ref().map_or(true,|r|r.size!=size||r.view!=view||r.zoom!=zoom||r.selected.as_ref()!=selected.as_ref()||r.pair.as_ref()!=pair){
            self.cache=Some(self.render(ui.ctx(),size,view,zoom,selected.clone(),pair.cloned()));
        }
        let r=self.cache.as_ref().unwrap();let painter=ui.painter();
        painter.image(r.texture.id(),rect,Rect::from_min_max(Pos2::ZERO,Pos2::new(1.,1.)),Color32::WHITE);
        if response.clicked(){if let Some(p)=response.interact_pointer_pos(){
            let x=((p.x-rect.left())/rect.width()*size[0] as f32).clamp(0.,(size[0]-1) as f32) as usize;
            let y=((p.y-rect.top())/rect.height()*size[1] as f32).clamp(0.,(size[1]-1) as f32) as usize;
            let id=r.pick[y*size[0]+x];*selected=id.checked_sub(1).and_then(|i|self.faces.get(i as usize)).cloned();ui.ctx().request_repaint();
        }}
        if let Some(a)=annotation{if r.scale.is_finite(){crate::annotation::draw(painter,rect,a,|p|{let q=camera(view,p);rect.center()+Vec2::new(((q[0]-r.center[0])*r.scale/size[0] as f64*rect.width() as f64) as f32,((q[1]-r.center[1])*r.scale/size[1] as f64*rect.height() as f64) as f32)});}}
        if let Some((a,phase))=witness{if r.scale.is_finite(){
            crate::annotation::draw_parametric_labeled(painter,rect,a,phase,|p|{let q=camera(view,p);rect.center()+Vec2::new(((q[0]-r.center[0])*r.scale/size[0] as f64*rect.width() as f64) as f32,((q[1]-r.center[1])*r.scale/size[1] as f64*rect.height() as f64) as f32)});
        }}
        if pair.is_some(){painter.text(rect.left_bottom()+Vec2::new(12.,-12.),egui::Align2::LEFT_BOTTOM,"Native pair occurrence highlight (not contact-face identification)",egui::FontId::proportional(12.),Color32::LIGHT_GRAY);}
        let label=if r.limited{"Partial shaded view: raster budget exceeded"}else if self.legend.is_some(){"Reported rigid pose · display-only displacement · unmodeled parts gray"}else{"Drafton display mesh · depth-buffer shading · unbound faces not selectable"};
        painter.text(rect.left_top()+Vec2::new(12.,12.),egui::Align2::LEFT_TOP,label,egui::FontId::proportional(12.),Color32::LIGHT_GRAY);
    }
}
