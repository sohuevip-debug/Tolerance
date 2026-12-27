//! Orthographic/isometric schematic of verified finite trim witnesses and sampled reviewed parametric interiors.
//! No tessellated solid, hidden-line removal or full geometry rendering.
use eframe::egui::{self,Color32,Pos2,Stroke,Vec2};
use tolerance_workbench::Geometry;
use tolerance_drafton_bridge::exchange::{FaceKey,AnalyticSurface};
use std::collections::BTreeMap;
type P=[f64;3];
#[derive(Clone,Copy,PartialEq,Eq)]
pub enum View{Iso,XY,XZ,YZ}
impl View{
    pub const ALL:[Self;4]=[Self::Iso,Self::XY,Self::XZ,Self::YZ];
    pub fn label(self)->&'static str{match self{Self::Iso=>"Iso",Self::XY=>"XY",Self::XZ=>"XZ",Self::YZ=>"YZ"}}
    fn project(self,p:P)->[f64;2]{match self{Self::Iso=>[(p[0]-p[1])*0.7071067811865475,(p[0]+p[1])*0.408248290463863-p[2]*0.816496580927726],
        Self::XY=>[p[0],-p[1]],Self::XZ=>[p[0],-p[2]],Self::YZ=>[p[1],-p[2]]}}
}
struct Segment{key:FaceKey,a:P,b:P,axis:bool}
pub struct Preview{segments:Vec<Segment>,pub truncated:bool}
fn cross(a:P,b:P)->P{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
impl Preview{
    pub fn new(g:&Geometry)->Self{
        let mut segments=Vec::new();let mut truncated=false;
        let mut add=|key:&FaceKey,a:P,b:P,axis|{
            if segments.len()>=80_000{truncated=true;return}
            segments.push(Segment{key:key.clone(),a,b,axis});
        };
        for p in &g.planes.planar_patches{
            if !p.exact_single_convex_loop{continue}
            for i in 0..p.vertices_mm.len(){add(&p.face,p.vertices_mm[i],p.vertices_mm[(i+1)%p.vertices_mm.len()],false)}
        }
        let faces:BTreeMap<_,_>=g.scene.faces.iter().map(|f|(&f.key,f)).collect();
        for p in &g.cylinders.cylinders{
            if !p.exact_full_band{continue}
            let Some(f)=faces.get(&p.face)else{continue};
            let AnalyticSurface::Cylinder(c)=&f.surface else{continue};
            let n=c.axis_direction;let seed=if n[0].abs()<0.8{[1.,0.,0.]}else{[0.,1.,0.]};
            let u=cross(n,seed);let len=u.iter().map(|x|x*x).sum::<f64>().sqrt();if len<=1e-14{continue}
            let u=u.map(|x|x/len);let v=cross(n,u);
            let point=|center:P,i:usize|{let t=std::f64::consts::TAU*i as f64/24.;std::array::from_fn(|k|center[k]+c.radius_mm*(u[k]*t.cos()+v[k]*t.sin()))};
            for center in p.axis_endpoints_mm{for i in 0..24{add(&p.face,point(center,i),point(center,i+1),false)}}
            for i in [0,6,12,18]{add(&p.face,point(p.axis_endpoints_mm[0],i),point(p.axis_endpoints_mm[1],i),false)}
            add(&p.face,p.axis_endpoints_mm[0],p.axis_endpoints_mm[1],true);
        }
        // Display-only chart grid. Draw edges only for cells certified inside
        // by the supplied linear trim classifier; no fabricated triangle map.
        use tolerance_drafton_bridge::trim_domain::CellClass;
        for p in g.parametric_patches.iter().take(512){
            let Some(trim)=&p.patch.trim_domain else{continue};
            let n=12usize;
            let lerp=|r:[f64;2],i:usize|r[0]+(r[1]-r[0])*(i as f64/n as f64);
            for i in 0..n{for j in 0..n{
                let u=[lerp(p.patch.u,i),lerp(p.patch.u,i+1)];let v=[lerp(p.patch.v,j),lerp(p.patch.v,j+1)];
                if trim.classify_cell(u,v)!=CellClass::Inside{continue}
                let points=[p.sample(u[0],v[0]),p.sample(u[1],v[0]),p.sample(u[1],v[1]),p.sample(u[0],v[1])];
                if let [Ok(a),Ok(b),Ok(c),Ok(d)]=points{
                    for (a,b) in [(a,b),(b,c),(c,d),(d,a)]{add(&p.key,a.point_mm,b.point_mm,false)}
                }
            }}
        }
        if g.parametric_patches.len()>512{truncated=true;}
        Self{segments,truncated}
    }
    pub fn show(&self,ui:&mut egui::Ui,view:View,zoom:f32,selected:&mut Option<FaceKey>,annotation:Option<&tolerance_workbench::Annotation>,pair:Option<&[String;2]>,contribution:Option<&BTreeMap<FaceKey,f64>>,parametric:Option<&crate::annotation::ParametricAnnotation>){
        let size=ui.available_size().max(Vec2::new(100.,100.));
        let (rect,response)=ui.allocate_exact_size(size,egui::Sense::click());
        let painter=ui.painter().with_clip_rect(rect);
        painter.rect_filled(rect,8.,Color32::from_rgb(15,23,35));
        if self.segments.is_empty()&&parametric.is_none(){painter.text(rect.center(),egui::Align2::CENTER_CENTER,"No supported finite trim witnesses",egui::FontId::proportional(14.),Color32::GRAY);return}
        let(mut lo,mut hi)=([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for s in &self.segments{for q in [view.project(s.a),view.project(s.b)]{for j in 0..2{lo[j]=lo[j].min(q[j]);hi[j]=hi[j].max(q[j]);}}}
        if let Some(a)=parametric{for q in [a.a,a.b,a.start,a.end].map(|p|view.project(p)){for j in 0..2{lo[j]=lo[j].min(q[j]);hi[j]=hi[j].max(q[j]);}}}
        let center=[lo[0]/2.+hi[0]/2.,lo[1]/2.+hi[1]/2.];
        let scale=((rect.width() as f64*0.88)/(hi[0]-lo[0]).max(1e-9)).min((rect.height() as f64*0.88)/(hi[1]-lo[1]).max(1e-9))*zoom as f64;
        if !scale.is_finite(){return}
        let map=|p:P|{let q=view.project(p);rect.center()+Vec2::new(((q[0]-center[0])*scale) as f32,((q[1]-center[1])*scale) as f32)};
        let click=if response.clicked(){response.interact_pointer_pos()}else{None};let mut best:Option<(f32,&FaceKey)>=None;
        let contribution_max=contribution.map(|m|m.values().copied().map(f64::abs).fold(0.0_f64,f64::max)).unwrap_or(0.0);
        for s in &self.segments{
            let a=map(s.a);let b=map(s.b);
            if !a.x.is_finite()||!a.y.is_finite()||!b.x.is_finite()||!b.y.is_finite(){continue}
            let active=selected.as_ref()==Some(&s.key);
            let color=if pair.is_some_and(|p|p[0]==s.key.occurrence_key){Color32::from_rgb(239,84,75)}else if pair.is_some_and(|p|p[1]==s.key.occurrence_key){Color32::from_rgb(248,190,65)}else if active{Color32::from_rgb(249,177,72)}else if let Some(m)=contribution{
                if let Some(x)=m.get(&s.key){
                    let t=(x.abs()/contribution_max.max(1e-15)).clamp(0.0,1.0);
                    let blend=|a:f64,b:f64|(a+(b-a)*t).round() as u8;
                    if *x<0.0{Color32::from_rgb(blend(85.0,55.0),blend(90.0,160.0),blend(100.0,245.0))}
                    else{Color32::from_rgb(blend(85.0,245.0),blend(90.0,125.0),blend(100.0,50.0))}
                }else{Color32::from_rgb(70,77,88)}
            }else if s.axis{Color32::from_rgb(82,185,161)}else{Color32::from_rgb(123,164,209)};
            painter.line_segment([a,b],Stroke::new(if active{2.8}else{1.},color));
            if let Some(p)=click{
                let ab=b-a;let l=ab.length_sq();let t=if l>0.{((p-a).dot(ab)/l).clamp(0.,1.)}else{0.};
                let d=p.distance(a+ab*t);
                if d<8.&&best.as_ref().map_or(true,|(old,_)|d<*old){best=Some((d,&s.key))}
            }
        }
        if click.is_some(){*selected=best.map(|(_,key)|key.clone())}
        if let Some(a)=parametric{crate::annotation::draw_parametric(&painter,rect,a,map);}
        else if let Some(a)=annotation{crate::annotation::draw(&painter,rect,a,map);}
        painter.text(Pos2::new(rect.left()+12.,rect.top()+12.),egui::Align2::LEFT_TOP,
            "Finite trim schematic · no solid visibility / collision rendering",egui::FontId::proportional(12.),Color32::LIGHT_GRAY);
    }
}
