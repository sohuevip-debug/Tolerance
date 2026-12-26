//! Interactive face-pair to nominal axial target and dimension witness.
//! Dimension anchors are not interpreted as manufacturing tolerances.
use crate::{contact::{self,TrimInput},proposal::{self,Target,Proposal},relations::{dot,sub,norm}};
use serde::Serialize;
use serde_json::{json,Value};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
#[derive(Clone,Debug,Serialize)]
pub struct Annotation{
    pub document_key:String,pub start:FaceKey,pub end:FaceKey,pub point_a_mm:[f64;3],pub point_b_mm:[f64;3],
    pub nominal_mm:f64,pub finite_overlap_mm2:Option<f64>,pub support_only:bool,
}
#[derive(Debug,Serialize)]
pub struct Draft{pub target:Target,pub annotation:Annotation,pub path:Option<Proposal>,pub path_error:Option<String>,pub draft_request:Value}
pub fn build(scene:&ValidatedScene,trim:&TrimInput,start:&FaceKey,end:&FaceKey,reverse:bool,source:&str)->Result<Draft,String>{
    if scene.document_key!=trim.document_key||start==end||source.trim().is_empty(){return Err("invalid selected target revision, faces or source".into())}
    let a=scene.faces.iter().find(|f|&f.key==start).ok_or("start face not in exact scene")?;
    let b=scene.faces.iter().find(|f|&f.key==end).ok_or("end face not in exact scene")?;
    let (AnalyticSurface::Plane(pa),AnalyticSurface::Plane(pb))=(&a.surface,&b.surface)else{return Err("axial dimension requires two verified planes; use radial workflow for cylindrical faces".into())};
    let n=norm(pa.normal);if !n.is_finite()||n<1e-14{return Err("invalid start plane".into())}
    let axis=pa.normal.map(|x|if reverse{-x/n}else{x/n});
    if !crate::relations::aligned(axis,pb.normal,1e-10){return Err("selected planes are not parallel".into())}
    // Validate every supplied finite trim before using it for annotations.
    contact::discover(scene,trim,contact::ContactPolicy::default())?;
    let mut base=pa.point_mm;let mut area=None;
    if let (Some(a),Some(b))=(trim.planar_patches.iter().find(|p|&p.face==start&&p.exact_single_convex_loop),
        trim.planar_patches.iter().find(|p|&p.face==end&&p.exact_single_convex_loop)){
        let (u,v)=contact::basis(axis).ok_or("invalid annotation direction")?;
        let origin=a.vertices_mm[0];let x=contact::checked_polygon(contact::project(&a.vertices_mm,origin,u,v))?;
        let y=contact::checked_polygon(contact::project(&b.vertices_mm,origin,u,v))?;
        let overlap=contact::overlap(x.clone(),&y)?;
        if overlap>1e-8{
            let poly=contact::intersection(x,&y)?;
            let xy:[f64;2]=std::array::from_fn(|i|poly.iter().map(|p|p[i]/poly.len() as f64).sum());
            base=std::array::from_fn(|i|origin[i]+xy[0]*u[i]+xy[1]*v[i]);area=Some(overlap);
        }
    }
    let on_plane=|p:[f64;3],normal:[f64;3]|{let t=dot(normal,sub(p,base))/dot(normal,axis);std::array::from_fn(|i|base[i]+t*axis[i])};
    let p:[f64;3]=on_plane(pa.point_mm,pa.normal);let q:[f64;3]=on_plane(pb.point_mm,pb.normal);
    let nominal=dot(axis,sub(pb.point_mm,pa.point_mm));
    if !nominal.is_finite()||p.iter().chain(&q).any(|x|!x.is_finite())||
        (dot(axis,sub(q,p))-nominal).abs()>1e-8*(1.+nominal.abs()){return Err("annotation numeric closure failed".into())}
    let target=Target{start:start.clone(),end:end.clone(),direction:axis};
    let (path,path_error)=match proposal::propose(scene,trim,&target){Ok(p)=>(Some(p),None),Err(e)=>(None,Some(e))};
    let draft_request=json!({"document_key":scene.document_key,"targets":[{"id":"selected-axial","source":source,"target":target,"acceptance_limits_mm":null}]});
    Ok(Draft{target,annotation:Annotation{document_key:scene.document_key.clone(),start:start.clone(),end:end.clone(),
        point_a_mm:p,point_b_mm:q,nominal_mm:nominal,finite_overlap_mm2:area,support_only:area.is_none()},path,path_error,draft_request})
}
