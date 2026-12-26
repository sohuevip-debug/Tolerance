//! Finite geometry-backed datum hypotheses and two-part axial span candidates.
//! Neither contact area nor full cylindrical fit proves functional datum intent.
use crate::{contact::{self,TrimInput,ContactPolicy},fit::{self,CylinderTrimInput,FitPolicy},relations::{dot,sub,aligned}};
use serde::Serialize;
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
#[derive(Debug,Serialize)]
pub struct DatumCandidate{
    pub face:FaceKey,pub kind:&'static str,pub matched_faces:Vec<FaceKey>,
    pub direction:[f64;3],pub anchor_mm:[f64;3],
    pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct AxialTarget{
    pub start:FaceKey,pub end:FaceKey,pub direction:[f64;3],
    pub contact_a:FaceKey,pub contact_b:FaceKey,pub nominal_mm:f64,
    pub projected_contact_overlap_mm2:f64,
    pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub datum_candidates:Vec<DatumCandidate>,pub axial_targets:Vec<AxialTarget>,
    pub checked_target_pairs:usize,pub target_search_truncated:bool,pub status:&'static str,
}
pub fn discover(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput)->Result<Report,String>{
    let p=contact::discover(scene,planes,ContactPolicy::default())?;
    let c=fit::discover(scene,cylinders,FitPolicy::default())?;
    if p.truncated||c.truncated{return Err("datum candidate evidence search truncated".into())}
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let normals:BTreeMap<_,_>=planes.planar_patches.iter().map(|p|(&p.face,p.outward_normal)).collect();
    let mut datums:BTreeMap<FaceKey,DatumCandidate>=BTreeMap::new();
    let mut add=|a:&FaceKey,b:&FaceKey,kind:&'static str,direction:[f64;3],anchor_mm:[f64;3]|{
        datums.entry(a.clone()).or_insert_with(||DatumCandidate{face:a.clone(),kind,matched_faces:vec![],direction,anchor_mm,
            requires_engineering_confirmation:true}).matched_faces.push(b.clone());
    };
    for x in &p.candidates{
        for (a,b) in [(&x.a,&x.b),(&x.b,&x.a)]{
            let f=faces.get(a).ok_or("missing contact datum face")?;
            let AnalyticSurface::Plane(q)=&f.surface else{return Err("not a plane datum".into())};
            let exterior=*normals.get(a).ok_or("missing exterior datum normal")?;
            let n=crate::relations::norm(exterior);
            add(a,b,"planar_contact_datum_candidate",exterior.map(|v|v/n),q.point_mm);
        }
    }
    for x in &c.candidates{
        for (a,b,kind) in [(&x.hole,&x.shaft,"hole_axis_datum_candidate"),(&x.shaft,&x.hole,"shaft_axis_datum_candidate")]{
            let f=faces.get(a).ok_or("missing fit datum face")?;
            let AnalyticSurface::Cylinder(q)=&f.surface else{return Err("not a cylinder datum".into())};
            add(a,b,kind,q.axis_direction,q.axis_point_mm);
        }
    }
    let mut group:BTreeMap<&str,Vec<_>>=BTreeMap::new();
    for f in &scene.faces{if let AnalyticSurface::Plane(q)=&f.surface{
        group.entry(f.key.occurrence_key.as_str()).or_default().push((&f.key,q,f.geometric_error_mm));
    }}
    let mut targets=Vec::new();let mut seen=BTreeSet::new();let mut checks=0;let mut truncated=false;
    // Bounded candidate generation, only a two-part path via a verified finite contact.
    // Endpoint planes may be analytic supports without verified finite endpoint trim.
    'contacts:for x in &p.candidates{
        let f=faces.get(&x.a).ok_or("missing planar contact")?;
        let g=faces.get(&x.b).ok_or("missing planar contact")?;
        let (AnalyticSurface::Plane(a),AnalyticSurface::Plane(b))=(&f.surface,&g.surface) else{return Err("invalid planar contact".into())};
        let direction=*normals.get(&x.a).ok_or("missing planar direction")?;
        let direction=direction.map(|v|v/crate::relations::norm(direction));
        for &(ka,pa,ea) in group.get(x.a.occurrence_key.as_str()).ok_or("missing plane group")?{
            if checks>=100_000||targets.len()>=256{truncated=true;break 'contacts}checks+=1;
            if ka==&x.a||!aligned(pa.normal,direction,1e-10)||dot(direction,sub(pa.point_mm,a.point_mm))>=-1e-9_f64.max(ea+f.geometric_error_mm){continue}
            for &(kb,pb,eb) in group.get(x.b.occurrence_key.as_str()).ok_or("missing plane group")?{
                if checks>=100_000||targets.len()>=256{truncated=true;break 'contacts}checks+=1;
                if kb==&x.b||!aligned(pb.normal,direction,1e-10)||dot(direction,sub(pb.point_mm,b.point_mm))<=1e-9_f64.max(eb+g.geometric_error_mm){continue}
                let nominal=dot(direction,sub(pb.point_mm,pa.point_mm));
                if !nominal.is_finite(){return Err("target arithmetic overflow".into())}
                if nominal<=0.||!seen.insert((ka.clone(),kb.clone(),x.a.clone(),x.b.clone())){continue}
                targets.push(AxialTarget{start:ka.clone(),end:kb.clone(),direction,contact_a:x.a.clone(),contact_b:x.b.clone(),
                    nominal_mm:nominal,projected_contact_overlap_mm2:x.projected_overlap_mm2,requires_engineering_confirmation:true});
            }
        }
    }
    targets.sort_by(|a,b|b.projected_contact_overlap_mm2.total_cmp(&a.projected_contact_overlap_mm2).then(a.start.cmp(&b.start)).then(a.end.cmp(&b.end)));
    Ok(Report{document_key:scene.document_key.clone(),datum_candidates:datums.into_values().collect(),axial_targets:targets,
        checked_target_pairs:checks,target_search_truncated:truncated,status:"geometric_hypotheses_only_not_functional_or_standard_datum_assignment"})
}
