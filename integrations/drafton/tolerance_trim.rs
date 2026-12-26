//! Conservative Drafton-side native planar trim exporter. This module is
//! compiled in Drafton, never in the standalone Tolerance workspace.
use cad_ir::{Document,GeometryData,topology::{BRepTopology,BRepFace,CurveGeometry,SurfaceGeometry,WireRole}};
use cad_ir_consumer::{ConsumedScene,ConsumedModelRef};
use cadrum::{DVec3,Face,Solid,SurfaceKind};
use crate::exact_geometry::ExactGeometryBundle;
use serde_json::{json,Value};
use std::collections::HashSet;

fn vec(a:[f64;3])->DVec3{DVec3::from_array(a)}
fn rigid(m:&[f64;16])->bool{
    if !m.iter().all(|v|v.is_finite())||m[3].abs()>1e-12||m[7].abs()>1e-12||m[11].abs()>1e-12||(m[15]-1.).abs()>1e-12{return false}
    let x=vec([m[0],m[1],m[2]]);let y=vec([m[4],m[5],m[6]]);let z=vec([m[8],m[9],m[10]]);
    [x,y,z].iter().all(|v|(v.length_squared()-1.).abs()<1e-10)&&x.dot(y).abs()<1e-10&&x.dot(z).abs()<1e-10&&y.dot(z).abs()<1e-10
}
fn rotate(m:&[f64;16],p:DVec3)->DVec3{
    vec([m[0],m[1],m[2]])*p.x+vec([m[4],m[5],m[6]])*p.y+vec([m[8],m[9],m[10]])*p.z
}
fn world(m:&[f64;16],p:DVec3)->DVec3{rotate(m,p)+vec([m[12],m[13],m[14]])}

/// Only native-mm models for the initial acceptance gate. The CAD-IR and
/// recovered OCCT local coordinates must agree; non-mm conventions are not
/// silently assumed until unit parity has been established on real models.
pub fn build_planar_trim(document_key:&str,doc:&Document,scene:&ConsumedScene,bundle:&ExactGeometryBundle)->Result<Value,String>{
    if document_key.trim().is_empty(){return Err("document revision required".into())}
    let mut patches=Vec::new();let mut skipped=0usize;let mut seen=HashSet::new();
    for placed in &scene.exact_geometries{
        let key=match placed.identity{
            ConsumedModelRef::Node{node_id,..}=>format!("node/{}",node_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,..}=>format!("occurrence/{}",occurrence_id.0),
        };
        let key=format!("{key}/geometry/{}",placed.geometry_id.0);
        if !seen.insert(key.clone()){return Err("duplicate placed geometry".into())}
        if placed.viewport_model_index.and_then(|i|scene.models.get(i)).is_some_and(|m|m.suppressed){continue}
        let Some(entry)=bundle.entries.get(&placed.geometry_id) else{continue};
        if !entry.capabilities.exact_solid||!entry.capabilities.complete_topology||!entry.capabilities.face_identity_map||
            !entry.capabilities.edge_identity_map||!entry.capabilities.containment_query||entry.capabilities.display_mesh_only{continue}
        if placed.unit_scale_to_mm!=Some(1.)||!rigid(&placed.world_transform.matrix){continue}
        let Some(g)=doc.geometries.get(&placed.geometry_id) else{continue};
        let brep=match &g.data{GeometryData::BRep(b)|GeometryData::Hybrid{brep:b,..}=>b,_=>continue};
        let [solid]=entry.solids.as_slice() else{continue};
        let m=&placed.world_transform.matrix;
        let native_faces:std::collections::HashMap<_,_>=solid.iter_face().map(|f|(f.id(),f)).collect();
        for face in &brep.faces{
            if !matches!(&face.surface,SurfaceGeometry::Plane{..}){continue}
            let Some(native)=entry.occt_face_ids.get(&face.id).and_then(|id|native_faces.get(id)) else{skipped+=1;continue};
            let Some((poly,outward))=planar_witness(brep,face,native,solid,&entry.occt_edge_ids) else{skipped+=1;continue};
            let vertices:Vec<_>=poly.into_iter().map(|p|world(m,p).to_array()).collect();
            let n=rotate(m,outward).normalize().to_array();
            patches.push(json!({"face":{"occurrence_key":key,"geometry_id":placed.geometry_id.0,"topology_id":face.id.0},
                "exact_single_convex_loop":true,"vertices_mm":vertices,"outward_normal":n}));
        }
    }
    eprintln!("Tolerance planar trim: exported {} faces, skipped {} unsupported or unverifiable planar faces (occurrence-level skips excluded)",patches.len(),skipped);
    Ok(json!({"document_key":document_key,"planar_patches":patches}))
}

fn planar_witness(brep:&BRepTopology,face:&BRepFace,native:&Face,solid:&Solid,
    ids:&std::collections::HashMap<cad_ir::topology::TopologyId,u64>)->Option<(Vec<DVec3>,DVec3)>{
    let SurfaceGeometry::Plane{origin,normal}=&face.surface else{return None};
    let origin=vec(origin.0);let n=vec(normal.0).try_normalize()?;
    if !face.tolerance.is_finite()||face.tolerance<0.||face.tolerance>1e-4{return None}
    let tol=face.tolerance.max(1e-8);
    let support=native.surface()?;
    if !matches!(support.kind,SurfaceKind::Plane)||support.axis_z.try_normalize()?.cross(n).length()>1e-10||
        (support.origin-origin).dot(n).abs()>tol{return None}
    // Require one explicitly closed outer loop and no conflicting wire roles.
    let mut loops=brep.loops.iter().filter(|l|l.face==face.id);
    let l=loops.next()?;
    if loops.next().is_some()||l.role!=WireRole::Outer||!l.is_closed||!(3..=64).contains(&l.coedges.len())||
        (!face.wires.is_empty()&&(face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer])){return None}
    let native_edges:std::collections::HashMap<_,_>=native.iter_edge().map(|e|(e.id(),e)).collect();
    if native_edges.len()!=l.coedges.len(){return None}
    let mut poly=Vec::new();let mut first=None;let mut previous=None;
    let mut used=HashSet::new();
    for id in &l.coedges{
        let c=brep.coedges.iter().find(|e|e.id==*id)?;
        let e=brep.edges.iter().find(|e|e.id==c.edge)?;
        if e.is_closed||e.vertices.len()!=2||!matches!(&e.curve,CurveGeometry::Line{..})||!used.insert(e.id){return None}
        let a=e.oriented_start_vertex(c.orientation)?;let b=e.oriented_end_vertex(c.orientation)?;
        if a==b||previous.is_some_and(|p|p!=a){return None}
        if first.is_none(){first=Some(a)} previous=Some(b);
        let va=vec(brep.vertices.iter().find(|v|v.id==a)?.point.0);
        let vb=vec(brep.vertices.iter().find(|v|v.id==b)?.point.0);
        if !va.is_finite()||!vb.is_finite()||(va-origin).dot(n).abs()>tol||(vb-origin).dot(n).abs()>tol{return None}
        let native_edge=native_edges.get(ids.get(&e.id)?)?;
        let curve=native_edge.nurbs_data()?;
        // A two-pole, degree-one native curve is a straight segment.
        if curve.degree!=1||curve.control_points.len()!=2||curve.periodic{return None}
        let p=native_edge.start_point();let q=native_edge.end_point();
        if !p.is_finite()||!q.is_finite(){return None}
        if !((p.distance(va)<=tol&&q.distance(vb)<=tol)||(q.distance(va)<=tol&&p.distance(vb)<=tol)){return None}
        poly.push(va);
    }
    if first!=previous{return None}
    let mut area_vector=DVec3::ZERO;
    for i in 1..poly.len()-1{area_vector+=(poly[i]-poly[0]).cross(poly[i+1]-poly[0]);}
    let area=area_vector.length()/2.;
    if !area.is_finite()||area<=tol*tol{return None}
    let winding=area_vector.dot(n).signum();
    if winding==0.{return None}
    let mut min_edge=f64::INFINITY;
    for i in 0..poly.len(){
        let j=(i+1)%poly.len();let edge=poly[j]-poly[i];let length=edge.length();
        if !length.is_finite()||length<=tol*10.{return None}min_edge=min_edge.min(length);
        for k in 0..poly.len(){if k!=i&&k!=j{
            if winding*edge.cross(poly[k]-poly[i]).dot(n)<=tol*length{return None}
        }}
    }
    let native_area=native.area();
    if !native_area.is_finite()||(native_area-area).abs()>area*1e-8+tol*min_edge*4.{return None}
    // Native containment establishes material side at strictly interior
    // representative points. Abstain if two distances or samples disagree.
    let center=poly.iter().copied().sum::<DVec3>()/(poly.len() as f64);
    let probe=(tol*32.).max(1e-4);
    if probe*2.>min_edge*0.01{return None}
    let mut side=None;
    for p in std::iter::once(center).chain(poly.iter().map(|v|center*0.9+*v*0.1)){
        for d in [probe,probe*2.]{
            let plus=solid.contains(p+n*d);let minus=solid.contains(p-n*d);
            if plus==minus{return None}
            let outward=if minus{n}else{-n};
            if side.is_some_and(|old:DVec3|old.dot(outward)<0.){return None}
            side=Some(outward);
        }
    }
    Some((poly,side?))
}
