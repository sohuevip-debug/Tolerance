//! Reviewed signed normal-profile field on nominal analytic B-Rep.
//! Fixed corresponding normal offsets, not unconstrained closest-point fitting.
use crate::{contact,fit::{self,CylinderTrimInput},floating_envelope::{self,Coupling},relations::{dot,norm,sub},mobility};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::bounded_envelope as be;
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Reference{WorldFixed,Occurrence{occurrence_key:String},DatumFrame{frame_id:String}}
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Geometry{
    PlanarSurface,
    PlanarLine{endpoints_mm:[V;2]},
    CylindricalSurface{angles_rad:Vec<f64>,axial_fractions:Vec<f64>},
    CylindricalCircle{angles_rad:Vec<f64>,axial_fraction:f64},
    CylindricalGenerator{angle_rad:f64,axial_fractions:Vec<f64>},
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Offset{pub nominal_mm:f64,#[serde(default)]pub effects_mm_per_unit:Vec<Coupling>}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Profile{
    pub id:String,pub face:FaceKey,pub source:String,pub confirmed:bool,
    pub confirmed_corresponding_normal_field:bool,
    /// Independent confirmation of affine / piecewise linear node offset interpolation over the modeled support.
    #[serde(default)]pub confirmed_interpolation_model:bool,
    pub reference:Reference,pub geometry:Geometry,
    pub limits_mm:be::Interval,pub offsets:Vec<Offset>,
}
#[derive(Debug,Serialize)]
pub struct Trace{
    pub id:String,pub face:FaceKey,pub nodes_mm:Vec<V>,pub normals_world:Vec<V>,
    pub probe_indices:Vec<usize>,pub coefficients_mm_per_unit:Vec<Vec<f64>>,
    pub interpolation_remainder_mm:f64,pub geometry_error_mm:f64,pub confirmed_interpolation_model:bool,
    pub limits_mm:be::Interval,pub outer_node_bounds_mm:Option<be::Interval>,pub node_outer_within_limits:Option<bool>,
    pub outer_profile_bounds_mm:Option<be::Interval>,
    pub outer_bounds_within_limits:Option<bool>,pub witnessed_node_violation:bool,
}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
fn lerp(a:V,b:V,t:f64)->V{std::array::from_fn(|i|a[i]+t*(b[i]-a[i]))}
fn up(x:f64)->f64{if x==0.{return 0.}if x.is_finite()&&x>0.{f64::from_bits(x.to_bits()+1)}else{x}}
fn down_signed(x:f64)->f64{if !x.is_finite(){x}else if x==0.{-f64::from_bits(1)}else{f64::from_bits(if x>0.{x.to_bits()-1}else{x.to_bits()+1})}}
fn up_signed(x:f64)->f64{if !x.is_finite(){x}else if x==0.{f64::from_bits(1)}else{f64::from_bits(if x>0.{x.to_bits()+1}else{x.to_bits()-1})}}
fn angles(a:&[f64])->bool{(4..=16).contains(&a.len())&&a[0]==0.&&a.iter().all(|x|x.is_finite()&&*x>=0.&&*x<std::f64::consts::TAU)&&a.windows(2).all(|w|w[1]-w[0]>1e-9)&&std::f64::consts::TAU-a[a.len()-1]>1e-9}
fn fractions(a:&[f64])->bool{(2..=8).contains(&a.len())&&a[0]==0.&&a[a.len()-1]==1.&&a.iter().all(|x|x.is_finite())&&a.windows(2).all(|w|w[1]-w[0]>1e-9)}
/// Frame lookup returns starting column for normalized translation/rotation;
/// None means fixed world (either fixed occurrence or explicit world).
pub(crate) fn append(scene:&ValidatedScene,planes:&contact::TrimInput,cylinders:&CylinderTrimInput,profiles:&[Profile],
    domain:&[be::Interval],vars:&BTreeMap<&str,usize>,d:usize,used:&mut BTreeSet<usize>,ids:&mut BTreeSet<String>,
    bodies:&BTreeMap<&str,usize>,fixed:&[String],frames:&BTreeMap<&str,(usize,&str)>,
    origin:V,len:f64,probes:&mut Vec<be::Probe>)->Result<Vec<Trace>,String>{
    if profiles.is_empty(){return Ok(vec![])}
    if profiles.len()>8{return Err("profile field budget exceeded".into())}
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let trims:BTreeMap<_,_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|(&p.face,p)).collect();
    let (bands,_)=fit::validated_bands(scene,cylinders)?;
    let bands:BTreeMap<_,_>=bands.iter().map(|b|(&b.p.face,b)).collect();
    let body_col=|key:&str|->Result<Option<usize>,String>{
        if let Some(i)=bodies.get(key){Ok(Some(6*i))}else if fixed.iter().any(|x|x==key){Ok(None)}else{Err("unmodeled profile occurrence".into())}
    };
    let mut out=Vec::new();let n=domain.len();
    for q in profiles{
        if !q.confirmed||!q.confirmed_corresponding_normal_field||q.id.trim().is_empty()||q.source.trim().is_empty()||
            !ids.insert(q.id.clone())||!q.limits_mm.0.is_finite()||!q.limits_mm.1.is_finite()||q.limits_mm.0>q.limits_mm.1{
            return Err("invalid signed profile field".into())
        }
        let target=body_col(&q.face.occurrence_key)?;
        let reference=match &q.reference{
            Reference::WorldFixed=>None,
            Reference::Occurrence{occurrence_key}=>body_col(occurrence_key)?,
            Reference::DatumFrame{frame_id}=>Some(frames.get(frame_id.as_str()).ok_or("unknown profile datum frame")?.0)
        };
        let motion=|p:V,dir:V|->Vec<f64>{
            let mut row=vec![0.;n];let m=mobility::cross(sub(p,origin),dir);
            for (col,sign) in [(target,1.),(reference,-1.)]{if let Some(c)=col{
                for j in 0..3{row[c+j]+=sign*len*dir[j];row[c+3+j]+=sign*m[j];}
            }}row
        };
        let face=faces.get(&q.face).ok_or("unknown profile B-Rep face")?;
        let mut nodes=Vec::new();let mut normals=Vec::new();let mut remainder=0.;
        match &q.geometry{
            Geometry::PlanarSurface|Geometry::PlanarLine{..}=>{
                let AnalyticSurface::Plane(p)=&face.surface else{return Err("planar profile requires exact plane".into())};
                let trim=trims.get(&q.face).ok_or("planar profile requires finite convex trim")?;
                if trim.vertices_mm.len()<3{return Err("invalid profile trim".into())}
                let (u,v)=contact::basis(p.normal).ok_or("invalid support basis")?;
                let poly=contact::checked_polygon(contact::project(&trim.vertices_mm,trim.vertices_mm[0],u,v))?;
                let candidates=match &q.geometry{Geometry::PlanarSurface=>trim.vertices_mm.clone(),Geometry::PlanarLine{endpoints_mm}=>{
                    if norm(sub(endpoints_mm[1],endpoints_mm[0]))<=1e-9{return Err("degenerate profile line".into())}endpoints_mm.to_vec()
                },_=>unreachable!()};
                for x in candidates{
                    let h=dot(sub(x,p.point_mm),p.normal);
                    if !finite(x)||!h.is_finite()||h.abs()>face.geometric_error_mm.max(1e-9){return Err("profile node outside support".into())}
                    let point=std::array::from_fn(|j|x[j]-h*p.normal[j]);
                    if matches!(&q.geometry,Geometry::PlanarLine{..}){
                        let xy=contact::project(&[point],trim.vertices_mm[0],u,v)[0];
                        for j in 0..poly.len(){let a=poly[j];let b=poly[(j+1)%poly.len()];let c=(b[0]-a[0])*(xy[1]-a[1])-(b[1]-a[1])*(xy[0]-a[0]);
                            if !c.is_finite()||c<0.{return Err("profile line outside finite trim".into())}
                        }
                    }
                    nodes.push(point);normals.push(trim.outward_normal);
                }
            }
            _=>{
                let b=bands.get(&q.face).ok_or("cylindrical profile requires exact full band")?;
                let axis=b.c.axis_direction;let (u,v)=contact::basis(axis).ok_or("invalid cylinder profile basis")?;
                let (ang,z,periodic)=match &q.geometry{
                    Geometry::CylindricalSurface{angles_rad,axial_fractions}=>{if !angles(angles_rad)||!fractions(axial_fractions){return Err("invalid full cylinder grid".into())}(angles_rad.clone(),axial_fractions.clone(),true)},
                    Geometry::CylindricalCircle{angles_rad,axial_fraction}=>{if !angles(angles_rad)||!axial_fraction.is_finite()||!(0.0..=1.0).contains(axial_fraction){return Err("invalid circumferential profile".into())}(angles_rad.clone(),vec![*axial_fraction],true)},
                    Geometry::CylindricalGenerator{angle_rad,axial_fractions}=>{if !angle_rad.is_finite()||*angle_rad<0.||*angle_rad>=std::f64::consts::TAU||!fractions(axial_fractions){return Err("invalid generator line profile".into())}(vec![*angle_rad],axial_fractions.clone(),false)},
                    _=>unreachable!()
                };
                if ang.len()*z.len()>64{return Err("profile grid exceeds 64 nodes".into())}
                let endpoints=b.p.axis_endpoints_mm.map(|p|{let t=dot(sub(p,b.c.axis_point_mm),axis);std::array::from_fn(|i|b.c.axis_point_mm[i]+t*axis[i])});
                let sign=if b.p.material_side==fit::MaterialSide::OutsideRadius{-1.}else{1.};
                let mut amplitude=0.0_f64;
                for &f in &z{
                    let c=lerp(endpoints[0],endpoints[1],f);
                    if periodic{
                        // r·(omega × Rr) = 0. At a fixed axial station the
                        // rigid normal offset is A*cos(theta)+B*sin(theta).
                        let mut sum=0.;
                        for direction in [u,v]{
                            let a=be::affine_interval(&be::Affine{coefficients:motion(c,direction),nominal:0.},domain)?;
                            sum=up(sum+a.0.abs().max(a.1.abs()));
                        }
                        amplitude=amplitude.max(sum);
                    }
                    for &theta in &ang{
                        let radial:V=std::array::from_fn(|j|theta.cos()*u[j]+theta.sin()*v[j]);
                        nodes.push(std::array::from_fn(|j|c[j]+b.c.radius_mm*radial[j]));
                        normals.push(radial.map(|x|sign*x));
                    }
                }
                if periodic{
                    let gap=ang.windows(2).map(|w|up(w[1]-w[0])).fold(up(std::f64::consts::TAU-ang[ang.len()-1]),f64::max);
                    // Linear interpolation error of a twice differentiable
                    // sinusoid <= h^2/8 * sup|f''|. Axial dependence affine.
                    remainder=up(up(up(gap*gap)*0.125)*amplitude);
                }
            }
        }
        if q.offsets.len()!=nodes.len()||nodes.iter().any(|&p|!finite(p))||normals.iter().any(|&v|!finite(v)||(norm(v)-1.).abs()>1e-10)||!remainder.is_finite(){
            return Err("invalid profile grid, unit normals or explicit offset coverage".into())
        }
        let mut probe_indices=Vec::new();let mut coefficients=Vec::new();
        for ((p,dir),offset) in nodes.iter().zip(&normals).zip(&q.offsets){
            if !offset.nominal_mm.is_finite(){return Err("nonfinite profile offset".into())}
            let mut row=motion(*p,*dir);floating_envelope::apply(&offset.effects_mm_per_unit,&mut row,vars,d,1.,used)?;
            probe_indices.push(probes.len());coefficients.push(row.clone());probes.push(be::Probe{coefficients:row,nominal:offset.nominal_mm,limits:q.limits_mm});
        }
        out.push(Trace{id:q.id.clone(),face:q.face.clone(),nodes_mm:nodes,normals_world:normals,probe_indices,
            coefficients_mm_per_unit:coefficients,interpolation_remainder_mm:remainder,geometry_error_mm:face.geometric_error_mm,confirmed_interpolation_model:q.confirmed_interpolation_model,limits_mm:q.limits_mm,
            outer_node_bounds_mm:None,node_outer_within_limits:None,outer_profile_bounds_mm:None,outer_bounds_within_limits:None,witnessed_node_violation:false});
    }Ok(out)
}
/// Sufficient node limits for the entire reviewed interpolated field.
/// Round inward so the node limit plus the outward remainder lies within
/// the original signed zone. None means this sufficient condition is empty,
/// not that the actual interpolated field is infeasible.
pub(crate) fn conservative_node_limits(t:&Trace)->Result<Option<be::Interval>,String>{
    if !t.confirmed_interpolation_model{return Err("whole-field profile requires explicit reviewed interpolation model".into())}
    let e=t.interpolation_remainder_mm;
    if !e.is_finite()||e<0.0||!t.limits_mm.0.is_finite()||!t.limits_mm.1.is_finite()||t.limits_mm.0>t.limits_mm.1{
        return Err("invalid profile interpolation bound".into())
    }
    if e==0.0{return Ok(Some(t.limits_mm))}
    let lo=up_signed(t.limits_mm.0+e);let hi=down_signed(t.limits_mm.1-e);
    if !lo.is_finite()||!hi.is_finite(){return Err("profile contraction arithmetic overflow".into())}
    Ok((lo<=hi).then_some(be::Interval(lo,hi)))
}
pub(crate) fn finish(traces:&mut [Trace],report:&be::Report)->Result<(),String>{
    for t in traces{
        let mut range:Option<be::Interval>=None;
        for &i in &t.probe_indices{
            let q=report.outputs.get(i).ok_or("missing profile node output")?;
            t.witnessed_node_violation|=q.witnessed_violation;
            if let Some(b)=q.outer_bounds_mm{range=Some(range.map_or(b,|a|be::Interval(a.0.min(b.0),a.1.max(b.1))));}
        }
        t.outer_node_bounds_mm=range;
        t.node_outer_within_limits=range.map(|b|b.0>=t.limits_mm.0&&b.1<=t.limits_mm.1);
        if !t.confirmed_interpolation_model{
            // Do not publish a whole-field verdict from unconfirmed node
            // interpolation. Node-only evidence remains available.
            t.outer_profile_bounds_mm=None;t.outer_bounds_within_limits=None;continue
        }
        if let Some(b)=range{
            let e=t.interpolation_remainder_mm;
            let v=if e==0.{b}else{be::Interval(down_signed(b.0-e),up_signed(b.1+e))};
            if !v.0.is_finite()||!v.1.is_finite(){return Err("profile envelope overflow".into())}
            t.outer_profile_bounds_mm=Some(v);t.outer_bounds_within_limits=Some(v.0>=t.limits_mm.0&&v.1<=t.limits_mm.1);
        }
    }Ok(())
}
