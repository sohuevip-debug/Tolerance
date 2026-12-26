//! Joint finite translations with fixed nominal orientations. Convex
//! analytic constraints, finite trim verification after solving. No full
//! solid collision, contact forces, arbitrary rotations or equilibrium.
use crate::{contact,fit,relations::{dot,norm,sub},mobility::cross};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::contact_projection::{self as solver,Body,Constraint,Domain,V};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Part{
    pub occurrence_key:String,pub preferred_mm:V,pub lower_mm:V,pub upper_mm:V,
}
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Mate{
    Planar{a:FaceKey,b:FaceKey,gap_limits_mm:[f64;2],min_projected_overlap_mm2:f64},
    Cylinder{hole:FaceKey,shaft:FaceKey,hole_radius_delta_mm:f64,shaft_radius_delta_mm:f64,
        min_radial_clearance_mm:f64,min_axial_overlap_mm:f64},
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,pub parts:Vec<Part>,pub mates:Vec<Mate>,
    pub residual_mm:f64,pub max_iterations:usize,
}
#[derive(Debug,Serialize)]
pub struct MateResult{
    pub kind:&'static str,pub a:FaceKey,pub b:FaceKey,pub signed_clearance_mm:f64,
    pub projected_overlap_mm2:Option<f64>,pub axial_overlap_mm:Option<f64>,
    pub geometry_error_sum_mm:f64,pub nominal_mate_pass:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,pub occurrence_keys:Vec<String>,
    pub solver:solver::Report,pub mates:Vec<MateResult>,pub verified_nominal_feasible:bool,pub status:&'static str,
}
fn add(a:V,b:V)->V{std::array::from_fn(|i|a[i]+b[i])}
fn scale(a:V,s:f64)->V{a.map(|x|x*s)}
fn perpendicular(a:V,n:V)->V{sub(a,scale(n,dot(a,n)))}
fn unit(a:V)->Result<V,String>{let n=norm(a);if !n.is_finite()||n<1e-14{return Err("invalid direction".into())}Ok(scale(a,1./n))}
fn endpoints(p:[V;2],origin:V,n:V)->[f64;2]{let a=dot(sub(p[0],origin),n);let b=dot(sub(p[1],origin),n);[a.min(b),a.max(b)]}
enum Check<'a>{
    Plane{a:&'a contact::PlanarPatch,b:&'a contact::PlanarPatch,ia:usize,ib:usize,n:V,nominal:f64,limits:[f64;2],area:f64,error:f64},
    Cylinder{a:&'a fit::CylinderPatch,b:&'a fit::CylinderPatch,ia:usize,ib:usize,n:V,offset:V,clearance:f64,
        h:[f64;2],s:[f64;2],min_gap:f64,min_overlap:f64,error:f64},
}
pub fn evaluate(scene:&ValidatedScene,planes:&contact::TrimInput,cylinders:&fit::CylinderTrimInput,s:&Scenario)->Result<Report,String>{
    if scene.document_key!=s.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||s.parts.len()<2||s.parts.len()>64||
        s.mates.is_empty()||s.mates.len()>256||!s.residual_mm.is_finite()||s.residual_mm<=0.||s.residual_mm>0.01{
        return Err("invalid or stale reviewed translation assembly".into())
    }
    // Existing validators check all trim witnesses against exact support
    // and reject duplicate or malformed input before pair discovery.
    contact::discover(scene,planes,contact::ContactPolicy{max_pairs:1,..Default::default()})?;
    fit::discover(scene,cylinders,fit::FitPolicy{max_pairs:1,..Default::default()})?;
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let plane_map:BTreeMap<_,_>=planes.planar_patches.iter().map(|p|(&p.face,p)).collect();
    let cylinder_map:BTreeMap<_,_>=cylinders.cylinders.iter().map(|p|(&p.face,p)).collect();
    let mut index=BTreeMap::new();let mut bodies=Vec::new();
    for (i,p) in s.parts.iter().enumerate(){
        if p.occurrence_key.trim().is_empty()||index.insert(p.occurrence_key.as_str(),i).is_some()||
            !scene.faces.iter().any(|f|f.key.occurrence_key==p.occurrence_key){return Err("unknown or duplicate part".into())}
        bodies.push(Body{preferred:p.preferred_mm,lower:p.lower_mm,upper:p.upper_mm});
    }
    if !s.parts.iter().any(|p|p.lower_mm==p.upper_mm){return Err("at least one fixed occurrence required".into())}
    let pair=|a:&FaceKey,b:&FaceKey|->Result<(usize,usize,f64),String>{
        let ia=*index.get(a.occurrence_key.as_str()).ok_or("missing part")?;
        let ib=*index.get(b.occurrence_key.as_str()).ok_or("missing part")?;
        if ia==ib{return Err("same occurrence mate".into())}
        let ea=faces.get(a).ok_or("unknown exact face")?.geometric_error_mm;
        let eb=faces.get(b).ok_or("unknown exact face")?.geometric_error_mm;
        Ok((ia,ib,ea+eb))
    };
    let mut constraints=Vec::new();let mut checks=Vec::new();let mut seen=BTreeSet::new();
    for m in &s.mates{
        match m{
            Mate::Planar{a,b,gap_limits_mm:l,min_projected_overlap_mm2:area}=>{
                let(ia,ib,error)=pair(a,b)?;
                if !seen.insert((a.min(b),a.max(b)))||l.iter().any(|x|!x.is_finite())||l[0]<0.||l[0]>l[1]||!area.is_finite()||*area<=0.{return Err("invalid planar mate limits".into())}
                let pa=*plane_map.get(a).ok_or("missing plane trim")?;let pb=*plane_map.get(b).ok_or("missing plane trim")?;
                if !pa.exact_single_convex_loop||!pb.exact_single_convex_loop{return Err("unsupported finite plane trim".into())}
                let n=unit(pa.outward_normal)?;let nb=unit(pb.outward_normal)?;
                if dot(n,nb)>=0.||norm(cross(n,nb))>1e-10{return Err("planar mate requires opposed parallel planes".into())}
                let nominal=dot(sub(pb.vertices_mm[0],pa.vertices_mm[0]),n);
                constraints.push(Constraint{a:ia,b:ib,domain:Domain::Slab{axis:n,lower:l[0]-nominal,upper:l[1]-nominal}});
                checks.push(Check::Plane{a:pa,b:pb,ia,ib,n,nominal,limits:*l,area:*area,error});
            }
            Mate::Cylinder{hole,shaft,hole_radius_delta_mm:dh,shaft_radius_delta_mm:ds,min_radial_clearance_mm:g,min_axial_overlap_mm:o}=>{
                let(ia,ib,error)=pair(hole,shaft)?;
                if !seen.insert((hole.min(shaft),hole.max(shaft)))||[dh,ds,g,o].iter().any(|v|!v.is_finite())||*g<0.||*o<=0.{return Err("invalid cylinder mate limits".into())}
                let a=*cylinder_map.get(hole).ok_or("missing hole trim")?;let b=*cylinder_map.get(shaft).ok_or("missing shaft trim")?;
                if !a.exact_full_band||!b.exact_full_band||a.material_side!=fit::MaterialSide::OutsideRadius||b.material_side!=fit::MaterialSide::InsideRadius{
                    return Err("full-band hole/shaft material evidence required".into())
                }
                let AnalyticSurface::Cylinder(h)=&faces[hole].surface else{return Err("hole not cylinder".into())};
                let AnalyticSurface::Cylinder(t)=&faces[shaft].surface else{return Err("shaft not cylinder".into())};
                let n=unit(h.axis_direction)?;
                if norm(cross(n,t.axis_direction))>1e-10{return Err("translation solver requires parallel cylinder axes".into())}
                let (rh,rs)=(h.radius_mm+dh,t.radius_mm+ds);
                if !rh.is_finite()||!rs.is_finite()||rh<=0.||rs<=0.{return Err("nonpositive perturbed cylinder radius".into())}
                let clearance=rh-rs;let radius=clearance-g;
                // Negative radial budget is impossible even with concentric axes.
                if radius<0.{return Err(format!("negative radial budget: {radius} mm; ideal rigid fit cannot satisfy minimum clearance"))}
                let offset=perpendicular(sub(t.axis_point_mm,h.axis_point_mm),n);
                let ha=endpoints(a.axis_endpoints_mm,h.axis_point_mm,n);let sa=endpoints(b.axis_endpoints_mm,h.axis_point_mm,n);
                if ha[1]-ha[0]<*o||sa[1]-sa[0]<*o{return Err("requested overlap exceeds a finite band length".into())}
                constraints.push(Constraint{a:ia,b:ib,domain:Domain::RadialDisk{axis:n,offset,radius}});
                constraints.push(Constraint{a:ia,b:ib,domain:Domain::Slab{axis:n,lower:ha[0]+o-sa[1],upper:ha[1]-o-sa[0]}});
                checks.push(Check::Cylinder{a,b,ia,ib,n,offset,clearance,h:ha,s:sa,min_gap:*g,min_overlap:*o,error});
            }
        }
    }
    let sol=solver::solve(&bodies,&constraints,s.residual_mm,s.max_iterations)?;
    let x=&sol.translations_mm;let mut results=Vec::new();
    for check in checks{
        let r=match check{
            Check::Plane{a,b,ia,ib,n,nominal,limits,area,error}=>{
                let relative=sub(x[ib],x[ia]);let gap=nominal+dot(relative,n);
                let (u,v)=contact::basis(n).ok_or("invalid trim projection")?;
                let pa=contact::checked_polygon(contact::project(&a.vertices_mm,a.vertices_mm[0],u,v))?;
                let moved:Vec<_>=b.vertices_mm.iter().map(|p|add(*p,relative)).collect();
                let pb=contact::checked_polygon(contact::project(&moved,a.vertices_mm[0],u,v))?;
                let overlap=contact::overlap(pa,&pb)?;
                MateResult{kind:"parallel_planar_gap",a:a.face.clone(),b:b.face.clone(),signed_clearance_mm:gap,projected_overlap_mm2:Some(overlap),axial_overlap_mm:None,
                    geometry_error_sum_mm:error,nominal_mate_pass:gap>=limits[0]-s.residual_mm&&gap<=limits[1]+s.residual_mm&&overlap>=area}
            }
            Check::Cylinder{a,b,ia,ib,n,offset,clearance,h,s:span,min_gap,min_overlap,error}=>{
                let relative=sub(x[ib],x[ia]);let radial=clearance-norm(add(offset,perpendicular(relative,n)));
                let shift=dot(relative,n);let overlap=h[1].min(span[1]+shift)-h[0].max(span[0]+shift);
                MateResult{kind:"parallel_full_band_radial_gap",a:a.face.clone(),b:b.face.clone(),signed_clearance_mm:radial,projected_overlap_mm2:None,
                    axial_overlap_mm:Some(overlap),geometry_error_sum_mm:error,nominal_mate_pass:radial>=min_gap-s.residual_mm&&overlap>=min_overlap-s.residual_mm}
            }
        };results.push(r);
    }
    let verified=sol.feasible_within_residual&&results.iter().all(|m|m.nominal_mate_pass);
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),source:s.source.clone(),
        occurrence_keys:s.parts.iter().map(|p|p.occurrence_key.clone()).collect(),solver:sol,mates:results,verified_nominal_feasible:verified,
        status:if verified{"nominal_translation_constraints_verified_not_whole_solid_collision"}else{"not_verified_no_global_infeasibility_certificate"}})
}
#[cfg(test)]
mod tests{
    use super::*;use tolerance_drafton_bridge::exchange::Exchange;
    fn fixture()->(ValidatedScene,contact::TrimInput,fit::CylinderTrimInput,Scenario){
        let e:Exchange=serde_json::from_str(include_str!("../../../examples/assembly.exchange.json")).unwrap();
        (e.validate().unwrap(),serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap(),
            serde_json::from_str(include_str!("../../../examples/assembly.cylinders.json")).unwrap(),
            serde_json::from_str(include_str!("../../../examples/assembly.translation-contact.json")).unwrap())
    }
    #[test]fn joint_mates_and_radial_clearance(){
        let(e,p,c,s)=fixture();let r=evaluate(&e,&p,&c,&s).unwrap();
        assert!(r.verified_nominal_feasible);assert_eq!(r.solver.translations_mm[0],[0.;3]);
        assert!((r.mates[1].signed_clearance_mm-0.02).abs()<1e-7);
        assert!(r.mates[0].projected_overlap_mm2.unwrap()>0.5);
    }
    #[test]fn interference_and_unverified_trim(){
        let(e,p,c,mut s)=fixture();
        if let Mate::Cylinder{shaft_radius_delta_mm,..}=&mut s.mates[1]{*shaft_radius_delta_mm=0.2;}
        assert!(evaluate(&e,&p,&c,&s).is_err());
        let(e,p,c,mut s)=fixture();
        if let Mate::Planar{min_projected_overlap_mm2,..}=&mut s.mates[0]{*min_projected_overlap_mm2=100.;}
        assert!(!evaluate(&e,&p,&c,&s).unwrap().verified_nominal_feasible);
    }
}
