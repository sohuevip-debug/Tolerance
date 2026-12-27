//! Local bounded SE(3) pose feasibility for confirmed analytic mates.
//! Only opposed planar patches and parallel full cylindrical bands at the
//! accepted pose; orientation, finite overlap and gap rechecked after solve.
use crate::{contact,fit,finite_position::{self as pose,Pose},translation_contact::Mate,relations::{dot,norm,sub},mobility::cross};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::bounded_lm;
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Part{
    pub occurrence_key:String,pub pivot_mm:V,pub initial_translation_mm:V,pub initial_rotation_rad:V,
    pub translation_bounds_mm:[V;2],pub rotation_bounds_rad:[V;2],
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,pub parts:Vec<Part>,pub mates:Vec<Mate>,
    pub rotation_scale_mm:f64,pub residual_mm:f64,pub parallel_tolerance_rad:f64,pub max_iterations:usize,
}
#[derive(Debug,Serialize)]
pub struct PartPose{pub occurrence_key:String,pub pose:Pose}
#[derive(Debug,Serialize)]
pub struct MateResult{
    pub a:FaceKey,pub b:FaceKey,pub kind:&'static str,pub angle_error_rad:f64,
    pub clearance_min_mm:f64,pub clearance_max_mm:f64,pub overlap_mm2:Option<f64>,pub axial_overlap_mm:Option<f64>,
    pub geometry_error_sum_mm:f64,pub verified:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,pub rotation_scale_mm:f64,
    pub parts:Vec<PartPose>,pub solver:bounded_lm::Report,pub mates:Vec<MateResult>,pub verified_nominal_feasible:bool,pub status:&'static str,
}
fn unit(v:V)->Result<V,String>{let n=norm(v);if !n.is_finite()||n<1e-14{return Err("invalid normal".into())}Ok(v.map(|x|x/n))}
fn add(a:V,b:V)->V{std::array::from_fn(|i|a[i]+b[i])}
fn limit(lo:f64,hi:f64,v:f64)->f64{(lo-v).max(v-hi).max(0.)}
fn range(v:impl Iterator<Item=f64>)->[f64;2]{
    v.fold([f64::INFINITY,f64::NEG_INFINITY],|a,b|[a[0].min(b),a[1].max(b)])
}
fn signed_angle(a:V,b:V)->f64{norm(cross(a,b)).atan2(dot(a,b))}
enum Check<'a>{
    Plane{a:&'a contact::PlanarPatch,b:&'a contact::PlanarPatch,ia:usize,ib:usize,na:V,nb:V,limits:[f64;2],area:f64,error:f64},
    Cylinder{a:&'a fit::CylinderPatch,b:&'a fit::CylinderPatch,ia:usize,ib:usize,na:V,nb:V,sign:f64,hole_radius:f64,shaft_radius:f64,min_gap:f64,min_overlap:f64,error:f64},
}
#[derive(Clone,Copy,Debug,Default)]
pub(crate) struct Variation{pub offset_mm:V,pub radius_delta_mm:f64}
pub(crate) type Variations=BTreeMap<FaceKey,Variation>;
fn variation(map:&Variations,face:&FaceKey)->Variation{map.get(face).copied().unwrap_or_default()}
struct Eval{residuals:Vec<f64>,result:MateResult}
fn eval(check:&Check<'_>,poses:&[Pose],s:&Scenario,variations:&Variations,verify:bool)->Result<Eval,String>{
    let mut r=Vec::new();
    let result=match check{
        Check::Plane{a,b,ia,ib,na,nb,limits,area,error}=>{
            let (pa,pb)=(&poses[*ia],&poses[*ib]);
            let n=unit(pose::rotate(*na,pa.rotation_vector_rad))?;let m=unit(pose::rotate(*nb,pb.rotation_vector_rad))?;
            let da=variation(variations,&a.face).offset_mm;let db=variation(variations,&b.face).offset_mm;
            let av:Vec<_>=a.vertices_mm.iter().map(|v|pose::transform(add(*v,da),pa)).collect();
            let bv:Vec<_>=b.vertices_mm.iter().map(|v|pose::transform(add(*v,db),pb)).collect();
            r.extend(add(n,m).map(|v|v*s.rotation_scale_mm));
            let g=range(bv.iter().map(|p|dot(sub(*p,av[0]),n)).chain(av.iter().map(|p|dot(sub(*p,bv[0]),m))));
            r.push(limit(limits[0],limits[1],g[0]));r.push(limit(limits[0],limits[1],g[1]));
            let angle=signed_angle(n,m.map(|v|-v));
            let mut overlap=None;
            if verify&&angle<=s.parallel_tolerance_rad{
                let (u,v)=contact::basis(n).ok_or("invalid planar basis")?;
                let x=contact::checked_polygon(contact::project(&av,av[0],u,v))?;
                let y=contact::checked_polygon(contact::project(&bv,av[0],u,v))?;
                overlap=Some(contact::overlap(x,&y)?);
            }
            MateResult{a:a.face.clone(),b:b.face.clone(),kind:"finite_pose_parallel_planar",angle_error_rad:angle,clearance_min_mm:g[0],clearance_max_mm:g[1],
                overlap_mm2:overlap,axial_overlap_mm:None,geometry_error_sum_mm:*error,verified:verify&&angle<=s.parallel_tolerance_rad&&
                g[0]>=limits[0]-s.residual_mm&&g[1]<=limits[1]+s.residual_mm&&overlap.is_some_and(|x|x>=*area)}
        }
        Check::Cylinder{a,b,ia,ib,na,nb,sign,hole_radius,shaft_radius,min_gap,min_overlap,error}=>{
            let (pa,pb)=(&poses[*ia],&poses[*ib]);
            let n=unit(pose::rotate(*na,pa.rotation_vector_rad))?;let m=unit(pose::rotate(*nb,pb.rotation_vector_rad))?.map(|v|v*sign);
            r.extend(sub(n,m).map(|v|v*s.rotation_scale_mm));
            let da=variation(variations,&a.face);let db=variation(variations,&b.face);
            let clearance=hole_radius+da.radius_delta_mm-shaft_radius-db.radius_delta_mm;
            let av=a.axis_endpoints_mm.map(|p|pose::transform(add(p,da.offset_mm),pa));let bv=b.axis_endpoints_mm.map(|p|pose::transform(add(p,db.offset_mm),pb));
            let radial=range(bv.iter().map(|p|norm(cross(sub(*p,av[0]),n))));
            let g=[clearance-radial[1],clearance-radial[0]];
            let ha=range(av.iter().map(|p|dot(sub(*p,av[0]),n)));
            let sa=range(bv.iter().map(|p|dot(sub(*p,av[0]),n)));
            let overlap=ha[1].min(sa[1])-ha[0].max(sa[0]);
            r.push((min_gap-g[0]).max(0.));r.push((min_overlap-overlap).max(0.));
            let angle=signed_angle(n,m);
            MateResult{a:a.face.clone(),b:b.face.clone(),kind:"finite_pose_parallel_cylinder",angle_error_rad:angle,clearance_min_mm:g[0],clearance_max_mm:g[1],
                overlap_mm2:None,axial_overlap_mm:Some(overlap),geometry_error_sum_mm:*error,verified:verify&&angle<=s.parallel_tolerance_rad&&
                g[0]>=min_gap-s.residual_mm&&overlap>=min_overlap-s.residual_mm}
        }
    };
    if r.iter().any(|x|!x.is_finite())||![result.angle_error_rad,result.clearance_min_mm,result.clearance_max_mm].iter().all(|x|x.is_finite()){return Err("nonfinite contact evaluation".into())}
    Ok(Eval{residuals:r,result})
}
pub(crate) enum SampleSolve{Solved(Report),ImpossibleSize(Vec<usize>),NonPhysicalSize(Vec<usize>)}
pub(crate) struct Prepared<'a>{
    scenario:&'a Scenario,checks:Vec<Check<'a>>,initial:Vec<f64>,lower:Vec<f64>,upper:Vec<f64>,
}
pub(crate) fn prepare<'a>(scene:&ValidatedScene,planes:&'a contact::TrimInput,cylinders:&'a fit::CylinderTrimInput,s:&'a Scenario)->Result<Prepared<'a>,String>{
    if scene.document_key!=s.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||s.parts.len()<2||s.parts.len()>16||
        s.mates.is_empty()||s.mates.len()>128||!s.rotation_scale_mm.is_finite()||s.rotation_scale_mm<=0.||s.rotation_scale_mm>1e6||
        !s.parallel_tolerance_rad.is_finite()||s.parallel_tolerance_rad<=0.||s.parallel_tolerance_rad>1e-7||
        !s.residual_mm.is_finite()||s.residual_mm<=0.||s.residual_mm>0.01{
        return Err("invalid or stale rigid pose scenario".into())
    }
    contact::discover(scene,planes,contact::ContactPolicy{max_pairs:1,..Default::default()})?;
    fit::discover(scene,cylinders,fit::FitPolicy{max_pairs:1,..Default::default()})?;
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let pm:BTreeMap<_,_>=planes.planar_patches.iter().map(|p|(&p.face,p)).collect();
    let cm:BTreeMap<_,_>=cylinders.cylinders.iter().map(|p|(&p.face,p)).collect();
    let mut index=BTreeMap::new();let mut initial=Vec::new();let mut lower=Vec::new();let mut upper=Vec::new();
    for (i,p) in s.parts.iter().enumerate(){
        if p.occurrence_key.trim().is_empty()||index.insert(p.occurrence_key.as_str(),i).is_some()||
            !scene.faces.iter().any(|f|f.key.occurrence_key==p.occurrence_key)||
            p.pivot_mm.iter().any(|v|!v.is_finite()||v.abs()>1e12)||
            p.rotation_bounds_rad.iter().flatten().chain(&p.initial_rotation_rad).any(|v|!v.is_finite()||v.abs()>1.){
            return Err("invalid part or restricted rotation domain".into())
        }
        initial.extend(p.initial_translation_mm);initial.extend(p.initial_rotation_rad.map(|v|v*s.rotation_scale_mm));
        lower.extend(p.translation_bounds_mm[0]);lower.extend(p.rotation_bounds_rad[0].map(|v|v*s.rotation_scale_mm));
        upper.extend(p.translation_bounds_mm[1]);upper.extend(p.rotation_bounds_rad[1].map(|v|v*s.rotation_scale_mm));
    }
    if !s.parts.iter().any(|p|p.translation_bounds_mm[0]==p.translation_bounds_mm[1]&&p.rotation_bounds_rad[0]==p.rotation_bounds_rad[1]){
        return Err("at least one fully fixed pose required".into())
    }
    let mut checks=Vec::new();let mut seen=BTreeSet::new();
    let pair=|a:&FaceKey,b:&FaceKey|->Result<(usize,usize,f64),String>{
        let ia=*index.get(a.occurrence_key.as_str()).ok_or("missing part")?;let ib=*index.get(b.occurrence_key.as_str()).ok_or("missing part")?;
        if ia==ib{return Err("same occurrence mate".into())}
        Ok((ia,ib,faces.get(a).ok_or("unknown face")?.geometric_error_mm+faces.get(b).ok_or("unknown face")?.geometric_error_mm))
    };
    for mate in &s.mates{
        match mate{
            Mate::Planar{a,b,gap_limits_mm:l,min_projected_overlap_mm2:area}=>{
                let(ia,ib,error)=pair(a,b)?;
                if !seen.insert((a.min(b),a.max(b)))||l.iter().any(|x|!x.is_finite())||l[0]<0.||l[0]>l[1]||!area.is_finite()||*area<=0.{return Err("invalid plane limits".into())}
                let a=*pm.get(a).ok_or("missing planar trim")?;let b=*pm.get(b).ok_or("missing planar trim")?;
                if !a.exact_single_convex_loop||!b.exact_single_convex_loop{return Err("unsupported planar trim".into())}
                checks.push(Check::Plane{a,b,ia,ib,na:unit(a.outward_normal)?,nb:unit(b.outward_normal)?,limits:*l,area:*area,error});
            }
            Mate::Cylinder{hole,shaft,hole_radius_delta_mm:dh,shaft_radius_delta_mm:ds,min_radial_clearance_mm:g,min_axial_overlap_mm:o}=>{
                let(ia,ib,error)=pair(hole,shaft)?;
                if !seen.insert((hole.min(shaft),hole.max(shaft)))||[dh,ds,g,o].iter().any(|v|!v.is_finite())||*g<0.||*o<=0.{return Err("invalid cylinder limits".into())}
                let a=*cm.get(hole).ok_or("missing hole trim")?;let b=*cm.get(shaft).ok_or("missing shaft trim")?;
                if !a.exact_full_band||!b.exact_full_band||a.material_side!=fit::MaterialSide::OutsideRadius||b.material_side!=fit::MaterialSide::InsideRadius{return Err("full-band material side required".into())}
                let AnalyticSurface::Cylinder(h)=&faces[hole].surface else{return Err("hole not cylinder".into())};
                let AnalyticSurface::Cylinder(t)=&faces[shaft].surface else{return Err("shaft not cylinder".into())};
                let na=unit(h.axis_direction)?;let nb=unit(t.axis_direction)?;
                if dot(na,nb).abs()<0.5{return Err("nominal cylinder orientation sign ambiguous".into())}
                let sign=if dot(na,nb)>=0.{1.}else{-1.};
                let rh=h.radius_mm+dh;let rs=t.radius_mm+ds;
                if !rh.is_finite()||!rs.is_finite()||rh<=0.||rs<=0.{return Err("invalid or insufficient rigid radial budget".into())}
                checks.push(Check::Cylinder{a,b,ia,ib,na,nb,sign,hole_radius:rh,shaft_radius:rs,min_gap:*g,min_overlap:*o,error});
            }
        }
    }
    if initial.iter().chain(&lower).chain(&upper).any(|v|!v.is_finite()||v.abs()>1e12)||
        lower.iter().zip(&upper).any(|(l,h)|l>h)||s.max_iterations==0||s.max_iterations>200{return Err("invalid rigid solve bounds or iteration budget".into())}
    Ok(Prepared{scenario:s,checks,initial,lower,upper})
}
impl Prepared<'_>{
    pub(crate) fn active_dof(&self)->usize{self.lower.iter().zip(&self.upper).filter(|(a,b)|a<b).count()}
    pub(crate) fn solve(&self,variations:&Variations)->Result<SampleSolve,String>{
        let s=self.scenario;let mut impossible=Vec::new();let mut nonphysical=Vec::new();
        for (i,c) in self.checks.iter().enumerate(){
            if let Check::Cylinder{a,b,hole_radius,shaft_radius,min_gap,error,..}=c{
                let h=hole_radius+variation(variations,&a.face).radius_delta_mm;
                let r=shaft_radius+variation(variations,&b.face).radius_delta_mm;
                if !h.is_finite()||!r.is_finite()||h<=0.||r<=0.{nonphysical.push(i);}
                else if h-r<min_gap-s.residual_mm-error{impossible.push(i);}
            }
        }
        if !nonphysical.is_empty(){return Ok(SampleSolve::NonPhysicalSize(nonphysical))}
        if !impossible.is_empty(){return Ok(SampleSolve::ImpossibleSize(impossible))}
        let poses=|x:&[f64]|->Vec<Pose>{s.parts.iter().enumerate().map(|(i,p)|Pose{pivot_mm:p.pivot_mm,
            translation_mm:std::array::from_fn(|j|x[6*i+j]),rotation_vector_rad:std::array::from_fn(|j|x[6*i+3+j]/s.rotation_scale_mm)}).collect()};
        let tol=s.residual_mm.min(s.parallel_tolerance_rad*s.rotation_scale_mm*0.1);
        let sol=bounded_lm::solve(&self.initial,&self.lower,&self.upper,tol,s.max_iterations,|x|{
            let p=poses(x);let mut r=Vec::new();for c in &self.checks{r.extend(eval(c,&p,s,variations,false)?.residuals);}Ok(r)
        })?;
        let p=poses(&sol.parameters);let mut results=Vec::new();
        for c in &self.checks{results.push(eval(c,&p,s,variations,true)?.result);}
        let verified=sol.converged&&results.iter().all(|r|r.verified);
        Ok(SampleSolve::Solved(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),source:s.source.clone(),rotation_scale_mm:s.rotation_scale_mm,
            parts:s.parts.iter().zip(p).map(|(p,pose)|PartPose{occurrence_key:p.occurrence_key.clone(),pose}).collect(),solver:sol,mates:results,
            verified_nominal_feasible:verified,status:if verified{"local_finite_pose_mates_verified_not_full_collision"}else{"local_search_unverified_not_infeasibility_certificate"}}))
    }
}
pub fn evaluate(scene:&ValidatedScene,planes:&contact::TrimInput,cylinders:&fit::CylinderTrimInput,s:&Scenario)->Result<Report,String>{
    match prepare(scene,planes,cylinders,s)?.solve(&Variations::new())?{
        SampleSolve::Solved(r)=>Ok(r),SampleSolve::ImpossibleSize(_)=>Err("insufficient rigid radial budget".into()),
        SampleSolve::NonPhysicalSize(_)=>Err("nonphysical nominal cylinder radius".into())
    }
}
#[cfg(test)]
mod tests{
    use super::*;use tolerance_drafton_bridge::exchange::Exchange;
    fn fixture()->(ValidatedScene,contact::TrimInput,fit::CylinderTrimInput,Scenario){
        let e:Exchange=serde_json::from_str(include_str!("../../../examples/assembly.exchange.json")).unwrap();
        (e.validate().unwrap(),serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap(),
            serde_json::from_str(include_str!("../../../examples/assembly.cylinders.json")).unwrap(),
            serde_json::from_str(include_str!("../../../examples/assembly.rigid-contact.json")).unwrap())
    }
    #[test]fn finite_initial_tilt_corrected(){
        let(e,p,c,s)=fixture();let r=evaluate(&e,&p,&c,&s).unwrap();
        assert!(r.verified_nominal_feasible,"{r:?}");assert!(r.mates.iter().all(|m|m.angle_error_rad<1e-7));
        assert_eq!(r.parts[0].pose.translation_mm,[0.;3]);assert!(r.parts[1].pose.rotation_vector_rad[1].abs()<1e-7);
    }
    #[test]fn locked_tilt_not_verified(){
        let(e,p,c,mut s)=fixture();s.parts[1].rotation_bounds_rad=[s.parts[1].initial_rotation_rad;2];
        assert!(!evaluate(&e,&p,&c,&s).unwrap().verified_nominal_feasible);
    }
}
