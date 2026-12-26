//! Explicit bounded floating assembly in the existing nominal ideal-mate
//! Jacobian. Bands are reviewed incremental residuals, not inferred clearance.
use crate::{contact::{self,TrimInput},fit::CylinderTrimInput,mobility::{self,MobilityScenario},relations::{dot,norm,sub}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::{bounded_envelope as be,sdt::Variable};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct BodyBounds{
    pub occurrence_key:String,pub source:String,
    pub translation_at_reference_mm:[be::Interval;3],pub rotation_rad:[be::Interval;3],
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Coupling{pub variable_id:String,pub coefficient_per_unit:f64,pub source:String}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Band{
    pub row_id:String,pub rhs_unit:String,pub source:String,pub residual_interval:be::Interval,
    pub couplings:Vec<Coupling>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub a:FaceKey,pub b:FaceKey,pub point_a_mm:V,pub point_b_mm:V,
    pub direction_world:V,pub limits_mm:be::Interval,pub source:String,pub confirmed:bool,
    pub direct_effects_mm_per_unit:Vec<Coupling>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub mobility:MobilityScenario,pub reviewer:String,pub source:String,pub confirmed_linear_model:bool,
    pub body_bounds:Vec<BodyBounds>,pub bands:Vec<Band>,pub variables:Vec<Variable>,
    pub measurements:Vec<Measurement>,pub max_linear_rotation_rad:f64,pub policy:be::Policy,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:&'a str,pub source:&'a str,
    pub constraints:mobility::ConstraintSystem,pub body_bounds:&'a [BodyBounds],
    pub bands:&'a [Band],pub variable_ids:Vec<&'a str>,pub variable_units:Vec<&'a str>,
    pub variable_sources:Vec<&'a str>,pub normalized_domain:Vec<be::Interval>,
    pub constraint_coefficients:Vec<Vec<f64>>,pub normalized_band_intervals:Vec<be::Interval>,
    pub measurements:&'a [Measurement],pub measurement_coefficients:Vec<Vec<f64>>,
    pub envelope:be::Report,pub status:&'static str,pub limitations:&'static str,
}
fn interval(v:be::Interval)->bool{v.0.is_finite()&&v.1.is_finite()&&v.0<=v.1&&v.0.abs().max(v.1.abs())<=1e12}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
fn evidence(s:&str)->bool{!s.trim().is_empty()}
fn apply(couplings:&[Coupling],row:&mut [f64],vars:&BTreeMap<&str,usize>,offset:usize,sign:f64,used:&mut BTreeSet<usize>)->Result<(),String>{
    let mut seen=BTreeSet::new();
    for c in couplings{
        let i=*vars.get(c.variable_id.as_str()).ok_or("unknown shared error variable")?;
        if !seen.insert(i)||!evidence(&c.source)||!c.coefficient_per_unit.is_finite()||c.coefficient_per_unit==0.{return Err("invalid variable coupling".into())}
        row[offset+i]=sign*c.coefficient_per_unit;used.insert(i);
    }Ok(())
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario)->Result<Report<'a>,String>{
    if !s.confirmed_linear_model||!evidence(&s.reviewer)||!evidence(&s.source)||s.measurements.is_empty()||s.measurements.len()>64||
        s.variables.len()>128||!s.max_linear_rotation_rad.is_finite()||s.max_linear_rotation_rad<=0.||s.max_linear_rotation_rad>0.1{
        return Err("missing reviewed bounded linear assembly model".into())
    }
    let system=mobility::system(scene,planes,cylinders,&s.mobility)?;
    let d=system.free_occurrences.len()*6;let n=d+s.variables.len();
    if n>192||system.rows.len()>256{return Err("bounded assembly model exceeds 192 variables or 256 mate rows".into())}
    let len=system.reference_length_mm;
    let bodies:BTreeMap<_,_>=system.free_occurrences.iter().enumerate().map(|(i,k)|(k.as_str(),i)).collect();
    let body_specs:BTreeMap<_,_>=s.body_bounds.iter().map(|b|(b.occurrence_key.as_str(),b)).collect();
    if body_specs.len()!=s.body_bounds.len()||body_specs.len()!=bodies.len(){return Err("explicit bounds required for each free body".into())}
    let mut domain=Vec::new();
    for k in &system.free_occurrences{
        let b=body_specs.get(k.as_str()).ok_or("missing free occurrence bounds")?;
        if !evidence(&b.source)||b.translation_at_reference_mm.iter().chain(&b.rotation_rad).any(|&v|!interval(v))||
            norm(b.rotation_rad.map(|v|v.0.abs().max(v.1.abs())))>s.max_linear_rotation_rad{
            return Err("body bounds exceed reviewed small-rotation domain".into())
        }
        domain.extend(b.translation_at_reference_mm.map(|v|be::Interval(v.0/len,v.1/len)));
        domain.extend_from_slice(&b.rotation_rad);
    }
    let vars:BTreeMap<_,_>=s.variables.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    if vars.len()!=s.variables.len()||s.variables.iter().any(|v|!evidence(&v.id)||!evidence(&v.unit)||!evidence(&v.source)||!interval(be::Interval(v.lower,v.upper))){
        return Err("invalid explicit variable domain".into())
    }
    domain.extend(s.variables.iter().map(|v|be::Interval(v.lower,v.upper)));
    let bands:BTreeMap<_,_>=s.bands.iter().map(|b|(b.row_id.as_str(),b)).collect();
    if bands.len()!=s.bands.len()||bands.len()!=system.rows.len(){return Err("exactly one reviewed band per mate row required".into())}
    let mut rows=Vec::new();let mut used=BTreeSet::new();
    for (desc,a) in system.rows.iter().zip(&system.normalized_jacobian){
        let b=bands.get(desc.id.as_str()).ok_or("missing mate row band")?;
        if b.rhs_unit!=desc.rhs_unit||!evidence(&b.source)||!interval(b.residual_interval){
            return Err("mate band provenance or unit mismatch".into())
        }
        let unit=if desc.rhs_unit=="mm"{len}else{1.};
        let mut r=a.clone();r.resize(n,0.);
        apply(&b.couplings,&mut r,&vars,d,-1./unit,&mut used)?;
        rows.push(be::Constraint{coefficients:r,allowed:be::Interval(b.residual_interval.0/unit,b.residual_interval.1/unit)});
    }
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let trims:BTreeMap<_,_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|(&p.face,p)).collect();
    let mut ids=BTreeSet::new();let mut probes=Vec::new();
    for q in &s.measurements{
        if !q.confirmed||!evidence(&q.id)||!ids.insert(&q.id)||!evidence(&q.source)||q.a==q.b||!interval(q.limits_mm)||
            !finite(q.direction_world)||(norm(q.direction_world)-1.).abs()>1e-10{return Err("invalid reviewed planar probe".into())}
        let mut row=vec![0.;n];
        for (key,p,sign) in [(&q.a,q.point_a_mm,-1.),(&q.b,q.point_b_mm,1.)]{
            if !finite(p){return Err("invalid measurement point".into())}
            let face=faces.get(key).ok_or("unknown probe FaceKey")?;
            let AnalyticSurface::Plane(plane)=&face.surface else{return Err("probe requires planar B-Rep face".into())};
            let patch=trims.get(key).ok_or("probe requires finite exact convex trim")?;
            if patch.vertices_mm.len()<3||dot(sub(p,plane.point_mm),plane.normal).abs()>face.geometric_error_mm.max(1e-9){
                return Err("probe outside plane support".into())
            }
            let (u,v)=contact::basis(plane.normal).ok_or("invalid probe basis")?;
            let poly=contact::checked_polygon(contact::project(&patch.vertices_mm,patch.vertices_mm[0],u,v))?;
            let xy=contact::project(&[p],patch.vertices_mm[0],u,v)[0];
            for i in 0..poly.len(){let a=poly[i];let b=poly[(i+1)%poly.len()];
                let cross=(b[0]-a[0])*(xy[1]-a[1])-(b[1]-a[1])*(xy[0]-a[0]);
                if !cross.is_finite()||cross<0.{return Err("probe outside finite trim".into())}
            }
            if let Some(&i)=bodies.get(key.occurrence_key.as_str()){
                let moment=mobility::cross(sub(p,system.reference_origin_mm),q.direction_world);
                for j in 0..3{row[6*i+j]+=sign*len*q.direction_world[j];row[6*i+3+j]+=sign*moment[j];}
            }else if !s.mobility.fixed_occurrences.contains(&key.occurrence_key){return Err("unmodeled probe occurrence".into())}
        }
        apply(&q.direct_effects_mm_per_unit,&mut row,&vars,d,1.,&mut used)?;
        probes.push(be::Probe{coefficients:row,nominal:dot(sub(q.point_b_mm,q.point_a_mm),q.direction_world),limits:q.limits_mm});
    }
    if used.len()!=vars.len(){return Err("unused explicit error variable".into())}
    let envelope=be::evaluate(&domain,&rows,&probes,s.policy)?;
    Ok(Report{document_key:scene.document_key.clone(),reviewer:&s.reviewer,source:&s.source,constraints:system,
        body_bounds:&s.body_bounds,bands:&s.bands,variable_ids:s.variables.iter().map(|v|v.id.as_str()).collect(),
        variable_units:s.variables.iter().map(|v|v.unit.as_str()).collect(),variable_sources:s.variables.iter().map(|v|v.source.as_str()).collect(),
        normalized_domain:domain,constraint_coefficients:rows.iter().map(|r|r.coefficients.clone()).collect(),
        normalized_band_intervals:rows.iter().map(|r|r.allowed).collect(),measurements:&s.measurements,
        measurement_coefficients:probes.iter().map(|q|q.coefficients.clone()).collect(),envelope,
        status:"reviewed_bounded_first_order_floating_assembly",
        limitations:"Bands describe linear incremental mate residuals around the exported nominal geometry, not exact nonlinear unilateral contact or clearance. Bounds enclose the assembled numerical linear model only. Midpoint witnesses are not finite contact poses. No probability, full-solid interference, elasticity or automatic engineering approval."})
}
