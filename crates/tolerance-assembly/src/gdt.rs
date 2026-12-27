//! Explicit geometric-zone scenarios, not a complete GD&T standards interpreter.
//! Geometry is nominal; inspection observations and tolerance values are external.
use crate::relations::{dot,norm,sub};
use crate::mobility::cross;
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,ExactFace,FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Datum{
    pub face:FaceKey,pub reverse_normal:bool,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct DatumSpec{
    pub primary:Datum,pub secondary:Datum,pub tertiary:Datum,
}
#[derive(Clone,Debug,Serialize)]
pub struct Frame{
    pub origin_mm:V,pub x:V,pub y:V,pub z:V,
}
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum Axis{X,Y,Z}
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum MaterialCondition{Maximum,Minimum}
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum FeatureType{Internal,External}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Bonus{
    pub feature_type:FeatureType,pub condition:MaterialCondition,
    pub lower_size_mm:f64,pub upper_size_mm:f64,pub observed_size_mm:f64,
    pub source:String,
}
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Zone{
    /// Fixed-direction slab for sampled points; not optimization of minimum zone.
    FixedNormalForm{normal:V,points_mm:Vec<V>},
    /// Fixed orientation slab normal is one axis of the confirmed nominal frame.
    ParallelSlab{datum_axis:Axis,points_mm:Vec<V>},
    PerpendicularSlab{datum_axis:Axis,zone_normal_axis:Axis,points_mm:Vec<V>},
    /// Diameter of cylinder about nominal target axis needed to contain an
    /// explicitly observed LINE SEGMENT (not the actual entire manufactured axis).
    AxisPosition{observed_axis_endpoints_mm:[V;2],bonus:Option<Bonus>},
    /// Floating cylinder parallel to the confirmed nominal datum direction,
    /// evaluated on an explicitly observed straight segment only.
    AxisParallelism{datum_axis:Axis,observed_axis_endpoints_mm:[V;2]},
    /// Symmetric, fixed-center zone about the nominal plane for sampled points.
    PlaneProfileFixed{points_mm:Vec<V>},
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Check{
    pub id:String,pub feature:FaceKey,pub tolerance_mm:f64,pub source:String,
    pub observations_source:String,pub confirmed:bool,pub zone:Zone,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub datum:DatumSpec,pub checks:Vec<Check>,
}
#[derive(Debug,Serialize)]
pub struct CheckResult{
    pub id:String,pub feature:FaceKey,pub zone:&'static str,pub deviation_mm:f64,
    pub base_tolerance_mm:f64,pub bonus_mm:f64,pub effective_tolerance_mm:f64,
    pub observed_zone_pass:bool,pub size_in_limits:Option<bool>,
    pub source:String,pub observations_source:String,pub bonus_evidence:Option<Bonus>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub datum:DatumSpec,pub frame:Frame,pub results:Vec<CheckResult>,
    pub status:&'static str,
}
fn unit(v:V)->Result<V,String>{let n=norm(v);if !n.is_finite()||n<1e-14{return Err("invalid direction".into())}Ok(v.map(|x|x/n))}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite())}
fn frame_axis(f:&Frame,a:Axis)->V{match a{Axis::X=>f.x,Axis::Y=>f.y,Axis::Z=>f.z}}
fn slab(points:&[V],n:V)->Result<f64,String>{
    if points.len()<3||points.len()>100_000||points.iter().any(|p|!finite(*p)){return Err("need 3..100000 finite observation points".into())}
    let mut lo=f64::INFINITY;let mut hi=f64::NEG_INFINITY;
    for p in points{let x=dot(sub(*p,points[0]),n);if !x.is_finite(){return Err("slab projection overflow".into())}lo=lo.min(x);hi=hi.max(x)}
    Ok(hi-lo)
}
pub(crate) fn compute_bonus(b:&Bonus)->Result<(f64,bool),String>{
    if b.source.trim().is_empty()||!b.lower_size_mm.is_finite()||!b.upper_size_mm.is_finite()||
        !b.observed_size_mm.is_finite()||b.lower_size_mm<=0.||b.upper_size_mm<b.lower_size_mm||b.observed_size_mm<=0.{
        return Err("invalid explicit size condition".into())
    }
    let within=b.observed_size_mm>=b.lower_size_mm&&b.observed_size_mm<=b.upper_size_mm;
    let distance_from_lower=matches!((b.feature_type,b.condition),(FeatureType::Internal,MaterialCondition::Maximum)|(FeatureType::External,MaterialCondition::Minimum));
    let bonus=if !within{0.}else if distance_from_lower{b.observed_size_mm-b.lower_size_mm}else{b.upper_size_mm-b.observed_size_mm};
    Ok((bonus,within))
}
/// Shared nominal orthogonal plane frame for draft preview and confirmed checks.
pub fn nominal_frame(scene:&ValidatedScene,datum:&DatumSpec)->Result<Frame,String>{
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut datum_keys=BTreeSet::new();
    let plane=|d:&Datum|->Result<(V,V),String>{
        let f=faces.get(&d.face).ok_or("unknown nominal datum face")?;
        let AnalyticSurface::Plane(p)=&f.surface else{return Err("nominal datum must be planar".into())};
        let n=unit(p.normal.map(|x|if d.reverse_normal{-x}else{x}))?;Ok((p.point_mm,n))
    };
    for d in [&datum.primary,&datum.secondary,&datum.tertiary]{
        if d.face.occurrence_key!=datum.primary.face.occurrence_key||!datum_keys.insert(&d.face){return Err("three distinct datum planes on one occurrence required".into())}
    }
    let (pz,z)=plane(&datum.primary)?;let(px,x)=plane(&datum.secondary)?;let(py,y_hint)=plane(&datum.tertiary)?;
    if dot(x,z).abs()>1e-10||dot(y_hint,x).abs()>1e-10||dot(y_hint,z).abs()>1e-10{return Err("nominal datum planes must be mutually orthogonal".into())}
    let y=unit(cross(z,x))?;
    if dot(y,y_hint)<1.-1e-10{return Err("datum signs must yield a right-handed frame".into())}
    // Intersect the original support planes, not the orthogonalized
    // orientation axes. Work relative to the primary anchor to avoid
    // unnecessary world-coordinate cancellation on large assemblies.
    let cx=cross(y_hint,z);let cy=cross(z,x);
    let determinant=dot(x,cx);
    if !determinant.is_finite()||determinant.abs()<1e-10{return Err("singular nominal datum intersection".into())}
    let dx=dot(x,sub(px,pz));let dy=dot(y_hint,sub(py,pz));
    let origin_mm=std::array::from_fn(|j|pz[j]+(dx*cx[j]+dy*cy[j])/determinant);
    if !finite(origin_mm){return Err("datum origin overflow".into())}
    let scale=pz.iter().chain(px.iter()).chain(py.iter()).chain(origin_mm.iter()).fold(1.0_f64,|a,v|a.max(v.abs()));
    let numerical_margin=128.*f64::EPSILON*scale;
    for (point,n) in [(pz,z),(px,x),(py,y_hint)]{
        let residual=dot(n,sub(origin_mm,point)).abs();
        if !residual.is_finite()||residual>numerical_margin{return Err("nominal datum intersection residual exceeds numerical margin".into())}
    }
    let x=unit(cross(y,z))?;
    Ok(Frame{origin_mm,x,y,z})
}
/// Static zone geometry, independent of any case observations.
pub(crate) enum NominalZone{
    FixedNormalForm(V),ParallelSlab(Axis),PerpendicularSlab(Axis,Axis),
    PlaneProfileFixed,AxisParallelism(Axis),AxisPosition,
}
pub(crate) fn validate_nominal_zone(f:&ExactFace,frame:&Frame,z:NominalZone)->Result<(),String>{
    match (&f.surface,z){
        (AnalyticSurface::Plane(_),NominalZone::FixedNormalForm(n))=>{unit(n)?;},
        (AnalyticSurface::Plane(p),NominalZone::ParallelSlab(a))=>{
            if dot(p.normal,frame_axis(frame,a)).abs()<1.-1e-10{return Err("nominal plane is not parallel to datum plane".into())}
        },
        (AnalyticSurface::Plane(p),NominalZone::PerpendicularSlab(a,b))=>{
            let a=frame_axis(frame,a);let n=frame_axis(frame,b);
            if dot(a,n).abs()>1e-10||dot(p.normal,n).abs()<1.-1e-10{return Err("zone normal must be perpendicular to datum normal and parallel to nominal normal".into())}
        },
        (AnalyticSurface::Plane(_),NominalZone::PlaneProfileFixed)=>{},
        (AnalyticSurface::Cylinder(p),NominalZone::AxisParallelism(a))=>{
            if dot(p.axis_direction,frame_axis(frame,a)).abs()<1.-1e-10{return Err("nominal axis is not parallel to selected datum direction".into())}
        },
        (AnalyticSurface::Cylinder(_),NominalZone::AxisPosition)=>{},
        _=>return Err("zone requires matching exact analytic feature".into()),
    }
    Ok(())
}
impl Zone{
    fn nominal_definition(&self)->NominalZone{
        match self{
            Self::FixedNormalForm{normal,..}=>NominalZone::FixedNormalForm(*normal),
            Self::ParallelSlab{datum_axis,..}=>NominalZone::ParallelSlab(*datum_axis),
            Self::PerpendicularSlab{datum_axis,zone_normal_axis,..}=>NominalZone::PerpendicularSlab(*datum_axis,*zone_normal_axis),
            Self::PlaneProfileFixed{..}=>NominalZone::PlaneProfileFixed,
            Self::AxisParallelism{datum_axis,..}=>NominalZone::AxisParallelism(*datum_axis),
            Self::AxisPosition{..}=>NominalZone::AxisPosition,
        }
    }
}
pub fn evaluate(scene:&ValidatedScene,s:&Scenario)->Result<Report,String>{
    if s.document_key!=scene.document_key||s.reviewer.trim().is_empty()||s.checks.is_empty()||s.checks.len()>1000{
        return Err("stale or incomplete geometric zone scenario".into())
    }
    let frame=nominal_frame(scene,&s.datum)?;
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut seen=BTreeSet::new();let mut results=Vec::new();
    for c in &s.checks{
        if !seen.insert(&c.id){return Err("duplicate geometric zone check ID".into())}
        let f=faces.get(&c.feature).ok_or("unknown target feature")?;
        results.push(evaluate_check(f,&frame,c)?);
    }
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),datum:s.datum.clone(),frame,results,
        status:"explicit_nominal_frame_and_observed_zones_not_full_standard_conformance_or_whole_feature_certification"})
}
pub(crate) fn evaluate_check(f:&ExactFace,frame:&Frame,c:&Check)->Result<CheckResult,String>{
    if f.key!=c.feature||!c.confirmed||c.id.trim().is_empty()||c.source.trim().is_empty()||
        c.observations_source.trim().is_empty()||!c.tolerance_mm.is_finite()||c.tolerance_mm<0.{
        return Err("unconfirmed or invalid geometric zone check".into())
    }
    validate_nominal_zone(f,frame,c.zone.nominal_definition())?;
        let (kind,value,bonus,size)=match &c.zone{
            Zone::FixedNormalForm{normal,points_mm}=>{
                ("fixed_normal_sample_form_slab",slab(points_mm,unit(*normal)?)?,0.,None)
            }
            Zone::ParallelSlab{datum_axis,points_mm}=>{
                let n=frame_axis(frame,*datum_axis);
                ("fixed_parallel_observation_slab",slab(points_mm,n)?,0.,None)
            }
            Zone::PerpendicularSlab{datum_axis,zone_normal_axis,points_mm}=>{
                let _=datum_axis;let n=frame_axis(frame,*zone_normal_axis);
                ("fixed_perpendicular_observation_slab",slab(points_mm,n)?,0.,None)
            }
            Zone::PlaneProfileFixed{points_mm}=>{
                let AnalyticSurface::Plane(p)=&f.surface else{return Err("plane profile requires nominal plane".into())};
                if points_mm.len()<3||points_mm.len()>100_000||points_mm.iter().any(|v|!finite(*v)){
                    return Err("plane profile requires 3..100000 finite sample points".into())
                }
                let mut max_error=0.0_f64;
                for point in points_mm{
                    let d=dot(sub(*point,p.point_mm),p.normal).abs();
                    if !d.is_finite(){return Err("profile distance overflow".into())}
                    max_error=max_error.max(d);
                }
                ("symmetric_fixed_nominal_plane_profile_samples",2.*max_error,0.,None)
            }
            Zone::AxisParallelism{datum_axis,observed_axis_endpoints_mm:p}=>{
                let n=frame_axis(frame,*datum_axis);
                let delta=sub(p[1],p[0]);let span=norm(delta);
                if p.iter().any(|v|!finite(*v))||!span.is_finite()||span<=1e-12{return Err("invalid observed axis segment".into())}
                // Free radial centering of a diameter zone: the projected
                // segment endpoints are separated by this diameter.
                ("floating_parallel_axis_diameter_zone_observed_segment",norm(cross(delta,n)),0.,None)
            }
            Zone::AxisPosition{observed_axis_endpoints_mm:p,bonus}=>{
                let AnalyticSurface::Cylinder(q)=&f.surface else{return Err("axis position requires nominal cylinder".into())};
                let span=norm(sub(p[1],p[0]));
                if p.iter().any(|v|!finite(*v))||!span.is_finite()||span<=1e-12{return Err("invalid observed axis segment".into())}
                let mut max_distance=0.0_f64;
                for v in p{
                    let distance=norm(cross(sub(*v,q.axis_point_mm),q.axis_direction));
                    if !distance.is_finite(){return Err("axis distance overflow".into())}
                    max_distance=max_distance.max(distance);
                }
                let d=2.*max_distance;
                let (b,size)=match bonus{Some(b)=>{let(x,y)=compute_bonus(b)?;(x,Some(y))},None=>(0.,None)};
                ("nominal_axis_diameter_zone_observed_segment",d,b,size)
            }
        };
        let effective=c.tolerance_mm+bonus;
        if !effective.is_finite()||!value.is_finite(){return Err("geometric zone arithmetic overflow".into())}
        Ok(CheckResult{id:c.id.clone(),feature:c.feature.clone(),zone:kind,deviation_mm:value,
            base_tolerance_mm:c.tolerance_mm,bonus_mm:bonus,effective_tolerance_mm:effective,
            observed_zone_pass:value<=effective&&size!=Some(false),size_in_limits:size,
            source:c.source.clone(),observations_source:c.observations_source.clone(),
            bonus_evidence:match &c.zone{Zone::AxisPosition{bonus,..}=>bonus.clone(),_=>None}})

}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn material_condition_directions(){
        for (ty,cond,expected) in [(FeatureType::Internal,MaterialCondition::Maximum,0.25),
            (FeatureType::External,MaterialCondition::Maximum,0.75),
            (FeatureType::Internal,MaterialCondition::Minimum,0.75),
            (FeatureType::External,MaterialCondition::Minimum,0.25)]{
            let b=Bonus{feature_type:ty,condition:cond,lower_size_mm:10.,upper_size_mm:11.,observed_size_mm:10.25,source:"explicit".into()};
            assert_eq!(compute_bonus(&b).unwrap(),(expected,true));
        }
    }
    #[test]fn size_outside_never_grants_extra_zone(){
        let b=Bonus{feature_type:FeatureType::Internal,condition:MaterialCondition::Maximum,lower_size_mm:10.,upper_size_mm:11.,observed_size_mm:11.01,source:"explicit".into()};
        assert_eq!(compute_bonus(&b).unwrap(),(0.,false));
    }
}
