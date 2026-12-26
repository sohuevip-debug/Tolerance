//! Explicit observed straight-axis pattern scenario: one fixed upper zone
//! and one common bounded translation for all lower zones. Neither this
//! limited geometry model nor the discovery draft is full composite GD&T.
use crate::{fit::{self,CylinderTrimInput,MaterialSide},gdt::{self,Axis,Bonus,DatumSpec,FeatureType},relations::{dot,norm,sub},mobility::cross};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::disk_pattern::{self,Disk};
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};
type V=[f64;3];
type P=[f64;2];
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Material{
    pub bonus:Bonus,pub apply_to_fixed:bool,pub apply_to_floating:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Member{
    pub face:FaceKey,pub confirmed:bool,
    /// Explicit external observation of the straight axis over the reviewed span.
    pub observed_axis_endpoints_mm:[V;2],
    pub fixed_diameter_limit_mm:f64,pub floating_diameter_limit_mm:f64,
    pub material:Option<Material>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,pub observations_source:String,
    pub datum:DatumSpec,pub datum_axis:Axis,
    pub confirmed_common_translation:bool,pub maximum_common_translation_mm:f64,
    pub members:Vec<Member>,
}
struct Evaluated<'a>{
    member:&'a Member,center:P,residual:[P;2],fixed_limit:f64,floating_limit:f64,bonus:f64,size_ok:Option<bool>,
}
fn rad(p:P)->f64{p[0].hypot(p[1])}
fn status(distance_minus_limit:f64,eps:f64)->&'static str{
    if distance_minus_limit < -eps{"pass"}else if distance_minus_limit>eps{"fail"}else{"numerical_boundary_review"}
}
pub fn evaluate(scene:&ValidatedScene,cylinders:&CylinderTrimInput,s:&Scenario)->Result<Value,String>{
    if scene.document_key!=s.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||
        s.observations_source.trim().is_empty()||!s.confirmed_common_translation||s.members.len()<2||s.members.len()>32||
        !s.maximum_common_translation_mm.is_finite()||s.maximum_common_translation_mm<0.||s.maximum_common_translation_mm>1e9{
        return Err("invalid or unconfirmed pattern position scenario".into())
    }
    let frame=gdt::nominal_frame(scene,&s.datum)?;
    // Cyclic transverse basis preserves right hand for any frame axis.
    let(n,u,v)=match s.datum_axis{Axis::X=>(frame.x,frame.y,frame.z),Axis::Y=>(frame.y,frame.z,frame.x),Axis::Z=>(frame.z,frame.x,frame.y)};
    let (validated,_)=fit::validated_bands(scene,cylinders)?;
    let bands:BTreeMap<_,_>=validated.iter().map(|b|(&b.p.face,b)).collect();
    let mut seen=BTreeSet::new();let mut members=Vec::<Evaluated<'_>>::new();let mut disks=Vec::new();
    let mut max_fixed_excess=f64::NEG_INFINITY;let mut all_sizes_ok=true;
    for m in &s.members{
        if !m.confirmed||m.face.occurrence_key!=s.datum.primary.face.occurrence_key||!seen.insert(&m.face)||
            !m.fixed_diameter_limit_mm.is_finite()||m.fixed_diameter_limit_mm<0.||m.fixed_diameter_limit_mm>1e9||
            !m.floating_diameter_limit_mm.is_finite()||m.floating_diameter_limit_mm<0.||m.floating_diameter_limit_mm>1e9||
            m.observed_axis_endpoints_mm.iter().flatten().any(|x|!x.is_finite()||x.abs()>1e12){
            return Err("invalid, duplicate, cross-occurrence or unconfirmed pattern member".into())
        }
        let b=bands.get(&m.face).ok_or("pattern member requires finite full-band geometry")?;
        if b.p.material_side!=MaterialSide::OutsideRadius||norm(cross(n,b.c.axis_direction))>1e-10{
            return Err("pattern requires parallel internal cylindrical bands aligned to datum axis".into())
        }
        let q=sub(b.c.axis_point_mm,frame.origin_mm);let center=[dot(q,u),dot(q,v)];
        if center.iter().any(|x|!x.is_finite()||x.abs()>1e9){return Err("nominal pattern center outside numeric domain".into())}
        if members.iter().any(|e|rad([center[0]-e.center[0],center[1]-e.center[1]])<=1e-5){
            return Err("coaxial or coincident pattern members require distinct feature identities".into())
        }
        let observed_span=dot(sub(m.observed_axis_endpoints_mm[1],m.observed_axis_endpoints_mm[0]),n).abs();
        if !observed_span.is_finite()||observed_span<=1e-9{return Err("degenerate measured axis segment".into())}
        // Residual is relative to the actual nominal axis line at each
        // observation station, even for minute nominal axis misalignment.
        let residual=m.observed_axis_endpoints_mm.map(|p|{
            let d=sub(p,b.c.axis_point_mm);let z=dot(d,n)/dot(n,b.c.axis_direction);
            let r:V=std::array::from_fn(|i|d[i]-z*b.c.axis_direction[i]);[dot(r,u),dot(r,v)]
        });
        if residual.iter().flatten().any(|x|!x.is_finite()||x.abs()>1e9){return Err("observed residual outside numeric domain".into())}
        let (bonus,size_ok)=if let Some(mat)=&m.material{
            if !matches!(mat.bonus.feature_type,FeatureType::Internal)||(!mat.apply_to_fixed&&!mat.apply_to_floating)||
                2.*b.c.radius_mm<mat.bonus.lower_size_mm||2.*b.c.radius_mm>mat.bonus.upper_size_mm{
                return Err("material allowance must bind to reviewed internal size limits and at least one tier".into())
            }
            let (value,ok)=gdt::compute_bonus(&mat.bonus)?;(value,Some(ok))
        }else{(0.,None)};
        all_sizes_ok&=size_ok!=Some(false);
        let fixed_limit=m.fixed_diameter_limit_mm+if m.material.as_ref().is_some_and(|m|m.apply_to_fixed){bonus}else{0.};
        let floating_limit=m.floating_diameter_limit_mm+if m.material.as_ref().is_some_and(|m|m.apply_to_floating){bonus}else{0.};
        if !fixed_limit.is_finite()||!floating_limit.is_finite()||fixed_limit>2e9||floating_limit>2e9{return Err("pattern diameter allowance outside numerical domain".into())}
        max_fixed_excess=max_fixed_excess.max(rad(residual[0]).max(rad(residual[1]))-fixed_limit/2.);
        for r in residual{disks.push(Disk{center:r,radius:floating_limit/2.});}
        members.push(Evaluated{member:m,center,residual,fixed_limit,floating_limit,bonus,size_ok});
    }
    let solution=disk_pattern::minimize(&disks,s.maximum_common_translation_mm)?;
    let eps=solution.numerical_band.max(1024.*f64::EPSILON*members.iter().map(|m|m.fixed_limit).fold(1.0_f64,f64::max));
    let fixed=status(max_fixed_excess,eps);
    let floating=if solution.maximum_radial_excess< -eps{"pass"}else if solution.search_lower_estimate>eps{"fail_estimate"}else{"numerical_boundary_review"};
    let evaluated:Vec<_>=members.iter().map(|m|{
        let shifted=m.residual.map(|p|[p[0]-solution.shift[0],p[1]-solution.shift[1]]);
        let fixed_diameter=2.*rad(m.residual[0]).max(rad(m.residual[1]));
        let floating_diameter=2.*rad(shifted[0]).max(rad(shifted[1]));
        json!({"face":m.member.face,"nominal_center_mm":m.center,"observed_axis_endpoints_mm":m.member.observed_axis_endpoints_mm,
            "fixed_endpoint_residuals_mm":m.residual,"floating_endpoint_residuals_mm":shifted,
            "fixed_zone_diameter_mm":fixed_diameter,"floating_zone_diameter_mm":floating_diameter,
            "fixed_effective_limit_mm":m.fixed_limit,"floating_effective_limit_mm":m.floating_limit,
            "fixed_status":status((fixed_diameter-m.fixed_limit)/2.,eps),"floating_status_at_witness":status((floating_diameter-m.floating_limit)/2.,eps),
            "bonus_mm":m.bonus,"size_within_limits":m.size_ok,"material":m.member.material})
    }).collect();
    let shift_world:V=std::array::from_fn(|i|u[i]*solution.shift[0]+v[i]*solution.shift[1]);
    let overall=if !all_sizes_ok||fixed=="fail"||floating=="fail_estimate"{"fail_or_numerical_fail_estimate"}else if fixed=="pass"&&floating=="pass"{"pass_reviewed_sample_model"}else{"numerical_boundary_review"};
    Ok(json!({"document_key":scene.document_key,"reviewer":s.reviewer,"source":s.source,"observations_source":s.observations_source,
        "datum":s.datum,"datum_frame":frame,"transverse_u":u,"transverse_v":v,"common_translation_mm":solution.shift,
        "common_translation_world_mm":shift_world,"maximum_common_translation_mm":s.maximum_common_translation_mm,
        "fixed_maximum_radial_excess_mm":max_fixed_excess,"floating_maximum_radial_excess_at_witness_mm":solution.maximum_radial_excess,
        "floating_search_lower_estimate_mm":solution.search_lower_estimate,"numerical_band_mm":eps,
        "fixed_status":fixed,"floating_status":floating,"all_observed_sizes_within_limits":all_sizes_ok,"overall_status":overall,"members":evaluated,
        "status":"reviewed_fixed_and_common_translation_sample_axis_pattern",
        "limitations":"No independent per-hole floating, rotation, full datum material boundary simulation or standards conformance. External evidence must cover the observed straight axis segment. Numerical lower search estimate is not certified."}))
}
