//! First-order cylindrical axis-position zone, with explicitly reviewed
//! nominal target/reference axes and segment stations. No PMI inference.
use serde::{Deserialize,Serialize};
use tolerance_core::{sdt,zone_sdt,material_zone};
use crate::gdt::{FeatureType,MaterialCondition};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
use crate::relations::{dot,norm,sub};
use crate::mobility::cross;
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct MaterialPolicy{
    pub feature_type:FeatureType,pub condition:MaterialCondition,pub source:String,
    pub lower_size_mm:f64,pub upper_size_mm:f64,pub nominal_size_mm:f64,
    /// In precisely the same order as SDT variables; mm per variable unit.
    pub size_coefficients_mm_per_unit:Vec<f64>,
}
#[derive(Debug,Serialize)]
pub struct MaterialReport{
    pub policy:MaterialPolicy,pub predicted_size_range_mm:[f64;2],pub size_interval_within_limits:bool,
    pub worst_position_minus_allowance_mm:f64,pub joint_worst_case_pass:bool,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,pub target:FaceKey,pub reference:FaceKey,
    pub target_stations_mm:[f64;2],pub diameter_limit_mm:f64,pub variables:Vec<sdt::Variable>,
    pub effects:Vec<sdt::Effect>,pub max_linear_rotation_rad:f64,
    #[serde(default)] pub material:Option<MaterialPolicy>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,pub target:FaceKey,pub reference:FaceKey,
    pub target_stations_mm:[f64;2],pub projected_directions:[V;2],pub endpoint_radial_upper_mm:[f64;2],
    pub worst_zone_diameter_mm:f64,pub diameter_limit_mm:f64,pub worst_case_pass:bool,pub sdt:sdt::Report,pub material:Option<MaterialReport>,pub status:&'static str,
}
pub fn evaluate(scene:&ValidatedScene,s:Scenario)->Result<Report,String>{
    if scene.document_key!=s.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||
        s.target==s.reference||s.target_stations_mm.iter().any(|x|!x.is_finite()||x.abs()>1e12)||
        s.target_stations_mm[0]>=s.target_stations_mm[1]||!s.diameter_limit_mm.is_finite()||s.diameter_limit_mm<0.{
        return Err("invalid or stale reviewed axis-zone scenario".into())
    }
    let cylinder=|key:&FaceKey|{
        let face=scene.faces.iter().find(|f|&f.key==key).ok_or("unknown cylinder face")?;
        match &face.surface{AnalyticSurface::Cylinder(q)=>Ok(q),_=>Err("axis position requires exact analytic cylinders")}
    };
    let a=cylinder(&s.reference)?;let b=cylinder(&s.target)?;
    let n=a.axis_direction;
    let seed=if n[0].abs()<=0.8{[1.,0.,0.]}else{[0.,1.,0.]};
    let u=cross(seed,n);let len=norm(u);if !len.is_finite()||len<1e-14{return Err("invalid reference axis".into())}
    let u=u.map(|x|x/len);let v=cross(n,u);
    let mut measurements=Vec::new();
    for (i,station) in s.target_stations_mm.iter().enumerate(){
        let p:V=std::array::from_fn(|j|b.axis_point_mm[j]+station*b.axis_direction[j]);
        let longitudinal=dot(sub(p,a.axis_point_mm),n);
        let q=std::array::from_fn(|j|a.axis_point_mm[j]+longitudinal*n[j]);
        for (k,direction) in [u,v].into_iter().enumerate(){
            measurements.push(sdt::Measurement{id:format!("endpoint-{i}-radial-{k}"),point_a_mm:q,point_b_mm:p,
                direction,effects:s.effects.clone(),limits_mm:None});
        }
    }
    let bounds:Vec<_>=s.variables.iter().map(|v|(v.lower,v.upper)).collect();
    let model=sdt::Scenario{variables:s.variables,measurements,gaussian:None,max_linear_rotation_rad:s.max_linear_rotation_rad};
    let report=sdt::evaluate(&model)?;
    let eval=|i:usize|zone_sdt::radial([report.outputs[i].nominal_mm,report.outputs[i+1].nominal_mm],
        [&report.jacobian_mm_per_unit[i],&report.jacobian_mm_per_unit[i+1]],&bounds);
    let endpoints=[eval(0)?,eval(2)?];let diameter=2.*endpoints[0].max(endpoints[1]);
    if !diameter.is_finite(){return Err("axis zone diameter overflow".into())}
    let material=if let Some(p)=s.material{
        if p.source.trim().is_empty()||!p.lower_size_mm.is_finite()||!p.upper_size_mm.is_finite()||
            !p.nominal_size_mm.is_finite()||p.lower_size_mm<=0.||p.lower_size_mm>p.upper_size_mm||p.nominal_size_mm<=0.||
            p.size_coefficients_mm_per_unit.len()!=bounds.len()||p.size_coefficients_mm_per_unit.iter().any(|x|!x.is_finite()){
            return Err("invalid reviewed size policy".into())
        }
        let mut lo=p.nominal_size_mm;let mut hi=p.nominal_size_mm;
        for (&j,&(l,h)) in p.size_coefficients_mm_per_unit.iter().zip(&bounds){lo+=(j*l).min(j*h);hi+=(j*l).max(j*h);}
        if !lo.is_finite()||!hi.is_finite(){return Err("size interval overflow".into())}
        let from_lower=matches!((p.feature_type,p.condition),(FeatureType::Internal,MaterialCondition::Maximum)|(FeatureType::External,MaterialCondition::Minimum));
        let sign=if from_lower{1.}else{-1.};
        let base=s.diameter_limit_mm+if from_lower{p.nominal_size_mm-p.lower_size_mm}else{p.upper_size_mm-p.nominal_size_mm};
        let coefficients:Vec<_>=p.size_coefficients_mm_per_unit.iter().map(|x|sign*x).collect();
        let excess=|i:usize|material_zone::worst_excess([report.outputs[i].nominal_mm,report.outputs[i+1].nominal_mm],
            [&report.jacobian_mm_per_unit[i],&report.jacobian_mm_per_unit[i+1]],base,&coefficients,&bounds);
        let worst=excess(0)?.max(excess(2)?);
        let size_ok=lo>=p.lower_size_mm&&hi<=p.upper_size_mm;
        Some(MaterialReport{policy:p,predicted_size_range_mm:[lo,hi],size_interval_within_limits:size_ok,
            worst_position_minus_allowance_mm:worst,joint_worst_case_pass:size_ok&&worst<=0.})
    }else{None};
    Ok(Report{document_key:s.document_key,reviewer:s.reviewer,source:s.source,target:s.target,reference:s.reference,
        target_stations_mm:s.target_stations_mm,projected_directions:[u,v],endpoint_radial_upper_mm:endpoints,
        worst_zone_diameter_mm:diameter,diameter_limit_mm:s.diameter_limit_mm,worst_case_pass:material.as_ref().map_or(diameter<=s.diameter_limit_mm,|m|m.joint_worst_case_pass),sdt:report,material,
        status:"first_order_nominal_reference_axis_segment_zone_explicit_stations_no_trim_or_standard_certification"})
}

#[cfg(test)]
mod tests{
    use super::*;
    use tolerance_drafton_bridge::exchange::Exchange;
    fn fixture()->(ValidatedScene,Scenario){
        let raw:Exchange=serde_json::from_str(include_str!("../../../examples/assembly.exchange.json")).unwrap();
        let s:Scenario=serde_json::from_str(include_str!("../../../examples/assembly.position-sdt.json")).unwrap();
        (raw.validate().unwrap(),s)
    }
    #[test]fn position_respects_occurrence_transform_and_lever_arm(){
        let(scene,s)=fixture();let r=evaluate(&scene,s).unwrap();
        assert!((r.worst_zone_diameter_mm-0.14).abs()<1e-9);
        assert!(r.worst_case_pass&&r.sdt.gaussian_source.is_none());
    }
    #[test]fn material_coupling_and_size_rejection(){
        let(scene,mut s)=fixture();s.diameter_limit_mm=0.1;
        s.material=Some(MaterialPolicy{feature_type:FeatureType::External,condition:MaterialCondition::Maximum,source:"synthetic".into(),lower_size_mm:9.6,upper_size_mm:9.9,nominal_size_mm:9.8,size_coefficients_mm_per_unit:vec![0.,0.]});
        let r=evaluate(&scene,s).unwrap();assert!(r.worst_case_pass&&r.material.unwrap().joint_worst_case_pass);
        let(_,mut s)=fixture();s.material=Some(MaterialPolicy{feature_type:FeatureType::External,condition:MaterialCondition::Maximum,source:"synthetic".into(),lower_size_mm:9.6,upper_size_mm:9.9,nominal_size_mm:10.,size_coefficients_mm_per_unit:vec![0.,0.]});
        assert!(!evaluate(&scene,s).unwrap().worst_case_pass);
    }
    #[test]fn position_rejects_stale_or_reports_failure(){
        let(scene,mut s)=fixture();s.diameter_limit_mm=0.01;
        assert!(!evaluate(&scene,s).unwrap().worst_case_pass);
        let(_,mut s)=fixture();s.document_key="stale".into();assert!(evaluate(&scene,s).is_err());
    }
}
