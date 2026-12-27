//! Reuse one explicit case-linked analysis and its exact observations for
//! fixed upper / common planar movable lower axis patterns. No second
//! manufacturing solve, no inferred hole centers or 3D datum simulator.
use serde::{Deserialize,Serialize};
use serde_json::Value;
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{parametric_joint_gdt as joint,pattern_position as pattern,datum_frame_transfer as transfer,gdt,fit};
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Member{
    pub check_id:String,pub lower_diameter_limit_mm:f64,pub apply_material_to_lower:bool,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Group{
    pub id:String,pub datum_system_id:String,pub datum_axis:gdt::Axis,pub source:String,
    pub confirmed_common_translation:bool,pub maximum_common_translation_mm:f64,
    pub rotation:Option<pattern::RotationPolicy>,pub members:Vec<Member>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub analysis:joint::Request,pub patterns:Vec<Group>}
#[derive(Debug,Serialize)]
pub struct CasePattern{
    pub case_id:String,pub status:&'static str,pub missing_check_ids:Vec<String>,
    pub observations_source:Option<String>,pub evaluation:Option<Value>,\n    pub diagnostic:Option<String>,pub unresolved_member_details:Vec<UnresolvedMember>,
}
#[derive(Debug,Serialize)]
pub struct UnresolvedMember{pub check_id:String,pub status:&'static str,pub diagnostic:Option<String>}
#[derive(Debug,Serialize)]
pub struct PatternReport{
    pub id:String,pub datum_system_id:String,pub source:String,pub faces:Vec<FaceKey>,
    pub cases:Vec<CasePattern>,pub observed_pass:usize,pub observed_failure_or_estimate:usize,pub unknown:usize,
    pub observed_fixed_or_size_failure:usize,pub floating_failure_estimate_only:usize,pub finite_pass_fraction_bounds:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct CaseSummary{pub case_id:String,pub dimensional_zone_result:&'static str,pub pattern_result:&'static str,pub combined_result:&'static str,pub qualification_status:&'static str}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub analysis:joint::Report,pub groups:Vec<PatternReport>,pub cases:Vec<CaseSummary>,
    pub combined_pass:usize,pub combined_fail_or_estimate:usize,pub combined_unknown:usize,
    pub combined_observed_failure:usize,pub combined_floating_estimate_only:usize,pub finite_pass_fraction_bounds:[f64;2],
}
fn bounded(v:f64)->bool{v.is_finite()&&(0.0..=1e9).contains(&v)}
fn rotation(r:&pattern::RotationPolicy)->pattern::RotationPolicy{
    pattern::RotationPolicy{confirmed:r.confirmed,source:r.source.clone(),pivot_mm:r.pivot_mm,
        maximum_absolute_angle_rad:r.maximum_absolute_angle_rad,requested_objective_gap_mm:r.requested_objective_gap_mm,
        maximum_angle_evaluations:r.maximum_angle_evaluations}
}
pub fn evaluate(exchange:&Exchange,cylinders:&fit::CylinderTrimInput,r:&Request)->Result<Report,String>{
    let scene=exchange.validate().map_err(|e|format!("{e:?}"))?;
    let (bands,_)=fit::validated_bands(&scene,cylinders)?;
    let by_face:BTreeMap<_,_>=bands.iter().map(|b|(&b.p.face,b)).collect();
    let a=&r.analysis;
    if !(1..=4).contains(&r.patterns.len())||a.model.cases.is_empty()||a.model.cases.len()>128||
        r.patterns.iter().map(|g|g.members.len()).sum::<usize>().saturating_mul(a.model.cases.len())>1024{
        return Err("invalid case-linked pattern inventory or observation budget".into())
    }
    let systems:BTreeMap<_,_>=a.datum_systems.iter().map(|d|(d.id.as_str(),d)).collect();
    let checks:BTreeMap<_,_>=a.checks.iter().map(|c|(c.id.as_str(),c)).collect();
    let mut group_ids=BTreeSet::new();
    for g in &r.patterns{
        let d=systems.get(g.datum_system_id.as_str()).ok_or("missing pattern datum system")?;
        if g.id.trim().is_empty()||!group_ids.insert(g.id.as_str())||g.source.trim().is_empty()||
            !g.confirmed_common_translation||!bounded(g.maximum_common_translation_mm)||!(2..=32).contains(&g.members.len()){
            return Err("invalid reviewed pattern specification".into())
        }
        if let Some(p)=&g.rotation{
            if !p.confirmed||p.source.trim().is_empty()||p.pivot_mm.iter().any(|x|!x.is_finite()||x.abs()>1e9)||
                !p.maximum_absolute_angle_rad.is_finite()||!(0.0..=std::f64::consts::PI).contains(&p.maximum_absolute_angle_rad)||
                !p.requested_objective_gap_mm.is_finite()||p.requested_objective_gap_mm<=0.0||p.requested_objective_gap_mm>1e3||
                !(1..=129).contains(&p.maximum_angle_evaluations){return Err("invalid reviewed pattern rotation policy".into())}
        }
        let frame=gdt::nominal_frame(&scene,&d.datum)?;
        let n=match g.datum_axis{gdt::Axis::X=>frame.x,gdt::Axis::Y=>frame.y,gdt::Axis::Z=>frame.z};
        let mut faces=BTreeSet::new();
        for m in &g.members{
            let c=checks.get(m.check_id.as_str()).ok_or("missing reviewed fixed axis check")?;
            let joint::Zone::AxisPosition{material}=&c.zone else{return Err("pattern member must reference an existing axis-position check".into())};
            let b=by_face.get(&c.feature).ok_or("pattern member lacks exact validated cylindrical band")?;
            if c.datum_system_id!=g.datum_system_id||c.feature.occurrence_key!=d.datum.primary.face.occurrence_key||
                !faces.insert(&c.feature)||!bounded(c.tolerance_mm)||!bounded(m.lower_diameter_limit_mm)||
                b.p.material_side!=fit::MaterialSide::OutsideRadius||
                crate::relations::norm(crate::mobility::cross(n,b.c.axis_direction))>1e-10{
                return Err("pattern requires distinct aligned internal bands on the datum occurrence".into())
            }
            if m.apply_material_to_lower&&material.is_none(){return Err("lower material allowance requires reviewed upper size definition".into())}
            if let Some(v)=material{
                if !matches!(v.feature_type,gdt::FeatureType::Internal)||2.0*b.c.radius_mm<v.lower_size_mm||2.0*b.c.radius_mm>v.upper_size_mm{
                    return Err("pattern material policy requires matching internal nominal size".into())
                }
            }
        }
    }
    let analysis=joint::evaluate(exchange,a)?;
    let mut groups=Vec::new();
    for g in &r.patterns{
        let d=systems[g.datum_system_id.as_str()];
        let mut cases=Vec::new();let (mut pass,mut fail,mut unknown,mut fixed_fail,mut estimate_only)=(0,0,0,0,0);
        for c in &analysis.cases{
            let frame=c.frames.iter().find(|f|f.datum_system_id==g.datum_system_id).ok_or("missing pattern datum trace")?;
            let obs=a.observations.iter().find(|o|o.case_id==c.case_id);
            let mut missing=Vec::new();let mut members=Vec::new();let mut unresolved=Vec::new();
            let mut known_upper_failure=false;let mut diagnostic=None;
            if let (Some(located),Some(o))=(&frame.located,obs){
                for m in &g.members{
                    let k=checks[m.check_id.as_str()];
                    let trace=c.checks.iter().find(|q|q.check_id==m.check_id).ok_or("missing upper zone trace")?;
                    let Some(upper)=&trace.result else{
                        missing.push(m.check_id.clone());unresolved.push(UnresolvedMember{check_id:m.check_id.clone(),
                            status:trace.status,diagnostic:trace.diagnostic.clone()});continue
                    };
                    known_upper_failure|=!upper.observed_zone_pass;
                    let Some(v)=o.checks.iter().find(|v|v.check_id==m.check_id)else{return Err("resolved upper check lacks original observation".into())};
                    let joint::Observation::AxisSegment{endpoints_mm,observed_size_mm,size_source}=&v.observation else{return Err("axis pattern observation must be the same straight segment as the upper check".into())};
                    let joint::Zone::AxisPosition{material}=&k.zone else{return Err("invalid pattern zone".into())};
                    let material=match (material,observed_size_mm,size_source){
                        (Some(mat),Some(size),Some(src))=>Some(pattern::Material{bonus:gdt::Bonus{feature_type:mat.feature_type,
                            condition:mat.condition,lower_size_mm:mat.lower_size_mm,upper_size_mm:mat.upper_size_mm,observed_size_mm:*size,
                            source:format!("{} | observation: {}",mat.source,src)},apply_to_fixed:true,apply_to_floating:m.apply_material_to_lower}),
                        (None,None,None)=>None,
                        _=>return Err("pattern material observation does not match the upper check".into()),
                    };
                    let endpoints=transfer::transfer(endpoints_mm[0],located,&frame.nominal)
                        .and_then(|x|transfer::transfer(endpoints_mm[1],located,&frame.nominal).map(|y|[x,y]));
                    let endpoints=match endpoints{Ok(v)=>v,Err(e)=>{
                        missing.push(m.check_id.clone());unresolved.push(UnresolvedMember{check_id:m.check_id.clone(),
                            status:"pattern_observation_transfer_unresolved",diagnostic:Some(e)});continue
                    }};
                    members.push(pattern::Member{face:k.feature.clone(),confirmed:true,observed_axis_endpoints_mm:endpoints,
                        fixed_diameter_limit_mm:k.tolerance_mm,floating_diameter_limit_mm:m.lower_diameter_limit_mm,material});
                }
            }else{
                for m in &g.members{
                    let trace=c.checks.iter().find(|q|q.check_id==m.check_id).ok_or("missing upper zone trace")?;
                    if let Some(q)=&trace.result{known_upper_failure|=!q.observed_zone_pass;}
                    missing.push(m.check_id.clone());unresolved.push(UnresolvedMember{check_id:m.check_id.clone(),status:trace.status,
                        diagnostic:trace.diagnostic.clone().or_else(||frame.diagnostic.clone())});
                }
            }
            let source=obs.map(|o|o.same_case_evidence.clone());
            let result=if members.len()==g.members.len(){
                let evidence=source.as_ref().ok_or("missing same-case evidence")?;
                match pattern::evaluate(&scene,cylinders,&pattern::Scenario{document_key:scene.document_key.clone(),
                    reviewer:a.model.assembly.reviewer.clone(),source:g.source.clone(),observations_source:evidence.clone(),
                    datum:d.datum.clone(),datum_axis:g.datum_axis,confirmed_common_translation:g.confirmed_common_translation,
                    maximum_common_translation_mm:g.maximum_common_translation_mm,rotation:g.rotation.as_ref().map(rotation),members}){
                    Ok(v)=>Some(v),Err(e)=>{diagnostic=Some(e);None}
                }
            }else{None};
            let status=if known_upper_failure{fail+=1;fixed_fail+=1;"observed_fixed_or_size_failure"}else{match result.as_ref().and_then(|v|v["overall_status"].as_str()){
                Some("pass_reviewed_sample_model")=>{pass+=1;"observed_pattern_pass"},
                Some("fail_or_numerical_fail_estimate")=>{
                    fail+=1;
                    let q=result.as_ref().ok_or("missing pattern evaluation")?;
                    if q["all_observed_sizes_within_limits"].as_bool()==Some(false)||q["fixed_status"].as_str()==Some("fail"){
                        fixed_fail+=1;"observed_fixed_or_size_failure"
                    }else{estimate_only+=1;"floating_failure_estimate_only"}
                },
                _=>{unknown+=1;"pattern_unknown"},
            }};
            cases.push(CasePattern{case_id:c.case_id.clone(),status,missing_check_ids:missing,observations_source:source,evaluation:result,diagnostic,unresolved_member_details:unresolved});
        }
        groups.push(PatternReport{id:g.id.clone(),datum_system_id:g.datum_system_id.clone(),source:g.source.clone(),
            faces:g.members.iter().map(|m|checks[m.check_id.as_str()].feature.clone()).collect(),finite_pass_fraction_bounds:[pass as f64/cases.len() as f64,(pass+unknown+estimate_only) as f64/cases.len() as f64],
            cases,observed_pass:pass,observed_failure_or_estimate:fail,unknown,observed_fixed_or_size_failure:fixed_fail,floating_failure_estimate_only:estimate_only});
    }
    let mut cases=Vec::new();let (mut combined_pass,mut combined_fail_or_estimate,mut combined_unknown,mut combined_observed_failure,mut combined_floating_estimate_only)=(0,0,0,0,0);
    for (i,c) in analysis.cases.iter().enumerate(){
        let p=if groups.iter().any(|g|matches!(g.cases[i].status,"observed_fixed_or_size_failure"|"floating_failure_estimate_only")){"observed_pattern_failure_or_estimate"}
            else if groups.iter().all(|g|g.cases[i].status=="observed_pattern_pass"){"observed_pattern_pass"}else{"pattern_unknown"};
        let status=if c.joint_classification=="observed_joint_failure"||p=="observed_pattern_failure_or_estimate"{combined_fail_or_estimate+=1;"observed_failure_or_estimate"}
            else if c.joint_classification=="observed_joint_pass"&&p=="observed_pattern_pass"{combined_pass+=1;"observed_pass"}
            else{combined_unknown+=1;"unknown"};
        let qualification_status=if c.joint_classification=="observed_joint_failure"||groups.iter().any(|g|g.cases[i].status=="observed_fixed_or_size_failure"){
            combined_observed_failure+=1;"observed_failure"
        }else if groups.iter().any(|g|g.cases[i].status=="floating_failure_estimate_only"){
            combined_floating_estimate_only+=1;"floating_failure_estimate_only"
        }else if status=="observed_pass"{"observed_pass"}else{"unknown"};
        cases.push(CaseSummary{case_id:c.case_id.clone(),dimensional_zone_result:c.joint_classification,pattern_result:p,combined_result:status,qualification_status});
    }
    Ok(Report{document_key:analysis.document_key.clone(),basis:"One existing case-linked solve; reuse identical observed axis endpoints and material sizes, transfer to the located datum and evaluate the existing bounded common planar pattern solver. Groups have independent lower-zone poses, not one simultaneous physical fixture. Only resolved original upper observations enter the lower pattern solve; case-specific transfer or solver failures stay unknown unless a known fixed or size failure already determines the result. Numerical failure estimates are retained as such; finite sampled cases are not yield, full composite GD&T or compliance certificates.",
        finite_pass_fraction_bounds:[combined_pass as f64/cases.len() as f64,(cases.len()-combined_observed_failure) as f64/cases.len() as f64],
        analysis,groups,cases,combined_pass,combined_fail_or_estimate,combined_unknown,combined_observed_failure,combined_floating_estimate_only})
}
