//! Joint dimensional and observed GD&T evaluation of identical explicit
//! manufacturing cases. Observation points are supplied externally; do not
//! infer whole-feature shape or size from contact witness motion.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey,ValidatedScene,AnalyticSurface};
use crate::{gdt,datum_321,datum_frame_transfer as transfer,parametric_propagation as prop,parametric_pose};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum DatumMode{
    NominalWorld,
    RigidOccurrence,
    Observed321{minimum_locator_span_mm:f64,maximum_normal_angle_rad:f64},
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct DatumSystem{
    pub id:String,pub datum:gdt::DatumSpec,pub mode:DatumMode,pub evidence:String,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Material{
    pub feature_type:gdt::FeatureType,pub condition:gdt::MaterialCondition,
    pub lower_size_mm:f64,pub upper_size_mm:f64,pub source:String,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Zone{
    FixedNormalForm{normal:V},ParallelSlab{datum_axis:gdt::Axis},
    PerpendicularSlab{datum_axis:gdt::Axis,zone_normal_axis:gdt::Axis},
    PlaneProfileFixed,AxisParallelism{datum_axis:gdt::Axis},
    AxisPosition{material:Option<Material>},
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Check{
    pub id:String,pub feature:FaceKey,pub datum_system_id:String,pub tolerance_mm:f64,pub source:String,pub zone:Zone,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct LocatorObservation{
    pub datum_system_id:String,pub source:String,pub primary_points_mm:[V;3],pub secondary_points_mm:[V;2],pub tertiary_point_mm:V,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Observation{
    Points{points_mm:Vec<V>},AxisSegment{endpoints_mm:[V;2],observed_size_mm:Option<f64>,size_source:Option<String>},
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct ObservedCheck{pub check_id:String,pub source:String,pub observation:Observation}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Observations{
    pub case_id:String,pub expected_variable_values:Vec<f64>,pub same_case_evidence:String,
    pub locators:Vec<LocatorObservation>,pub checks:Vec<ObservedCheck>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:prop::Scenario,pub datum_systems:Vec<DatumSystem>,pub checks:Vec<Check>,pub observations:Vec<Observations>,
}
#[derive(Debug,Serialize)]
pub struct FrameTrace{
    pub datum_system_id:String,pub mode:&'static str,pub definition_evidence:String,
    pub locator_observations_source:Option<String>,pub nominal:gdt::Frame,pub located:Option<gdt::Frame>,pub diagnostic:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct CheckTrace{pub check_id:String,pub feature:FaceKey,pub datum_system_id:String,pub result:Option<gdt::CheckResult>,pub status:&'static str}
#[derive(Debug,Serialize)]
pub struct CaseTrace{
    pub case_id:String,pub same_case_evidence:Option<String>,pub frames:Vec<FrameTrace>,
    pub checks:Vec<CheckTrace>,pub dimensional_pass:Option<bool>,pub joint_classification:&'static str,
}
#[derive(Debug,Serialize)]
pub struct TargetSummary{pub check_id:String,pub feature:FaceKey,pub passed:usize,pub failed:usize,pub unknown:usize,pub observed_max_deviation_mm:Option<f64>}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub propagation:prop::Report,pub cases:Vec<CaseTrace>,pub targets:Vec<TargetSummary>,
    pub joint_pass:usize,pub joint_fail:usize,pub joint_unknown:usize,pub ordered_datum_system_ids:Vec<String>,
}
fn present(x:&str)->bool{!x.trim().is_empty()}
fn bounded_point(p:&V)->bool{p.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
fn build_frame(scene:&ValidatedScene,d:&DatumSystem,n:&gdt::Frame,c:&prop::CaseReport,o:Option<&Observations>,reviewer:&str)->Result<gdt::Frame,String>{
    let clone_frame=|f:&gdt::Frame|gdt::Frame{origin_mm:f.origin_mm,x:f.x,y:f.y,z:f.z};
    match &d.mode{
        DatumMode::NominalWorld=>Ok(clone_frame(n)),
        DatumMode::RigidOccurrence=>{
            let p=c.solution.as_ref().filter(|r|r.locally_satisfied).and_then(|r|r.parts.iter().find(|p|p.occurrence_key==d.datum.primary.face.occurrence_key))
                .ok_or("datum occurrence has no resolved rigid pose")?;
            transfer::rigid(n,&p.pose)
        }
        DatumMode::Observed321{minimum_locator_span_mm,maximum_normal_angle_rad}=>{
            let l=o.and_then(|o|o.locators.iter().find(|l|l.datum_system_id==d.id)).ok_or("missing same-case 3-2-1 observations")?;
            let s=datum_321::Scenario{document_key:scene.document_key.clone(),reviewer:reviewer.to_owned(),observations_source:l.source.clone(),datum:d.datum.clone(),
                primary_points_mm:l.primary_points_mm,secondary_points_mm:l.secondary_points_mm,tertiary_point_mm:l.tertiary_point_mm,
                minimum_locator_span_mm:*minimum_locator_span_mm,maximum_normal_angle_rad:*maximum_normal_angle_rad};
            Ok(datum_321::evaluate(scene,&s)?.located)
        }
    }
}
fn zone(c:&Check,o:&ObservedCheck,f:&FrameTrace)->Result<gdt::Zone,String>{
    let located=f.located.as_ref().ok_or("unresolved datum frame")?;
    let point=|p:V|transfer::transfer(p,located,&f.nominal);
    let points=|p:&[V]|p.iter().copied().map(point).collect::<Result<Vec<_>,String>>();
    match (&c.zone,&o.observation){
        (Zone::FixedNormalForm{normal},Observation::Points{points_mm})=>Ok(gdt::Zone::FixedNormalForm{normal:*normal,points_mm:points(points_mm)?}),
        (Zone::ParallelSlab{datum_axis},Observation::Points{points_mm})=>Ok(gdt::Zone::ParallelSlab{datum_axis:*datum_axis,points_mm:points(points_mm)?}),
        (Zone::PerpendicularSlab{datum_axis,zone_normal_axis},Observation::Points{points_mm})=>Ok(gdt::Zone::PerpendicularSlab{datum_axis:*datum_axis,zone_normal_axis:*zone_normal_axis,points_mm:points(points_mm)?}),
        (Zone::PlaneProfileFixed,Observation::Points{points_mm})=>Ok(gdt::Zone::PlaneProfileFixed{points_mm:points(points_mm)?}),
        (Zone::AxisParallelism{datum_axis},Observation::AxisSegment{endpoints_mm,observed_size_mm:None,size_source:None})=>
            Ok(gdt::Zone::AxisParallelism{datum_axis:*datum_axis,observed_axis_endpoints_mm:[point(endpoints_mm[0])?,point(endpoints_mm[1])?]}),
        (Zone::AxisPosition{material},Observation::AxisSegment{endpoints_mm,observed_size_mm,size_source})=>{
            let bonus=match (material,observed_size_mm,size_source){
                (Some(m),Some(size),Some(src)) if present(src)=>Some(gdt::Bonus{feature_type:m.feature_type,condition:m.condition,lower_size_mm:m.lower_size_mm,
                    upper_size_mm:m.upper_size_mm,observed_size_mm:*size,source:format!("{} | observation: {}",m.source,src)}),
                (None,None,None)=>None,
                _=>return Err("material-conditioned position requires explicit corresponding size observation and source".into())
            };
            Ok(gdt::Zone::AxisPosition{observed_axis_endpoints_mm:[point(endpoints_mm[0])?,point(endpoints_mm[1])?],bonus})
        }
        _=>Err("observation kind does not match reviewed zone".into())
    }
}
/// Validate case identity, observation shape, sources and resource limits
/// independently of a local solver result. Intake uses the same contract.
pub(crate) fn observation_index(r:&Request)->Result<BTreeMap<&str,&Observations>,String>{
    let s=&r.model;
    let systems:BTreeMap<_,_>=r.datum_systems.iter().map(|d|(d.id.as_str(),d)).collect();
    let checks:BTreeMap<_,_>=r.checks.iter().map(|c|(c.id.as_str(),c)).collect();
    if systems.len()!=r.datum_systems.len()||checks.len()!=r.checks.len()||r.observations.len()>s.cases.len(){
        return Err("invalid observation inventory or duplicate reviewed IDs".into())
    }
    let mut by_case=BTreeMap::new();let mut total_points=0usize;
    for o in &r.observations{
        let c=s.cases.iter().find(|c|c.id==o.case_id).ok_or("observation case absent from manufacturing model")?;
        if c.values!=o.expected_variable_values||!present(&o.same_case_evidence)||by_case.insert(o.case_id.as_str(),o).is_some()||
            o.checks.len()>r.checks.len()||o.locators.len()>systems.len(){return Err("stale or undocumented same-case observations".into())}
        let mut check_ids=BTreeSet::new();let mut locator_ids=BTreeSet::new();
        for l in &o.locators{
            if !systems.get(l.datum_system_id.as_str()).is_some_and(|d|matches!(&d.mode,DatumMode::Observed321{..}))||
                !locator_ids.insert(l.datum_system_id.as_str())||!present(&l.source)||
                l.primary_points_mm.iter().chain(&l.secondary_points_mm).chain(std::iter::once(&l.tertiary_point_mm)).any(|p|!bounded_point(p)){
                return Err("invalid same-case datum locator observation".into())
            }
        }
        for v in &o.checks{
            if !checks.contains_key(v.check_id.as_str())||!check_ids.insert(v.check_id.as_str())||!present(&v.source){return Err("duplicate or undocumented zone observation".into())}
            let k=checks[v.check_id.as_str()];
            let compatible=match (&k.zone,&v.observation){
                (Zone::FixedNormalForm{..}|Zone::ParallelSlab{..}|Zone::PerpendicularSlab{..}|Zone::PlaneProfileFixed,Observation::Points{..})=>true,
                (Zone::AxisParallelism{..}|Zone::AxisPosition{material:None},Observation::AxisSegment{observed_size_mm:None,size_source:None,..})=>true,
                (Zone::AxisPosition{material:Some(_)},Observation::AxisSegment{observed_size_mm:Some(size),size_source:Some(source),..})=>
                    size.is_finite()&&*size>0.0&&present(source),
                _=>false,
            };
            if !compatible{return Err("observed geometry or size evidence does not match reviewed zone".into())}
            match &v.observation{
                Observation::Points{points_mm}=>{
                    if !(3..=4096).contains(&points_mm.len())||points_mm.iter().any(|p|!bounded_point(p)){return Err("invalid finite zone sample set".into())}
                    total_points=total_points.saturating_add(points_mm.len());
                }
                Observation::AxisSegment{endpoints_mm,..}=>{
                    if endpoints_mm.iter().any(|p|!bounded_point(p)){return Err("invalid observed axis endpoints".into())}
                    total_points=total_points.saturating_add(2);
                }
            }
        }
    }
    if total_points>65536{return Err("joint GD&T observation budget exceeded".into())}
    Ok(by_case)
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    let s=&r.model;let scene=exchange.validate().map_err(|e|format!("{e:?}"))?;
    if !(1..=16).contains(&r.datum_systems.len())||!(1..=32).contains(&r.checks.len())||
        s.cases.is_empty()||s.cases.len()>128||r.observations.len()>s.cases.len(){return Err("invalid joint GD&T scenario inventory".into())}
    let mut systems=BTreeMap::new();
    for d in &r.datum_systems{
        if !present(&d.id)||!present(&d.evidence)||systems.insert(d.id.as_str(),d).is_some(){return Err("duplicate or undocumented datum system".into())}
        gdt::nominal_frame(&scene,&d.datum)?;
        if matches!(&d.mode,DatumMode::RigidOccurrence)&&!s.assembly.parts.iter().any(|p|p.occurrence_key==d.datum.primary.face.occurrence_key){
            return Err("rigid datum occurrence outside reviewed assembly".into())
        }
        if matches!(&d.mode,DatumMode::RigidOccurrence)&&s.bindings.iter().any(|b|
            [&d.datum.primary,&d.datum.secondary,&d.datum.tertiary].iter().any(|f|f.face==b.face)){
            return Err("rigid datum frame cannot represent local manufacturing bindings on datum faces; supply observed 3-2-1 locators or explicitly choose nominal world reference".into())
        }
        if let DatumMode::Observed321{minimum_locator_span_mm,maximum_normal_angle_rad}=&d.mode{
            if !minimum_locator_span_mm.is_finite()||*minimum_locator_span_mm<=0.0||
                !maximum_normal_angle_rad.is_finite()||*maximum_normal_angle_rad<=0.0||*maximum_normal_angle_rad>0.5{
                return Err("invalid reviewed 3-2-1 locator bounds".into())
            }
        }
    }
    let mut ids=BTreeSet::new();
    for c in &r.checks{
        if !present(&c.id)||!ids.insert(c.id.as_str())||!present(&c.source)||!systems.contains_key(c.datum_system_id.as_str())||
            !c.tolerance_mm.is_finite()||c.tolerance_mm<0.0||!scene.faces.iter().any(|f|f.key==c.feature){
            return Err("invalid reviewed GD&T check".into())
        }
        let feature=scene.faces.iter().find(|f|f.key==c.feature).ok_or("missing nominal feature")?;
        let axis=matches!(&c.zone,Zone::AxisPosition{..}|Zone::AxisParallelism{..});
        if (axis&&!matches!(&feature.surface,AnalyticSurface::Cylinder(_)))||(!axis&&!matches!(&feature.surface,AnalyticSurface::Plane(_))){
            return Err("reviewed zone requires matching exact analytic feature".into())
        }
        if let Zone::AxisPosition{material:Some(m)}=&c.zone{
            if !present(&m.source)||!m.lower_size_mm.is_finite()||!m.upper_size_mm.is_finite()||m.lower_size_mm<=0.0||m.upper_size_mm<m.lower_size_mm{
                return Err("invalid reviewed material size limits".into())
            }
        }
    }
    let by_case=observation_index(r)?;
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let propagation=prop::evaluate(exchange,s)?;
    let mut cases=Vec::new();let mut targets:Vec<_>=r.checks.iter().map(|c|TargetSummary{check_id:c.id.clone(),feature:c.feature.clone(),passed:0,failed:0,unknown:0,observed_max_deviation_mm:None}).collect();
    let (mut joint_pass,mut joint_fail,mut joint_unknown)=(0,0,0);
    for c in &propagation.cases{
        let o=by_case.get(c.id.as_str()).copied();let dimensional_pass=c.measurements.as_ref().map(|v|v.iter().all(|v|v.within_limits));
        let mut frames=Vec::new();
        for d in &r.datum_systems{
            let nominal=gdt::nominal_frame(&scene,&d.datum)?;
            let (located,diagnostic)=if dimensional_pass.is_none(){(None,Some("local manufacturing case unresolved".into()))}
                else{match build_frame(&scene,d,&nominal,c,o,&s.assembly.reviewer){Ok(f)=>(Some(f),None),Err(e)=>(None,Some(e))}};
            let mode=match &d.mode{DatumMode::NominalWorld=>"nominal_world",DatumMode::RigidOccurrence=>"rigid_occurrence",DatumMode::Observed321{..}=>"observed_321"};
            let locator_observations_source=o.and_then(|o|o.locators.iter().find(|l|l.datum_system_id==d.id)).map(|l|l.source.clone());
            frames.push(FrameTrace{datum_system_id:d.id.clone(),mode,definition_evidence:d.evidence.clone(),locator_observations_source,nominal,located,diagnostic});
        }
        let mut checks=Vec::new();
        for (j,k) in r.checks.iter().enumerate(){
            let f=frames.iter().find(|f|f.datum_system_id==k.datum_system_id).ok_or("missing datum trace")?;
            let observation=o.and_then(|o|o.checks.iter().find(|x|x.check_id==k.id));
            let result=if let (Some(v),Some(_))=(observation,&f.located){
                let z=zone(k,v,f)?;
                let check=gdt::Check{id:k.id.clone(),feature:k.feature.clone(),tolerance_mm:k.tolerance_mm,source:k.source.clone(),observations_source:v.source.clone(),confirmed:true,zone:z};
                let d=systems[k.datum_system_id.as_str()];
                let report=gdt::evaluate(&scene,&gdt::Scenario{document_key:scene.document_key.clone(),reviewer:s.assembly.reviewer.clone(),datum:d.datum.clone(),checks:vec![check]})?;
                Some(report.results.into_iter().next().ok_or("missing zone result")?)
            }else{None};
            let status=if let Some(q)=&result{
                let t=&mut targets[j];t.observed_max_deviation_mm=Some(t.observed_max_deviation_mm.map_or(q.deviation_mm,|x|x.max(q.deviation_mm)));
                if q.observed_zone_pass{t.passed+=1;"observed_zone_pass"}else{t.failed+=1;"observed_zone_fail"}
            }else{targets[j].unknown+=1;if f.located.is_none(){"datum_or_local_case_unresolved"}else{"observation_missing"}};
            checks.push(CheckTrace{check_id:k.id.clone(),feature:k.feature.clone(),datum_system_id:k.datum_system_id.clone(),result,status});
        }
        let classification=if dimensional_pass==Some(false)||checks.iter().any(|c|c.result.as_ref().is_some_and(|q|!q.observed_zone_pass)){
            joint_fail+=1;"observed_joint_failure"
        }else if dimensional_pass==Some(true)&&checks.iter().all(|c|c.result.as_ref().is_some_and(|q|q.observed_zone_pass)){
            joint_pass+=1;"observed_joint_pass"
        }else{joint_unknown+=1;"joint_unknown"};
        cases.push(CaseTrace{case_id:c.id.clone(),same_case_evidence:o.map(|o|o.same_case_evidence.clone()),frames,checks,dimensional_pass,joint_classification:classification});
    }
    Ok(Report{document_key:exchange.document_key.clone(),basis:"One existing finite-dimensional propagation run, externally supplied explicit world observations matched to identical signed case offsets. Rigid or reviewed ordered 3-2-1 datum frames transfer observations to nominal coordinates; existing GD&T kernel evaluates sampled slabs, profile or axis segments. Missing observations or unresolved frames are unknown, not failures. No whole-feature deformation, datum simulator, standard-compliance or production-yield certificate.",
        propagation,cases,targets,joint_pass,joint_fail,joint_unknown,ordered_datum_system_ids:r.datum_systems.iter().map(|d|d.id.clone()).collect()})
}
