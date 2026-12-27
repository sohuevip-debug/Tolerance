//! Review handoff for the existing ideal-mate mixed axial/radial solver.
//! No mobility, geometry or manufacturing solver is implemented here.
use crate::{Job,Project,Report,Stamp,casebook,read_json,stamp,report_hash,write_json,MAX_JSON};
use serde::{Serialize,Deserialize};
use serde_json::{json,Value};
use std::{collections::{BTreeMap,BTreeSet},path::{Path,PathBuf},fs};
use tolerance_assembly::{approval::Approval,proposal::Target,mobility::MobilityScenario,radial_draft};
use tolerance_drafton_bridge::exchange::FaceKey;
#[derive(Clone,Debug,PartialEq,Eq,Serialize)]
pub struct Snapshot{pub job:Job,pub inputs:Vec<Stamp>,pub executable:Stamp,pub report_sha256:String}
fn snapshot(r:&Report)->Result<Snapshot,String>{Ok(Snapshot{job:r.job,inputs:r.inputs.clone(),executable:r.executable.clone(),report_sha256:report_hash(r)?})}
fn latest(project:&Project,job:Job)->Result<&Report,String>{
    let r=project.report.iter().chain(project.report_history.iter()).find(|r|r.job==job).ok_or_else(||format!("run {} first",job.label()))?;
    if !project.report_is_current(r)?{return Err(format!("{} source changed",job.label()))}Ok(r)
}
#[derive(Clone,Debug,PartialEq,Eq,Serialize)]
pub struct CaseSource{pub directory:PathBuf,pub report:Stamp,pub manifest:Stamp,pub snapshot:Snapshot}
fn case_source(c:&casebook::Case,r:&Report)->Result<CaseSource,String>{
    Ok(CaseSource{directory:c.directory.clone(),report:c.result.clone().ok_or("missing calculated case stamp")?,manifest:c.source.clone(),snapshot:snapshot(r)?})
}
#[derive(Clone,Debug)]
pub struct SpatialDraft{pub source:Snapshot,pub cases:Vec<CaseSource>,pub request:Value}
/// Adopt the confirmed audited mobility, not an AI guess at contact or fixation.
/// The reviewed axial limits are carried as candidate spatial targets only.
pub fn spatial_draft(project:&Project,ids:&[PathBuf],rotation:f64)->Result<SpatialDraft,String>{
    if ids.is_empty()||ids.len()>64||ids.iter().collect::<BTreeSet<_>>().len()!=ids.len()||
        !rotation.is_finite()||rotation<=0.||rotation>0.05{return Err("select 1–64 axial cases and explicit rotation bound in (0, 0.05] rad".into())}
    let audit=latest(project,Job::ConstraintAudit)?;
    let key=project.document_key.as_ref().ok_or("load geometry")?;
    let mobility=audit.payload["floating_envelope_template"]["mobility"].clone();
    let _:MobilityScenario=serde_json::from_value(mobility.clone()).map_err(|e|format!("invalid audited mobility: {e}"))?;
    let input=audit.inputs.get(3).ok_or("missing audited mobility source")?;
    let original:MobilityScenario=read_json(&input.path,MAX_JSON)?;
    let normalized=serde_json::to_value(&original).map_err(|e|e.to_string())?;
    if normalized!=mobility||stamp(&input.path)?!=*input||mobility["document_key"].as_str()!=Some(key.as_str()){
        return Err("audited mobility template differs from stamped input".into())
    }
    let mut cases=Vec::new();let mut targets=Vec::new();
    for (i,id) in ids.iter().enumerate(){
        let activated=casebook::activate(project,id)?;let c=activated.case;
        if c.job!=Job::ApprovedAxial{return Err("spatial planar drafts require reviewed axial cases".into())}
        let r=activated.report.ok_or("calculate selected axial case first")?;
        let t=c.inputs.get(3).ok_or("missing axial target")?;let a=c.inputs.get(6).ok_or("missing axial approval")?;
        let target:Value=read_json(&t.path,MAX_JSON)?;let _:Target=serde_json::from_value(target.clone()).map_err(|e|e.to_string())?;
        let approval:Approval=read_json(&a.path,MAX_JSON)?;
        if stamp(&t.path)?!=*t||stamp(&a.path)?!=*a||approval.document_key!=*key||
            r.payload["acceptance_limits_mm"]!=json!(approval.acceptance_limits_mm){return Err("axial case changed during review".into())}
        cases.push(case_source(&c,&r)?);
        targets.push(json!({"id":format!("spatial-{:02}",i+1),"source":format!("reviewed axial case: {}",c.label),
            "target":target,"limits_mm":approval.acceptance_limits_mm}));
    }
    Ok(SpatialDraft{source:snapshot(audit)?,cases,request:json!({"mobility":mobility,"targets":targets,"max_linear_rotation_rad":rotation})})
}
#[derive(Clone,Debug)]
pub struct Attachment{pub paths:Vec<PathBuf>,pub directory:PathBuf}
pub fn attach_spatial(project:&Project,draft:&SpatialDraft,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed{return Err("confirm transfer of planar target limits into a spatial draft".into())}
    let ids=draft.cases.iter().map(|c|c.directory.clone()).collect::<Vec<_>>();
    let rotation=draft.request["max_linear_rotation_rad"].as_f64().ok_or("missing rotation bound")?;
    let current=spatial_draft(project,&ids,rotation)?;
    if current.source!=draft.source||current.cases!=draft.cases||current.request!=draft.request{return Err("spatial source changed; rebuild draft".into())}
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;
        let path=root.join("spatial-request.json");write_json(&path,&current.request)?;
        let request_stamp=stamp(&path)?;
        write_json(&root.join("spatial-source.json"),&json!({"status":"unapproved_spatial_request","constraint_audit":current.source,"source_cases":current.cases,"request":request_stamp}))?;
        let again=spatial_draft(project,&ids,rotation)?;
        if again.source!=draft.source||again.cases!=draft.cases||again.request!=draft.request||stamp(&path)?!=request_stamp{return Err("spatial source changed during export".into())}
        Ok(Attachment{paths:vec![path],directory:root})
    })();
    if result.is_err(){for name in ["spatial-request.json","spatial-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}

#[derive(Clone,Debug)]
pub struct JointDraft{pub spatial:Snapshot,pub radial_cases:Vec<CaseSource>,pub base:Value,pub edited:Value,pub radial_reference:Vec<Value>}
#[derive(Clone)]
struct Size{face:FaceKey,nominal:f64,bounds:[f64;2],origin:Value}
fn size(a:&radial_draft::SizeApproval)->Result<Size,String>{
    let d=a.nominal_diameter_mm;let bounds=[a.lower_deviation_mm,a.upper_deviation_mm];
    if !a.confirmed||!d.is_finite()||d<=0.||!bounds.iter().all(|x|x.is_finite())||bounds[0]>bounds[1]||
        !(d+bounds[0]).is_finite()||!(d+bounds[1]).is_finite()||d+bounds[0]<=0.{return Err("invalid reviewed diameter".into())}
    Ok(Size{face:a.face.clone(),nominal:d,bounds,origin:serde_json::to_value(&a.origin).map_err(|e|e.to_string())?})
}
/// Join finite planar measurement witnesses and existing coherent mate-channel
/// basis with reviewed cylindrical sizes. The size-only coordinates are a
/// candidate box basis, not independent manufactured distributions.
pub fn joint_draft(project:&Project,ids:&[PathBuf])->Result<JointDraft,String>{
    if ids.is_empty()||ids.len()>16||ids.iter().collect::<BTreeSet<_>>().len()!=ids.len(){return Err("select 1–16 distinct calculated radial cases".into())}
    let spatial=latest(project,Job::DraftSpatial)?;
    let key=project.document_key.as_ref().ok_or("load geometry")?;
    let t=&spatial.payload["mate_sdt_template"];
    let mobility=t["mobility"].clone();let _:MobilityScenario=serde_json::from_value(mobility.clone()).map_err(|e|e.to_string())?;
    if mobility["document_key"].as_str()!=Some(key.as_str()){return Err("spatial draft revision mismatch".into())}
    let mut inputs=t["inputs"].as_array().ok_or("missing spatial coordinate basis")?.clone();
    let mut planar=t["measurements"].as_array().ok_or("missing finite planar witnesses")?.clone();
    let rotation=t["max_linear_rotation_rad"].as_f64().filter(|x|x.is_finite()&&*x>0.&&*x<=0.05).ok_or("invalid reviewed rotation domain")?;
    if inputs.is_empty()||planar.is_empty()||planar.len().saturating_add(ids.len()*4)>64{return Err("joint projection probe budget exceeded".into())}
    for m in &mut planar{m["confirmed"]=json!(false);}
    let mut sizes=Vec::<Size>::new();let mut by_face=BTreeMap::<FaceKey,usize>::new();
    let mut pairs=BTreeSet::new();let mut fits=Vec::new();let mut cases=Vec::new();let mut reference=Vec::new();
    for (i,id) in ids.iter().enumerate(){
        let activated=casebook::activate(project,id)?;let c=activated.case;
        if c.job!=Job::ApprovedRadial{return Err("select radial size cases only".into())}
        let r=activated.report.ok_or("calculate selected radial case first")?;
        let path=c.inputs.get(5).ok_or("missing radial approval")?;
        let a:radial_draft::Approval=read_json(&path.path,MAX_JSON)?;
        if stamp(&path.path)?!=*path||a.document_key!=*key||!a.confirmed_fit||!pairs.insert((a.hole.face.clone(),a.shaft.face.clone())){
            return Err("radial approval changed or duplicate fit pair".into())
        }
        for (role,approved) in [("hole",&a.hole),("shaft",&a.shaft)]{
            let s=size(approved)?;
            if r.payload["fit"][role]!=json!(s.face)||r.payload[format!("{role}_diameter_deviation_mm").as_str()]!=json!(s.bounds)||
                r.payload[format!("{role}_origin").as_str()]!=s.origin{return Err("radial result trace differs from reviewed size".into())}
            if let Some(&k)=by_face.get(&s.face){
                let v=&sizes[k];if v.nominal!=s.nominal||v.bounds!=s.bounds||v.origin!=s.origin{return Err("conflicting reviewed sizes on identical exact cylinder face".into())}
            }else{by_face.insert(s.face.clone(),sizes.len());sizes.push(s);}
        }
        let id=format!("joint-fit-{:02}",i+1);
        fits.push(json!({"id":id,"hole":a.hole.face,"shaft":a.shaft.face,"confirmed":false,"source":"",
            "minimum_projected_radial_clearance_mm":null,"maximum_axis_position_diameter_mm":null}));
        reference.push(json!({"id":id,"case":c.label,"reviewed_size_only_limits_mm":a.radial_limits_mm,
            "size_only_interval_mm":r.payload["worst_radial_interval_mm"],"note":"Size-only clearance limits do not establish projected clearance or GD&T."}));
        cases.push(case_source(&c,&r)?);
    }
    let offset=inputs.len();if offset+sizes.len()>128||sizes.len()>64{return Err("joint input or diameter budget exceeded".into())}
    let mut diameters=Vec::new();
    for (i,s) in sizes.iter().enumerate(){
        inputs.push(json!({"variable":{"id":format!("diameter-{:03}",i+1),"unit":"mm","source":"","lower":s.bounds[0],"upper":s.bounds[1]},"channels":[]}));
        let mut coefficients=vec![0.;offset+sizes.len()];coefficients[offset+i]=1.;
        diameters.push(json!({"face":s.face,"confirmed":false,"source":"","diameter_limits_mm":[s.nominal+s.bounds[0],s.nominal+s.bounds[1]],"coefficients_mm_per_unit":coefficients}));
    }
    let base=json!({"mobility":mobility,"reviewer":"","source":"","unassigned_rows_are_ideal":false,
        "inputs":inputs,"planar_measurements":planar,"diameters":diameters,"fits":fits,"max_linear_rotation_rad":rotation,"process":null});
    Ok(JointDraft{spatial:snapshot(spatial)?,radial_cases:cases,edited:base.clone(),base,radial_reference:reference})
}
/// Keep geometric anchors, exact feature IDs, mobility row bindings and units
/// locked. Only explicit engineering fields (including diameter coefficients)
/// may change. Additional process data is a separate reviewed workflow.
fn locked(mut v:Value)->Value{
    if let Some(o)=v.as_object_mut(){for key in ["reviewer","source","unassigned_rows_are_ideal"]{o.remove(key);}}
    if let Some(rows)=v["inputs"].as_array_mut(){for r in rows{if let Some(o)=r["variable"].as_object_mut(){for k in ["source","lower","upper"]{o.remove(k);}}}}
    for (section,fields) in [
        ("planar_measurements",&["confirmed","limits_mm"][..]),
        ("diameters",&["confirmed","source","coefficients_mm_per_unit"][..]),
        ("fits",&["confirmed","source","minimum_projected_radial_clearance_mm","maximum_axis_position_diameter_mm"][..]),
    ]{
        if let Some(rows)=v[section].as_array_mut(){for r in rows{if let Some(o)=r.as_object_mut(){for k in fields{o.remove(*k);}}}}
    }
    v
}
fn pair(a:[f64;2])->bool{a[0].is_finite()&&a[1].is_finite()&&a[0]<=a[1]}
pub fn joint_ready(d:&JointDraft)->Result<(),String>{
    if locked(d.base.clone())!=locked(d.edited.clone()){return Err("geometry, channels, units, size limits or mobility changed; rebuild draft".into())}
    let s:tolerance_assembly::joint_fit::Scenario=serde_json::from_value(d.edited.clone()).map_err(|e|format!("Incomplete joint request: {e}"))?;
    if s.reviewer.trim().is_empty()||s.source.trim().is_empty()||!s.unassigned_rows_are_ideal{return Err("enter reviewer, model evidence and confirm ideal unassigned rows".into())}
    for i in &s.inputs{
        let v=&i.variable;
        if v.source.trim().is_empty()||!pair([v.lower,v.upper]){return Err(format!("{}: enter sourced variable bounds",v.id))}
    }
    for q in &s.planar_measurements{if !q.confirmed||!q.limits_mm.is_some_and(pair){return Err(format!("{}: confirm planar target and limits",q.id))}}
    for d in &s.diameters{
        if !d.confirmed||d.source.trim().is_empty()||d.coefficients_mm_per_unit.len()!=s.inputs.len()||
            d.coefficients_mm_per_unit.iter().any(|x|!x.is_finite())||d.coefficients_mm_per_unit.iter().all(|x|*x==0.){
            return Err("confirm sourced diameter model with explicit nonzero coefficient".into())
        }
    }
    for f in &s.fits{
        if !f.confirmed||f.source.trim().is_empty()||!f.minimum_projected_radial_clearance_mm.is_finite()||
            f.maximum_axis_position_diameter_mm.is_some_and(|x|!x.is_finite()||x<0.){return Err(format!("{}: enter projected clearance requirement and confirm",f.id))}
    }
    Ok(())
}
pub fn attach_joint(project:&Project,d:&JointDraft,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed{return Err("explicit mixed model confirmation required".into())}joint_ready(d)?;
    let ids=d.radial_cases.iter().map(|c|c.directory.clone()).collect::<Vec<_>>();
    let current=joint_draft(project,&ids)?;
    if current.spatial!=d.spatial||current.radial_cases!=d.radial_cases||current.base!=d.base{return Err("mixed model sources changed; rebuild draft".into())}
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;let path=root.join("joint-scenario.json");
        write_json(&path,&d.edited)?;let scenario=stamp(&path)?;
        write_json(&root.join("joint-source.json"),&json!({"status":"reviewed_joint_request_not_calculated",
            "spatial":current.spatial,"radial_cases":current.radial_cases,"size_only_reference":current.radial_reference,"scenario":scenario}))?;
        let again=joint_draft(project,&ids)?;
        if again.spatial!=d.spatial||again.radial_cases!=d.radial_cases||again.base!=d.base||stamp(&path)?!=scenario{return Err("joint source changed during export".into())}
        Ok(Attachment{paths:vec![path],directory:root})
    })();
    if result.is_err(){for name in ["joint-scenario.json","joint-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}

/// External complete joint records. The caller must state units, variable
/// order, provenance and whether the records are measured or simulated.
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObservationPacket{
    pub document_key:String,pub variable_ids:Vec<String>,pub variable_units:Vec<String>,
    pub source_kind:String,pub source:String,pub records:Vec<Vec<f64>>,
}
#[derive(Clone,Debug)]
pub struct ProcessDraft{
    pub report:Snapshot,pub external:Stamp,pub source_kind:String,pub source:String,
    pub variable_ids:Vec<String>,pub variable_units:Vec<String>,pub record_count:usize,
    pub scenario:Value,
}
/// No training, distribution fitting, independent sampling or DFM estimates.
/// Only externally supplied complete records are translated into the existing
/// mixed::Process::Empirical schema, retaining the original stamped request.
pub fn process_draft(project:&Project,packet_path:&Path)->Result<ProcessDraft,String>{
    let r=latest(project,Job::JointFit)?;
    let input=r.inputs.get(3).ok_or("missing reviewed joint request")?;
    let mut scenario:Value=read_json(&input.path,MAX_JSON)?;
    let reviewed:tolerance_assembly::joint_fit::Scenario=serde_json::from_value(scenario.clone()).map_err(|e|e.to_string())?;
    if stamp(&input.path)?!=*input{return Err("joint request changed".into())}
    let variable_ids=reviewed.inputs.iter().map(|x|x.variable.id.clone()).collect::<Vec<_>>();
    let variable_units=reviewed.inputs.iter().map(|x|x.variable.unit.clone()).collect::<Vec<_>>();
    if r.payload["projected_sdt"]["variable_ids"]!=json!(variable_ids)||r.payload["projected_sdt"]["variable_units"]!=json!(variable_units){
        return Err("joint solver variable order differs from source request".into())
    }
    let external=stamp(packet_path)?;let packet:ObservationPacket=read_json(&external.path,MAX_JSON)?;
    let n=variable_ids.len();let constraints=r.payload["constraints"].as_array().ok_or("missing joint constraints")?.len();
    if packet.document_key!=r.document_key||packet.variable_ids!=variable_ids||packet.variable_units!=variable_units||
        !matches!(packet.source_kind.as_str(),"measured"|"external_simulation")||packet.source.trim().is_empty()||
        n==0||packet.records.is_empty()||packet.records.len()>100_000||
        packet.records.len().saturating_mul(n).saturating_mul(n.max(constraints))>100_000_000||
        packet.records.iter().any(|x|x.len()!=n||x.iter().any(|v|!v.is_finite())){
        return Err("joint observation packet revision, order, units, source, complete-record or work-budget mismatch".into())
    }
    if stamp(&external.path)?!=external||!project.report_is_current(r)?{return Err("joint process source changed".into())}
    let record_count=packet.records.len();
    scenario["process"]=json!({"kind":"empirical","source":format!("{}: {}",packet.source_kind,packet.source),"samples":packet.records});
    Ok(ProcessDraft{report:snapshot(r)?,external,source_kind:packet.source_kind,source:packet.source,
        variable_ids,variable_units,record_count,scenario})
}
pub fn attach_process(project:&Project,d:&ProcessDraft,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed{return Err("explicit confirmation of external joint record scope required".into())}
    let current=process_draft(project,&d.external.path)?;
    if current.report!=d.report||current.external!=d.external||current.scenario!=d.scenario{return Err("process source changed; recreate intake".into())}
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;let path=root.join("joint-observed-scenario.json");
        write_json(&path,&current.scenario)?;let scenario=stamp(&path)?;
        write_json(&root.join("joint-observation-source.json"),&json!({"status":"external_joint_records_not_calculated",
            "source_report":current.report,"external_observations":current.external,"source_kind":current.source_kind,
            "source":current.source,"variable_ids":current.variable_ids,"variable_units":current.variable_units,
            "record_count":current.record_count,"scenario":scenario}))?;
        if stamp(&d.external.path)?!=d.external||snapshot(latest(project,Job::JointFit)?)?!=d.report||stamp(&path)?!=scenario{
            return Err("joint observation source changed during export".into())
        }
        Ok(Attachment{paths:vec![path],directory:root})
    })();
    if result.is_err(){for name in ["joint-observed-scenario.json","joint-observation-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}
/// Generate a blank external intake contract; never populate invented observations.
pub fn observation_template(project:&Project)->Result<Value,String>{
    let r=latest(project,Job::JointFit)?;
    let ids=r.payload["projected_sdt"]["variable_ids"].as_array().ok_or("missing variable order")?;
    let units=r.payload["projected_sdt"]["variable_units"].as_array().ok_or("missing variable units")?;
    if ids.is_empty()||ids.len()!=units.len(){return Err("invalid variable order".into())}
    Ok(json!({"document_key":r.document_key,"variable_ids":ids,"variable_units":units,"source_kind":"","source":"","records":[]}))
}

use crate::shared_review::{PolicyDraft,PolicyRow,policy_value};
pub fn prepare_policy(project:&Project)->Result<PolicyDraft,String>{
    let r=latest(project,Job::JointFit)?;
    let input=r.inputs.get(3).ok_or("missing joint model")?;
    let reviewed:tolerance_assembly::joint_fit::Scenario=read_json(&input.path,MAX_JSON)?;
    if stamp(&input.path)?!=*input{return Err("joint source model changed".into())}
    let ids=r.payload["projected_sdt"]["variable_ids"].as_array().ok_or("missing variable IDs")?;
    let units=r.payload["projected_sdt"]["variable_units"].as_array().ok_or("missing variable units")?;
    if ids.len()!=reviewed.inputs.len()||units.len()!=ids.len()||ids.is_empty()||ids.len()>128{return Err("joint variable order mismatch".into())}
    let mut rows=Vec::new();
    for (i,x) in reviewed.inputs.iter().enumerate(){
        let v=&x.variable;
        if ids[i].as_str()!=Some(v.id.as_str())||units[i].as_str()!=Some(v.unit.as_str())||!pair([v.lower,v.upper]){
            return Err("joint variable identity, unit or bounds mismatch".into())
        }
        rows.push(PolicyRow{id:v.id.clone(),unit:v.unit.clone(),current_bounds:[v.lower,v.upper],
            source:String::new(),min_half_width:String::new(),max_half_width:String::new(),cost_coefficient:String::new()});
    }
    Ok(PolicyDraft{report_sha256:report_hash(r)?,inputs:r.inputs.clone(),executable:r.executable.clone(),cost_model_source:String::new(),rows})
}
pub fn attach_policy(project:&Project,d:&PolicyDraft,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed{return Err("confirm mixed allocation bounds and surrogate cost assumptions".into())}
    let policy=policy_value(d)?;let current=prepare_policy(project)?;
    if current.report_sha256!=d.report_sha256||current.inputs!=d.inputs||current.executable!=d.executable||
        current.rows.len()!=d.rows.len()||current.rows.iter().zip(&d.rows).any(|(a,b)|a.id!=b.id||a.unit!=b.unit||a.current_bounds!=b.current_bounds){
        return Err("joint result or variable order changed".into())
    }
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;let path=root.join("joint-allocation-policy.json");
        write_json(&path,&policy)?;let policy_stamp=stamp(&path)?;
        write_json(&root.join("joint-allocation-source.json"),&json!({"status":"reviewed_mixed_allocation_request_not_calculated",
            "source_report_sha256":current.report_sha256,"source_inputs":current.inputs,"source_executable":current.executable,"policy":policy_stamp}))?;
        let again=prepare_policy(project)?;
        if again.report_sha256!=current.report_sha256||again.inputs!=current.inputs||again.executable!=current.executable||stamp(&path)?!=policy_stamp{
            return Err("joint allocation inputs changed during export".into())
        }
        Ok(Attachment{paths:vec![current.inputs[3].path.clone(),path],directory:root})
    })();
    if result.is_err(){for name in ["joint-allocation-policy.json","joint-allocation-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}
