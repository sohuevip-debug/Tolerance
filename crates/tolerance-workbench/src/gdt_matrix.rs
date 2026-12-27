//! Cross-specification / route comparison over the same explicitly observed
//! population. Orchestrates the existing CLI, never scales observations or
//! manufactures new costs. A matrix is review evidence, not a new solver job.
use super::{gdt_handoff,Job,Project,Report,Stamp,MAX_JSON,read_json,report_hash,stamp,write_json};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::{collections::{BTreeMap,BTreeSet},path::{Path,PathBuf}};
use tolerance_assembly::{parametric_gdt_process_options as routes,parametric_gdt_spec_options as specs};

const MAX_CANDIDATES:usize=8;
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Selection{
    pub schema_version:u32,pub document_key:String,pub route_report_sha256:String,pub specification_report_sha256:String,
    pub candidate_ids:Vec<String>,
}
struct Sources<'a>{route:&'a Report,spec:&'a Report,route_request:Value,spec_request:Value,definitions:specs::Request}
fn sources(project:&Project)->Result<Sources<'_>,String>{
    let route=gdt_handoff::current(project,Job::ParametricGdtProcessOptions)?;
    let spec=gdt_handoff::current(project,Job::ParametricGdtSpecOptions)?;
    let route_request=gdt_handoff::source_request(route)?;
    let spec_request=gdt_handoff::source_request(spec)?;
    let typed:routes::Request=serde_json::from_value(route_request.clone()).map_err(|e|e.to_string())?;
    if !matches!(typed.analysis,routes::Analysis::Individual{..})||
        route_request["analysis"]["request"]!=spec_request["analysis"]||
        route.document_key!=spec.document_key||route.executable!=spec.executable||route.inputs.get(..3)!=spec.inputs.get(..3){
        return Err("matrix requires individual zone source reports with byte-stamped identical geometry, CLI and exactly equal case-linked analysis; export specification handoff from the route report".into())
    }
    let definitions=serde_json::from_value(spec_request.clone()).map_err(|e|e.to_string())?;
    Ok(Sources{route,spec,route_request,spec_request,definitions})
}
pub fn available(project:&Project)->bool{
    [Job::ParametricGdtProcessOptions,Job::ParametricGdtSpecOptions].into_iter().all(|j|
        project.report.iter().chain(project.report_history.iter()).any(|r|r.job==j))
}
pub fn selection(project:&Project)->Result<Selection,String>{
    let s=sources(project)?;
    Ok(Selection{schema_version:1,document_key:s.route.document_key.clone(),route_report_sha256:report_hash(s.route)?,
        specification_report_sha256:report_hash(s.spec)?,candidate_ids:s.definitions.candidates.iter().map(|c|c.id.clone()).collect()})
}
#[derive(Clone,Debug,Deserialize,Serialize)]
struct SpecSummary{id:String,weighted_absolute_change:f64,maximum_widening_mm:f64,policy_status:String}
#[derive(Debug,Deserialize)]
struct SpecReport{ baseline:SpecSummary,options:Vec<SpecSummary> }
#[derive(Clone,Debug,Deserialize,Serialize)]
struct Target{kind:routes::TargetKind,id:String,pass_fraction_bounds:[f64;2],required_pass_fraction:Option<f64>,
    #[serde(skip_serializing)] faces:Vec<tolerance_drafton_bridge::exchange::FaceKey>}
#[derive(Clone,Debug,Deserialize)]
struct Case{case_id:String,classification:String}
#[derive(Debug,Deserialize)]
struct Route{
    id:String,records:usize,unrepresented_records:usize,cases:Vec<Case>,pass_fraction_bounds:[f64;2],unknown_fraction:f64,
    total_cost_per_started_unit:f64,cost_per_accepted_record_lower:Option<f64>,cost_per_accepted_record_upper:Option<f64>,
    objective_value:Option<f64>,meets_finite_policy:bool,targets:Vec<Target>,
}
#[derive(Debug,Deserialize)]
struct RouteReport{cost_unit:String,lot_size:usize,objective:Value,baseline_route_id:String,routes:Vec<Route>,
    nominal_dimensional_within_limits:bool,minimum_joint_pass_fraction:f64,maximum_unknown_fraction:f64}
#[derive(Debug,Serialize)]
struct Paired{recovered:usize,regressed:usize,unresolved:usize,unchanged:usize,unrepresented:usize}
#[derive(Debug,Serialize)]
struct Row{
    specification_id:String,route_id:String,record_count:usize,unrepresented_records:usize,pass_fraction_bounds:[f64;2],
    unknown_fraction:f64,total_cost_per_started_unit:f64,cost_per_accepted_record_lower:Option<f64>,cost_per_accepted_record_upper:Option<f64>,
    objective_value:Option<f64>,weighted_absolute_change:f64,maximum_widening_mm:f64,pooled_specification_policy_status:String,
    meets_route_finite_policy:bool,within_reviewed_specification_bounds:bool,eligible_for_frontier:bool,paired_vs_same_route_original_limits:Paired,
    targets:Vec<Target>,nondominated_among_eligible:bool,
}
fn paired(b:&Route,v:&Route)->Result<Paired,String>{
    // Only same route and record identity can be paired, never separate routes.
    let old:BTreeMap<_,_>=b.cases.iter().map(|c|(c.case_id.as_str(),c.classification.as_str())).collect();
    let mut seen=BTreeSet::new();let mut p=Paired{recovered:0,regressed:0,unresolved:0,unchanged:0,unrepresented:b.unrepresented_records};
    if b.records!=v.records||b.unrepresented_records!=v.unrepresented_records||old.len()!=b.cases.len()||b.cases.len()!=v.cases.len(){
        return Err("route population changed across specifications".into())
    }
    for c in &v.cases{
        if !seen.insert(c.case_id.as_str()){return Err("duplicate comparison case".into())}
        let o=*old.get(c.case_id.as_str()).ok_or("route case membership changed")?;
        match (o,c.classification.as_str()){
            ("pass","observed_failure")=>p.regressed+=1,("observed_failure","pass")=>p.recovered+=1,
            ("pass","pass")|("observed_failure","observed_failure")=>p.unchanged+=1,
            _=>p.unresolved+=1,
        }
    }
    Ok(p)
}
fn targets_match(a:&[Target],b:&[Target])->bool{
    a.len()==b.len()&&a.iter().zip(b).all(|(x,y)|x.kind==y.kind&&x.id==y.id&&x.required_pass_fraction==y.required_pass_fraction&&x.faces==y.faces)
}
fn rows(b:&RouteReport,v:&RouteReport,s:&SpecSummary)->Result<Vec<Row>,String>{
    if b.cost_unit!=v.cost_unit||b.lot_size!=v.lot_size||b.objective!=v.objective||b.baseline_route_id!=v.baseline_route_id||b.routes.len()!=v.routes.len()||b.nominal_dimensional_within_limits!=v.nominal_dimensional_within_limits||
        b.minimum_joint_pass_fraction!=v.minimum_joint_pass_fraction||b.maximum_unknown_fraction!=v.maximum_unknown_fraction{
        return Err("route cost objective or policy inventory changed".into())
    }
    let mut out=Vec::new();let mut seen=BTreeSet::new();
    for r in &v.routes{
        if !seen.insert(r.id.as_str()){return Err("duplicate route in comparison report".into())}
        let base=b.routes.iter().find(|a|a.id==r.id).ok_or("missing baseline route")?;
        if !targets_match(&base.targets,&r.targets)||base.total_cost_per_started_unit!=r.total_cost_per_started_unit{
            return Err("fixed target or recurring/set-up costs changed".into())
        }
        if !r.pass_fraction_bounds.iter().all(|x|x.is_finite()&&(0.0..=1.0).contains(x))||
            r.pass_fraction_bounds[0]>r.pass_fraction_bounds[1]||!r.unknown_fraction.is_finite()||
            !(0.0..=1.0).contains(&r.unknown_fraction)||!s.weighted_absolute_change.is_finite(){
            return Err("invalid finite comparison metrics".into())
        }
        let in_bounds=s.policy_status!="outside_reviewed_specification_bounds";
        // Pooled specification screening is reported separately, since it
        // combines disjoint populations and excludes unrepresented records.
        out.push(Row{specification_id:s.id.clone(),route_id:r.id.clone(),record_count:r.records,unrepresented_records:r.unrepresented_records,
            pass_fraction_bounds:r.pass_fraction_bounds,unknown_fraction:r.unknown_fraction,total_cost_per_started_unit:r.total_cost_per_started_unit,
            cost_per_accepted_record_lower:r.cost_per_accepted_record_lower,cost_per_accepted_record_upper:r.cost_per_accepted_record_upper,
            objective_value:r.objective_value,weighted_absolute_change:s.weighted_absolute_change,maximum_widening_mm:s.maximum_widening_mm,
            pooled_specification_policy_status:s.policy_status.clone(),meets_route_finite_policy:r.meets_finite_policy,within_reviewed_specification_bounds:in_bounds,
            eligible_for_frontier:in_bounds&&r.meets_finite_policy&&r.objective_value.is_some_and(|x|x.is_finite()),
            paired_vs_same_route_original_limits:paired(base,r)?,targets:r.targets.clone(),nondominated_among_eligible:false});
    }
    Ok(out)
}
fn dominates(a:&Row,b:&Row)->bool{
    let (Some(ac),Some(bc))=(a.objective_value,b.objective_value)else{return false};
    if !targets_match(&a.targets,&b.targets){return false}
    ac<=bc&&a.weighted_absolute_change<=b.weighted_absolute_change&&a.pass_fraction_bounds[0]>=b.pass_fraction_bounds[0]&&a.unknown_fraction<=b.unknown_fraction&&
        a.targets.iter().zip(&b.targets).all(|(x,y)|x.pass_fraction_bounds[0]>=y.pass_fraction_bounds[0])&&
        (ac<bc||a.weighted_absolute_change<b.weighted_absolute_change||a.pass_fraction_bounds[0]>b.pass_fraction_bounds[0]||a.unknown_fraction<b.unknown_fraction||
            a.targets.iter().zip(&b.targets).any(|(x,y)|x.pass_fraction_bounds[0]>y.pass_fraction_bounds[0]))
}
fn candidate_request(s:&Sources<'_>,id:&str)->Result<Value,String>{
    let candidate=s.definitions.candidates.iter().find(|c|c.id==id).ok_or("unknown reviewed specification candidate")?;
    let limits:BTreeMap<_,_>=candidate.limits.iter().map(|l|(l.check_id.as_str(),l.base_mm)).collect();
    let mut req=s.route_request.clone();
    let checks=req["analysis"]["request"]["checks"].as_array_mut().ok_or("missing individual GD&T checks")?;
    if limits.len()!=checks.len()||limits.len()!=candidate.limits.len(){return Err("candidate limit inventory mismatch".into())}
    for c in checks{
        let id=c["id"].as_str().ok_or("missing check id")?;
        let v=*limits.get(id).ok_or("missing reviewed candidate limit")?;
        c["tolerance_mm"]=json!(v);
    }
    let _:routes::Request=serde_json::from_value(req.clone()).map_err(|e|e.to_string())?;
    Ok(req)
}
fn archive_source(dir:&Path,label:&str,report:&Report,expected:&Value)->Result<Value,String>{
    let request=report.inputs.get(3).ok_or("missing source input")?;
    if request.bytes>MAX_JSON{return Err("source request exceeds archive budget".into())}
    let request_path=dir.join(format!("{label}-request.json"));let report_path=dir.join(format!("{label}-report.json"));
    std::fs::copy(&request.path,&request_path).map_err(|e|e.to_string())?;
    let copied=stamp(&request_path)?;
    if copied.sha256!=request.sha256||copied.bytes!=request.bytes||read_json::<Value>(&request_path,MAX_JSON)?!=*expected{
        return Err("matrix source input changed while archiving".into())
    }
    write_json(&report_path,report)?;
    Ok(json!({"report_sha256":report_hash(report)?,"original_request":request,"archived_request":copied,"archived_report":stamp(&report_path)?}))
}
/// Explicit bounded batch; all candidate route calculations use the existing
/// route CLI. The original project attachments and reports are never replaced.
pub fn calculate(project:&Project,selection_path:&Path,parent:&Path)->Result<PathBuf,String>{
    let input=stamp(selection_path)?;let selected:Selection=read_json(selection_path,MAX_JSON)?;
    let s=sources(project)?;
    if selected.schema_version!=1||selected.document_key!=s.route.document_key||selected.route_report_sha256!=report_hash(s.route)?||
        selected.specification_report_sha256!=report_hash(s.spec)?||stamp(selection_path)?!=input{
        return Err("matrix selection is stale or source report changed".into())
    }
    let ids:BTreeSet<_>=selected.candidate_ids.iter().collect();
    if !(1..=MAX_CANDIDATES).contains(&ids.len())||ids.len()!=selected.candidate_ids.len()||
        ids.iter().any(|id|!s.definitions.candidates.iter().any(|c|&c.id==*id)){
        return Err("select 1–8 distinct previously evaluated specification candidates; baseline is always included".into())
    }
    let spec:SpecReport=serde_json::from_value(s.spec.payload.clone()).map_err(|e|e.to_string())?;
    let base:RouteReport=serde_json::from_value(s.route.payload.clone()).map_err(|e|e.to_string())?;
    if spec.baseline.id!="baseline"||spec.options.len()!=s.definitions.candidates.len(){return Err("specification result inventory mismatch".into())}
    let dir=parent.join(format!("gdt-matrix-{}",super::nonce()));
    std::fs::create_dir(&dir).map_err(|e|e.to_string())?;
    let route_source=archive_source(&dir,"baseline-route",s.route,&s.route_request)?;
    let specification_source=archive_source(&dir,"specification",s.spec,&s.spec_request)?;
    write_json(&dir.join("selection.json"),&selected)?;
    let mut matrix=rows(&base,&base,&spec.baseline)?;let mut evidence=Vec::new();
    for (i,id) in selected.candidate_ids.iter().enumerate(){
        let q=spec.options.iter().find(|q|&q.id==id).ok_or("selected candidate missing from evaluated report")?;
        if q.policy_status=="outside_reviewed_specification_bounds"{return Err("candidate outside reviewed specification bounds".into())}
        let req=candidate_request(&s,id)?;let path=dir.join(format!("candidate-{i:02}-request.json"));
        write_json(&path,&req)?;let expected=stamp(&path)?;
        let mut next=project.clone();next.jobs.insert(Job::ParametricGdtProcessOptions,vec![path.clone()]);next.casebook.active=None;
        let report=super::run(&next,Job::ParametricGdtProcessOptions)?;
        if report.inputs.get(3)!=Some(&expected)||report.inputs.get(..3)!=s.route.inputs.get(..3)||report.executable!=s.route.executable||
            read_json::<Value>(&path,MAX_JSON)?!=req||!next.report_is_current(&report)?{
            return Err("candidate request, geometry or executable changed".into())
        }
        let result:RouteReport=serde_json::from_value(report.payload.clone()).map_err(|e|e.to_string())?;
        matrix.extend(rows(&base,&result,q)?);
        let report_path=dir.join(format!("candidate-{i:02}-report.json"));write_json(&report_path,&report)?;
        evidence.push(json!({"specification_id":id,"request":expected,"report":stamp(&report_path)?,"report_sha256":report_hash(&report)?}));
    }
    let frontier:Vec<_>=matrix.iter().map(|r|r.eligible_for_frontier&&!matrix.iter().any(|other|other.eligible_for_frontier&&dominates(other,r))).collect();
    for (r,on) in matrix.iter_mut().zip(frontier){r.nondominated_among_eligible=on;}
    if stamp(selection_path)?!=input||!project.report_is_current(s.route)?||!project.report_is_current(s.spec)?{
        return Err("matrix sources changed during batch; no completed summary written".into())
    }
    let out=dir.join("matrix.json");
    write_json(&out,&json!({"schema_version":1,"document_key":selected.document_key,"selection_input":input,
        "route_source":route_source,"specification_source":specification_source,"candidate_evidence":evidence,
        "cost_unit":base.cost_unit,"lot_size":base.lot_size,"objective":base.objective,"baseline_route_id":base.baseline_route_id,
        "rows":matrix,"engineering_approval":false,
        "basis":"Fixed supplied observed records and original route costs; only individual base-zone limits change. Frontier minimizes original route objective and weighted absolute specification change, maximizes conservative joint/target finite pass bounds and minimizes unresolved fraction. Only within-bound route-qualified rows participate; pooled specification status is separately reported, not a route threshold. Paired outcomes are within same route only. Specification change cost is a preference weight, not a monetary cost; no manufacturing improvement, causal effect, population yield or engineering release."}))?;
    Ok(out)
}

#[derive(Debug)]
pub struct Review{pub path:PathBuf,pub document_key:String,pub archive_matches_active_geometry:bool,pub summary:Value,pub diagnostics:Vec<Value>}
fn verified_file(dir:&Path,name:&str,expected:&Value)->Result<Stamp,String>{
    let saved:Stamp=serde_json::from_value(expected.clone()).map_err(|e|e.to_string())?;
    let actual=stamp(&dir.join(name))?;
    if actual.sha256!=saved.sha256||actual.bytes!=saved.bytes{return Err(format!("matrix archive digest mismatch: {name}"))}
    Ok(actual)
}
fn stable_read<T:serde::de::DeserializeOwned>(file:&Stamp)->Result<T,String>{
    let v=read_json(&file.path,MAX_JSON)?;
    if stamp(&file.path)?!=*file{return Err("matrix archive changed while reading".into())}
    Ok(v)
}
fn read_source(dir:&Path,label:&str,manifest:&Value,job:Job)->Result<(Report,Value),String>{
    let rp=verified_file(dir,&format!("{label}-report.json"),&manifest["archived_report"])?;
    let rq=verified_file(dir,&format!("{label}-request.json"),&manifest["archived_request"])?;
    let report:Report=stable_read(&rp)?;let request:Value=stable_read(&rq)?;
    let original:Stamp=serde_json::from_value(manifest["original_request"].clone()).map_err(|e|e.to_string())?;
    if report.job!=job||manifest["report_sha256"].as_str()!=Some(report_hash(&report)?.as_str())||
        report.inputs.get(3)!=Some(&original)||rq.sha256!=original.sha256||rq.bytes!=original.bytes{
        return Err("archived matrix source report/request identity mismatch".into())
    }
    Ok((report,request))
}
/// Offline archive review: rebuild the decision rows from stored CLI results
/// and check content hashes. No numerical solving, no signatures, no approval.
pub fn review(project:&Project,path:&Path)->Result<Review,String>{
    let file=stamp(path)?;let summary:Value=stable_read(&file)?;
    if summary["schema_version"].as_u64()!=Some(1)||summary["engineering_approval"].as_bool()!=Some(false){
        return Err("unsupported or invalid matrix archive".into())
    }
    let dir=file.path.parent().ok_or("missing matrix archive parent")?;
    let (route,route_request)=read_source(dir,"baseline-route",&summary["route_source"],Job::ParametricGdtProcessOptions)?;
    let (spec,spec_request)=read_source(dir,"specification",&summary["specification_source"],Job::ParametricGdtSpecOptions)?;
    let typed:routes::Request=serde_json::from_value(route_request.clone()).map_err(|e|e.to_string())?;
    if !matches!(typed.analysis,routes::Analysis::Individual{..})||route_request["analysis"]["request"]!=spec_request["analysis"]||
        route.document_key!=spec.document_key||route.executable!=spec.executable||route.inputs.get(..3)!=spec.inputs.get(..3)||
        summary["document_key"].as_str()!=Some(route.document_key.as_str()){
        return Err("matrix archive source models do not match".into())
    }
    let definitions:specs::Request=serde_json::from_value(spec_request.clone()).map_err(|e|e.to_string())?;
    let sources=Sources{route:&route,spec:&spec,route_request,spec_request,definitions};
    let selected:Selection=read_json(&dir.join("selection.json"),MAX_JSON)?;
    if selected.schema_version!=1||selected.document_key!=route.document_key||selected.route_report_sha256!=report_hash(&route)?||
        selected.specification_report_sha256!=report_hash(&spec)?||!(1..=MAX_CANDIDATES).contains(&selected.candidate_ids.len())||
        selected.candidate_ids.iter().collect::<BTreeSet<_>>().len()!=selected.candidate_ids.len(){
        return Err("invalid archived matrix selection".into())
    }
    let options:SpecReport=serde_json::from_value(spec.payload.clone()).map_err(|e|e.to_string())?;
    let baseline:RouteReport=serde_json::from_value(route.payload.clone()).map_err(|e|e.to_string())?;
    let evidence=summary["candidate_evidence"].as_array().ok_or("missing candidate evidence")?;
    if evidence.len()!=selected.candidate_ids.len(){return Err("matrix candidate archive inventory mismatch".into())}
    let mut result=rows(&baseline,&baseline,&options.baseline)?;
    for (i,(e,id)) in evidence.iter().zip(&selected.candidate_ids).enumerate(){
        if e["specification_id"].as_str()!=Some(id.as_str()){return Err("matrix candidate archive order mismatch".into())}
        let rq=verified_file(dir,&format!("candidate-{i:02}-request.json"),&e["request"])?;
        let rp=verified_file(dir,&format!("candidate-{i:02}-report.json"),&e["report"])?;
        let request:Value=stable_read(&rq)?;let report:Report=stable_read(&rp)?;
        let old:Stamp=serde_json::from_value(e["request"].clone()).map_err(|e|e.to_string())?;
        if request!=candidate_request(&sources,id)?||report.job!=Job::ParametricGdtProcessOptions||
            report.document_key!=route.document_key||report.inputs.get(..3)!=route.inputs.get(..3)||report.executable!=route.executable||
            report.inputs.get(3)!=Some(&old)||e["report_sha256"].as_str()!=Some(report_hash(&report)?.as_str()){
            return Err("matrix candidate archive does not match fixed model and original calculation".into())
        }
        let q=options.options.iter().find(|q|&q.id==id).ok_or("archived specification candidate missing")?;
        let v:RouteReport=serde_json::from_value(report.payload).map_err(|e|e.to_string())?;
        result.extend(rows(&baseline,&v,q)?);
    }
    let frontier:Vec<_>=result.iter().map(|r|r.eligible_for_frontier&&!result.iter().any(|other|other.eligible_for_frontier&&dominates(other,r))).collect();
    for (r,on) in result.iter_mut().zip(frontier){r.nondominated_among_eligible=on;}
    // Explain original policy constraints using the reconstructed result;
    // this does not alter the stored frontier or invent a tolerance proposal.
    let diagnostics=result.iter().map(|r|{
        let targets:Vec<_>=r.targets.iter().map(|t|json!({"kind":t.kind,"id":t.id,
            "pass_fraction_bounds":t.pass_fraction_bounds,"required_pass_fraction":t.required_pass_fraction,
            "lower_bound_shortfall":t.required_pass_fraction.map(|p|(p-t.pass_fraction_bounds[0]).max(0.0)),"faces":t.faces})).collect();
        json!({"specification_id":r.specification_id,"route_id":r.route_id,
            "nominal_dimensional_failure":!baseline.nominal_dimensional_within_limits,
            "required_joint_lower_bound":baseline.minimum_joint_pass_fraction,
            "joint_lower_bound_shortfall":(baseline.minimum_joint_pass_fraction-r.pass_fraction_bounds[0]).max(0.0),
            "allowed_unknown_fraction":baseline.maximum_unknown_fraction,
            "unknown_fraction_excess":(r.unknown_fraction-baseline.maximum_unknown_fraction).max(0.0),
            "objective_unavailable":r.objective_value.is_none(),"within_reviewed_specification_bounds":r.within_reviewed_specification_bounds,
            "pooled_specification_policy_status":r.pooled_specification_policy_status,"targets":targets})
    }).collect();
    if summary["rows"]!=serde_json::to_value(result).map_err(|e|e.to_string())?||
        summary["cost_unit"].as_str()!=Some(baseline.cost_unit.as_str())||summary["lot_size"].as_u64()!=Some(baseline.lot_size as u64)||
        summary["objective"]!=baseline.objective||summary["baseline_route_id"].as_str()!=Some(baseline.baseline_route_id.as_str())||
        stamp(path)?!=file{
        return Err("matrix summary does not agree with archived calculation evidence".into())
    }
    let archive_matches_active_geometry=project.document_key.as_ref()==Some(&route.document_key)&&route.inputs.get(..3)==Some(project.geometry_stamps.as_slice())&&
        project.geometry.paths().into_iter().map(stamp).collect::<Result<Vec<_>,_>>().is_ok_and(|v|v==project.geometry_stamps);
    Ok(Review{path:file.path,document_key:route.document_key,archive_matches_active_geometry,summary,diagnostics})
}
