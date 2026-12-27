//! Translate independently reviewed axial cases into a *proposed* shared
//! scenario. The canonical identity is owned by the existing solver.
use crate::{Job,Project,Stamp,casebook,read_json,stamp,MAX_JSON};
use serde::Serialize;
use serde_json::{Value,json};
use std::{collections::{BTreeMap,BTreeSet},path::{Path,PathBuf},fs};
use tolerance_assembly::{proposal::Target,shared_stackup::{self,Identity},approval::Approval};
#[derive(Clone,Debug,PartialEq,Eq,Serialize)]
pub struct Source{
    pub directory:PathBuf,pub inputs:Vec<Stamp>,pub executable:Stamp,pub manifest:Stamp,pub result:Stamp,
}
#[derive(Clone,Debug,Serialize)]
pub struct Use{
    pub target_id:String,pub edge_index:usize,pub sign:f64,pub nominal_mm:f64,pub bounds_mm:[f64;2],
    pub origin:Value,pub kind:String,
}
#[derive(Clone,Debug,Serialize)]
pub struct Variable{
    pub id:String,pub identity:Identity,pub direction:[f64;3],pub occurrences:Vec<Use>,pub conflict:bool,
}
#[derive(Clone,Debug)]
pub struct Draft{
    pub sources:Vec<Source>,pub catalog:Stamp,pub context:Stamp,
    pub scenario:Value,pub variables:Vec<Variable>,pub target_labels:Vec<(String,String)>,
    pub conflicts:Vec<String>,
}
pub fn prepare(project:&Project,selected:&[PathBuf])->Result<Draft,String>{
    if selected.len()<2||selected.len()>64||selected.iter().collect::<BTreeSet<_>>().len()!=selected.len(){
        return Err("select 2–64 distinct reviewed axial cases".into())
    }
    let key=project.document_key.as_ref().ok_or("load geometry")?;
    let mut catalog:Option<Stamp>=None;let mut context:Option<Stamp>=None;
    let mut sources=Vec::new();let mut targets=Vec::new();let mut target_labels=Vec::new();
    let mut variables=Vec::<Variable>::new();let mut by_identity=BTreeMap::<Identity,usize>::new();let mut conflicts=Vec::new();
    let mut total_edges=0usize;
    for (i,id) in selected.iter().enumerate(){
        let a=casebook::activate(project,id)?;
        let c=a.case;
        if c.job!=Job::ApprovedAxial{return Err("shared axial route excludes radial cases; use a reviewed joint fit scenario".into())}
        let r=a.report.ok_or_else(||a.notice.unwrap_or_else(||"calculate each reviewed axial case first".into()))?;
        if r.job!=Job::ApprovedAxial||r.document_key!=*key{return Err("invalid axial case result".into())}
        if c.inputs.len()!=7{return Err("axial case attachment schema mismatch".into())}
        let cat=&c.inputs[4];let ctx=&c.inputs[5];
        if catalog.as_ref().is_some_and(|x|x!=cat)||context.as_ref().is_some_and(|x|x!=ctx){
            return Err("selected cases require identical stamped axial catalog and process context".into())
        }
        catalog=Some(cat.clone());context=Some(ctx.clone());
        let target_value:Value=read_json(&c.inputs[3].path,MAX_JSON)?;
        let approval_value:Value=read_json(&c.inputs[6].path,MAX_JSON)?;
        if stamp(&c.inputs[3].path)?!=c.inputs[3]||stamp(&c.inputs[6].path)?!=c.inputs[6]{return Err("case changed while reading reviewed inputs".into())}
        let target:Target=serde_json::from_value(target_value.clone()).map_err(|e|e.to_string())?;
        let approved:Approval=serde_json::from_value(approval_value.clone()).map_err(|e|e.to_string())?;
        let traces=r.payload["edges"].as_array().ok_or("missing exact axial result trace")?;
        if approved.document_key!=*key||approved.direction!=target.direction||approved.edges.len()!=traces.len(){return Err("case approval and trace mismatch".into())}
        total_edges=total_edges.checked_add(traces.len()).ok_or("edge count overflow")?;
        if total_edges>4096{return Err("shared review edge budget exceeded".into())}
        let target_id=format!("target-{:02}",i+1);let mut variable_ids=Vec::new();
        for (j,(edge,trace)) in approved.edges.iter().zip(traces).enumerate(){
            let origin=serde_json::to_value(&edge.origin).map_err(|e|e.to_string())?;
            let from=serde_json::to_value(&edge.from).map_err(|e|e.to_string())?;
            let to=serde_json::to_value(&edge.to).map_err(|e|e.to_string())?;
            if !edge.confirmed||trace["from"]!=from||trace["to"]!=to||trace["origin"]!=origin||
                trace["nominal_mm"].as_f64()!=Some(edge.nominal_mm)||
                trace["lower_deviation_mm"].as_f64()!=Some(edge.lower_deviation_mm)||
                trace["upper_deviation_mm"].as_f64()!=Some(edge.upper_deviation_mm){
                return Err("archived axial trace disagrees with reviewed inputs".into())
            }
            let kind=trace["kind"].as_str().ok_or("missing exact edge kind")?.to_owned();
            let (identity,direction,sign)=shared_stackup::canonical(&edge.from,&edge.to,target.direction)?;
            let bounds=if sign>0.{[edge.lower_deviation_mm,edge.upper_deviation_mm]}else{[-edge.upper_deviation_mm,-edge.lower_deviation_mm]};
            if !bounds.iter().all(|x|x.is_finite())||bounds[0]>bounds[1]||!edge.nominal_mm.is_finite(){return Err("invalid reviewed interval".into())}
            let occurrence=Use{target_id:target_id.clone(),edge_index:j,sign,nominal_mm:sign*edge.nominal_mm,bounds_mm:bounds,origin,kind};
            let col=if let Some(&col)=by_identity.get(&identity){
                let v=&mut variables[col];let first=&v.occurrences[0];
                if first.bounds_mm!=occurrence.bounds_mm||first.origin!=occurrence.origin||first.kind!=occurrence.kind||first.nominal_mm!=occurrence.nominal_mm{
                    v.conflict=true;
                    conflicts.push(format!("{}: {} edge {} differs in signed interval, nominal, kind or evidence",v.id,target_id,j+1));
                }
                v.occurrences.push(occurrence);col
            }else{
                if variables.len()>=128{return Err("shared variable budget exceeded".into())}
                let col=variables.len();by_identity.insert(identity.clone(),col);
                variables.push(Variable{id:format!("v-{:03}",col+1),identity,direction,occurrences:vec![occurrence],conflict:false});col
            };
            variable_ids.push(variables[col].id.clone());
        }
        targets.push(json!({"id":target_id,"target":target_value,"approval":approval_value,"variable_ids":variable_ids}));
        target_labels.push((target_id,c.label));
        sources.push(Source{directory:c.directory,inputs:c.inputs,executable:c.executable,manifest:c.source,result:c.result.ok_or("missing case report stamp")?});
    }
    Ok(Draft{sources,catalog:catalog.ok_or("missing catalog")?,context:context.ok_or("missing context")?,
        scenario:json!({"document_key":key,"reviewer":"","sharing_source":"","targets":targets}),
        variables,target_labels,conflicts})
}

impl Draft{
    pub fn has_shared_identity(&self)->bool{
        self.variables.iter().any(|v|v.occurrences.iter().map(|u|&u.target_id).collect::<BTreeSet<_>>().len()>1)
    }
}
#[derive(Clone,Debug)]
pub struct Attachment{pub paths:Vec<PathBuf>,pub directory:PathBuf}
/// Promotion is explicit and source-locked; no reconciliation of conflicting
/// reviewed deviations, no guessed correlations, and no solver execution.
pub fn attach(project:&Project,draft:&Draft,reviewer:&str,sharing_source:&str,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed||reviewer.trim().is_empty()||sharing_source.trim().is_empty(){return Err("explicit sharing reviewer, engineering source and confirmation required".into())}
    if !draft.conflicts.is_empty(){return Err("conflicting shared variable evidence; revise independent reviewed cases".into())}
    if !draft.has_shared_identity(){return Err("no shared axial identity across selected targets".into())}
    let ids=draft.sources.iter().map(|s|s.directory.clone()).collect::<Vec<_>>();
    let current=prepare(project,&ids)?;
    if current.sources!=draft.sources||current.scenario!=draft.scenario||current.catalog!=draft.catalog||current.context!=draft.context||
        !current.conflicts.is_empty()||!current.has_shared_identity(){
        return Err("source cases changed; recreate shared review".into())
    }
    let mut scenario=current.scenario.clone();
    scenario["reviewer"]=json!(reviewer.trim());scenario["sharing_source"]=json!(sharing_source.trim());
    let _:shared_stackup::Scenario=serde_json::from_value(scenario.clone()).map_err(|e|e.to_string())?;
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;
        let path=root.join("shared-scenario.json");
        crate::write_json(&path,&scenario)?;
        let scenario_stamp=stamp(&path)?;
        crate::write_json(&root.join("shared-source.json"),&json!({
            "schema_version":1,"status":"reviewed_sharing_request_not_calculated",
            "document_key":scenario["document_key"],"reviewer":reviewer.trim(),"sharing_source":sharing_source.trim(),
            "source_cases":current.sources,"target_labels":current.target_labels,"variables":current.variables,
            "scenario":scenario_stamp,"catalog":current.catalog,"context":current.context
        }))?;
        // Verify each source case again after creating the request. The
        // existing solver will independently recompute paths and identities.
        let again=prepare(project,&ids)?;
        if again.sources!=draft.sources||again.scenario!=draft.scenario||stamp(&path)?!=scenario_stamp{
            return Err("shared review source changed during export".into())
        }
        Ok(Attachment{paths:vec![current.catalog.path.clone(),current.context.path.clone(),path],directory:root})
    })();
    if result.is_err(){for name in ["shared-scenario.json","shared-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}

#[derive(Clone,Debug)]
pub struct PolicyRow{
    pub id:String,pub unit:String,pub current_bounds:[f64;2],pub source:String,
    pub min_half_width:String,pub max_half_width:String,pub cost_coefficient:String,
}
#[derive(Clone,Debug)]
pub struct PolicyDraft{
    pub report_sha256:String,pub inputs:Vec<Stamp>,pub executable:Stamp,
    pub cost_model_source:String,pub rows:Vec<PolicyRow>,
}
fn current_shared(project:&Project)->Result<&crate::Report,String>{
    let r=project.report.iter().chain(project.report_history.iter()).find(|r|r.job==Job::Shared).ok_or("run shared axial calculation first")?;
    if !project.report_is_current(r)?{return Err("shared calculation inputs changed".into())}
    Ok(r)
}
/// Allocation variables come from the actual shared result in its solver
/// order, not the UI's proposed groups. All manufacturing/cost fields start blank.
pub fn prepare_policy(project:&Project)->Result<PolicyDraft,String>{
    let r=current_shared(project)?;
    let vars=r.payload["variables"].as_array().filter(|a|!a.is_empty()&&a.len()<=128).ok_or("missing shared variable list")?;
    let mut ids=BTreeSet::new();let mut rows=Vec::new();
    for v in vars{
        let id=v["id"].as_str().filter(|s|!s.is_empty()).ok_or("missing variable ID")?;
        if !ids.insert(id){return Err("duplicate variable ID".into())}
        let lo=v["lower_mm"].as_f64().filter(|x|x.is_finite()).ok_or("missing lower deviation")?;
        let hi=v["upper_mm"].as_f64().filter(|x|x.is_finite()).ok_or("missing upper deviation")?;
        if lo>hi{return Err("invalid shared variable bounds".into())}
        rows.push(PolicyRow{id:id.into(),unit:"mm".into(),current_bounds:[lo,hi],source:String::new(),
            min_half_width:String::new(),max_half_width:String::new(),cost_coefficient:String::new()});
    }
    Ok(PolicyDraft{report_sha256:crate::report_hash(r)?,inputs:r.inputs.clone(),executable:r.executable.clone(),cost_model_source:String::new(),rows})
}
pub fn policy_value(d:&PolicyDraft)->Result<Value,String>{
    if d.cost_model_source.trim().is_empty(){return Err("enter a documented cost model source".into())}
    if d.rows.is_empty()||d.rows.len()>128{return Err("invalid allocation row count".into())}
    let mut rows=Vec::new();
    for v in &d.rows{
        let number=|s:&str|s.trim().parse::<f64>().ok().filter(|x|x.is_finite()&&*x>0.);
        let min=number(&v.min_half_width).ok_or_else(||format!("{}: enter positive minimum half-width",v.id))?;
        let max=number(&v.max_half_width).ok_or_else(||format!("{}: enter positive maximum half-width",v.id))?;
        let cost=number(&v.cost_coefficient).ok_or_else(||format!("{}: enter positive cost coefficient",v.id))?;
        if min>max||v.source.trim().is_empty()||v.unit.trim().is_empty(){return Err(format!("{}: ordered widths and source required",v.id))}
        rows.push(json!({"id":v.id,"unit":v.unit,"source":v.source.trim(),"min_half_width":min,"max_half_width":max,"cost_coefficient":cost}));
    }
    Ok(json!({"cost_model_source":d.cost_model_source.trim(),"variables":rows}))
}
pub fn attach_policy(project:&Project,draft:&PolicyDraft,confirmed:bool,dir:&Path)->Result<Attachment,String>{
    if !confirmed{return Err("explicit cost and symmetric tolerance assumption confirmation required".into())}
    let policy=policy_value(draft)?;
    let original=prepare_policy(project)?;
    if original.report_sha256!=draft.report_sha256||original.inputs!=draft.inputs||original.executable!=draft.executable||
        original.rows.len()!=draft.rows.len()||original.rows.iter().zip(&draft.rows).any(|(a,b)|a.id!=b.id||a.unit!=b.unit||a.current_bounds!=b.current_bounds){
        return Err("shared calculation changed; rebuild allocation policy".into())
    }
    if original.inputs.len()!=6{return Err("shared calculation input schema mismatch".into())}
    fs::create_dir(dir).map_err(|e|e.to_string())?;
    let result=(||{
        let root=fs::canonicalize(dir).map_err(|e|e.to_string())?;let path=root.join("allocation-policy.json");
        crate::write_json(&path,&policy)?;
        let policy_stamp=stamp(&path)?;
        crate::write_json(&root.join("allocation-source.json"),&json!({
            "status":"reviewed_symmetric_allocation_request_not_calculated",
            "source_report_sha256":original.report_sha256,"source_inputs":original.inputs,"source_executable":original.executable,
            "policy":policy_stamp
        }))?;
        let again=prepare_policy(project)?;
        if again.report_sha256!=original.report_sha256||again.inputs!=original.inputs||again.executable!=original.executable||stamp(&path)?!=policy_stamp{
            return Err("shared calculation changed during policy export".into())
        }
        let mut paths=original.inputs.iter().skip(3).map(|s|s.path.clone()).collect::<Vec<_>>();
        paths.push(path);
        Ok(Attachment{paths,directory:root})
    })();
    if result.is_err(){for name in ["allocation-policy.json","allocation-source.json"]{let _=fs::remove_file(dir.join(name));}let _=fs::remove_dir(dir);}
    result
}

/// Descriptive interval-span contributions computed from existing solver rows.
/// These are not variance contributions, process correlations or new results.
#[derive(Clone,Debug,Serialize)]
pub struct Contribution{
    pub variable_id:String,pub coefficient:f64,pub signed_interval_mm:[f64;2],pub span_mm:f64,pub span_share:Option<f64>,
}
#[derive(Clone,Debug,Serialize)]
pub struct TargetContribution{pub target_id:String,pub total_span_mm:f64,pub variables:Vec<Contribution>}
pub fn contributions(data:&Value)->Result<Vec<TargetContribution>,String>{
    let vars=data["variables"].as_array().filter(|a|a.len()<=128).ok_or("missing shared variables")?;
    let outputs=data["outputs"].as_array().filter(|a|a.len()<=64).ok_or("missing shared targets")?;
    let matrix=data["jacobian_mm_per_mm"].as_array().filter(|a|a.len()==outputs.len()).ok_or("missing shared Jacobian rows")?;
    let mut results=Vec::new();
    for (o,row) in outputs.iter().zip(matrix){
        let id=o["id"].as_str().ok_or("missing target ID")?;
        let coeff=row.as_array().filter(|a|a.len()==vars.len()).ok_or("invalid shared Jacobian width")?;
        let mut variables=Vec::new();let mut total=0.;
        for (v,c) in vars.iter().zip(coeff){
            let variable_id=v["id"].as_str().ok_or("missing variable ID")?;
            let coeff=c.as_f64().filter(|x|x.is_finite()).ok_or("invalid coefficient")?;
            let lo=v["lower_mm"].as_f64().filter(|x|x.is_finite()).ok_or("invalid lower deviation")?;
            let hi=v["upper_mm"].as_f64().filter(|x|x.is_finite()).ok_or("invalid upper deviation")?;
            if lo>hi{return Err("invalid shared interval".into())}
            let a=coeff*lo;let b=coeff*hi;let bounds=[a.min(b),a.max(b)];let span=bounds[1]-bounds[0];
            if !span.is_finite()||!bounds.iter().all(|x|x.is_finite()){return Err("contribution arithmetic overflow".into())}
            total+=span;
            variables.push(Contribution{variable_id:variable_id.into(),coefficient:coeff,signed_interval_mm:bounds,span_mm:span,span_share:None});
        }
        if !total.is_finite(){return Err("contribution span overflow".into())}
        if total>0.{for v in &mut variables{v.span_share=Some(v.span_mm/total);}}
        variables.sort_by(|a,b|b.span_mm.total_cmp(&a.span_mm).then_with(||a.variable_id.cmp(&b.variable_id)));
        results.push(TargetContribution{target_id:id.into(),total_span_mm:total,variables});
    }
    Ok(results)
}
