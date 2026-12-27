//! Translate independently reviewed axial cases into a *proposed* shared
//! scenario. The canonical identity is owned by the existing solver.
use crate::{Job,Project,Stamp,casebook,read_json,stamp,MAX_JSON};
use serde_json::{Value,json};
use std::{collections::{BTreeMap,BTreeSet},path::PathBuf};
use tolerance_assembly::{proposal::Target,shared_stackup::{self,Identity},approval::Approval};
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Source{
    pub directory:PathBuf,pub inputs:Vec<Stamp>,pub executable:Stamp,pub manifest:Stamp,pub result:Stamp,
}
#[derive(Clone,Debug)]
pub struct Use{
    pub target_id:String,pub edge_index:usize,pub sign:f64,pub nominal_mm:f64,pub bounds_mm:[f64;2],
    pub origin:Value,pub kind:String,
}
#[derive(Clone,Debug)]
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
