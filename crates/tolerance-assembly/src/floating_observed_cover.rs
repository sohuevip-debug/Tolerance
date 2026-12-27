//! Reuse a freshly computed adaptive proof cover to classify external
//! correlated joint manufacturing records without individual solve per row.
//! No capability inference, invented observations, or actual yield claim.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::exchange::ValidatedScene;
use crate::{floating_envelope as floating,floating_case_qualification as qual,floating_adaptive_projection as adaptive,
    floating_joint_projection as joint,contact::TrimInput,fit::CylinderTrimInput};
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(rename_all="snake_case")]
pub enum SourceKind{MeasuredJointRecords,ExternalSimulationJointRecords}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Record{
    pub id:String,pub multiplicity:u64,pub values:Vec<Option<f64>>,pub evidence:String,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Route{
    pub id:String,pub source_kind:SourceKind,pub source:String,pub records:Vec<Record>,
    pub unrepresented_units:u64,pub unrepresented_evidence:Option<String>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Observations{
    pub reviewer:String,pub source:String,pub variable_order:Vec<String>,pub variable_units:Vec<String>,
    pub comparability_evidence:String,pub routes:Vec<Route>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub scenario:floating::Scenario,pub qualification:qual::CaseSet,pub adaptive_projection:adaptive::Policy,pub observations:Observations,
}
#[derive(Debug,Serialize)]
pub struct RecordResult{
    pub id:String,pub multiplicity:u64,pub status:&'static str,pub supporting_node_ids:Vec<usize>,pub anchor_witness_used:bool,pub evidence:String,
    pub outside_model_variable_ids:Vec<String>,pub changed_unselected_variable_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct PairAssociation{
    pub variable_ids:[String;2],pub descriptive_weighted_pearson:Option<f64>,
}
#[derive(Debug,Serialize)]
pub struct RouteResult{
    pub id:String,pub source_kind:SourceKind,pub source:String,pub records:Vec<RecordResult>,pub total_units:u64,
    pub model_witnessed_units:u64,pub model_excluded_units:u64,pub unknown_units:u64,pub unrepresented_units:u64,
    pub unrepresented_evidence:Option<String>,pub finite_weight_fraction_bounds:[f64;2],
    pub complete_record_weight_for_association:u64,pub descriptive_associations:Vec<PairAssociation>,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:String,pub source:String,pub comparability_evidence:String,pub basis:&'static str,
    pub variable_order:Vec<String>,pub variable_units:Vec<String>,pub routes:Vec<RouteResult>,
    pub analysis:floating::Report<'a>,pub requires_engineering_confirmation:bool,
}
const GOOD:&str="numerical_configuration_proven_by_cover";
const BAD:&str="numerical_configuration_excluded_by_cover";
fn add_count(a:u64,b:u64)->Result<u64,String>{
    a.checked_add(b).filter(|&x|x<=1_000_000_000_000).ok_or("external record count budget exceeded".into())
}
fn associations(records:&[&Record],columns:&[usize],ids:&[String])->Result<(u64,Vec<PairAssociation>),String>{
    let complete:Vec<_>=records.iter().copied().filter(|r|r.values.iter().all(Option::is_some)).collect();
    let total=complete.iter().try_fold(0,|n,r|add_count(n,r.multiplicity))?;
    let mut out=Vec::new();
    for (a,&i) in columns.iter().enumerate(){for &j in &columns[a+1..]{
        let association=if total==0{None}else{
            let weights=|r:&Record|r.multiplicity as f64/total as f64;
            let mi=complete.iter().map(|r|weights(r)*r.values[i].unwrap_or(0.)).sum::<f64>();
            let mj=complete.iter().map(|r|weights(r)*r.values[j].unwrap_or(0.)).sum::<f64>();
            let(mut xx,mut yy,mut xy)=(0.0,0.0,0.0);
            for r in &complete{let x=r.values[i].unwrap_or(0.)-mi;let y=r.values[j].unwrap_or(0.)-mj;let w=weights(r);xx+=w*x*x;yy+=w*y*y;xy+=w*x*y;}
            if !xx.is_finite()||!yy.is_finite()||!xy.is_finite(){return Err("weighted association arithmetic overflow".into())}
            let constant_i=complete.first().is_some_and(|first|complete.iter().all(|r|r.values[i]==first.values[i]));
            let constant_j=complete.first().is_some_and(|first|complete.iter().all(|r|r.values[j]==first.values[j]));
            if constant_i||constant_j||xx<=0.0||yy<=0.0{None}else{let v=xy/(xx.sqrt()*yy.sqrt());v.is_finite().then(||v.clamp(-1.,1.))}
        };
        out.push(PairAssociation{variable_ids:[ids[i].clone(),ids[j].clone()],descriptive_weighted_pearson:association});
    }}
    Ok((total,out))
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&'a Request)->Result<Report<'a>,String>{
    let o=&r.observations;let vars=&r.scenario.variables;
    let ids:Vec<_>=vars.iter().map(|v|v.id.clone()).collect();let units:Vec<_>=vars.iter().map(|v|v.unit.clone()).collect();
    if o.reviewer.trim().is_empty()||o.source.trim().is_empty()||o.comparability_evidence.trim().is_empty()||
        o.variable_order!=ids||o.variable_units!=units||!(1..=8).contains(&o.routes.len())||
        o.routes.iter().map(|r|r.records.len()).sum::<usize>()>4096{
        return Err("external observation review requires exact variable order/units and bounded route inventory".into())
    }
    let mut route_ids=BTreeSet::new();let mut record_ids=BTreeSet::new();let mut total=0u64;
    for route in &o.routes{
        if route.id.trim().is_empty()||!route_ids.insert(route.id.as_str())||route.source.trim().is_empty()||
            (route.records.is_empty()&&route.unrepresented_units==0)||
            (route.unrepresented_units>0&&route.unrepresented_evidence.as_ref().is_none_or(|s|s.trim().is_empty())){
            return Err("invalid external route identity or missing unrepresented count evidence".into())
        }
        total=add_count(total,route.unrepresented_units)?;
        for record in &route.records{
            if record.id.trim().is_empty()||!record_ids.insert(record.id.as_str())||record.evidence.trim().is_empty()||
                record.multiplicity==0||record.values.len()!=vars.len()||
                record.values.iter().flatten().any(|x|!x.is_finite()||x.abs()>1e12){
                return Err("invalid external joint record or duplicate ID".into())
            }
            total=add_count(total,record.multiplicity)?;
        }
    }
    let analysis=floating::evaluate_with_adaptive_projection(scene,planes,cylinders,&r.scenario,&r.qualification,&r.adaptive_projection)?;
    let cover=analysis.adaptive_projection.as_ref().ok_or("missing fresh adaptive proof cover")?;
    let q=analysis.case_qualification.as_ref().ok_or("missing cover qualification")?;
    let base=q.cases.first().ok_or("missing cover anchor")?;
    let columns:Vec<_>=cover.axes.iter().map(|a|ids.iter().position(|id|id==&a.variable_id).ok_or("unknown cover axis")).collect::<Result<_,_>>()?;
    let selected:BTreeSet<_>=columns.iter().copied().collect();let mut routes=Vec::new();
    for route in &o.routes{
        let(mut witnessed,mut excluded,mut unknown)=(0u64,0u64,route.unrepresented_units);
        let mut results=Vec::new();
        for row in &route.records{
            let mut outside=Vec::new();let mut changed=Vec::new();
            for (i,x) in row.values.iter().enumerate(){if let Some(x)=x{
                if *x<vars[i].lower||*x>vars[i].upper{outside.push(ids[i].clone());}
                if !selected.contains(&i)&&*x!=cover.anchor_values[i]{changed.push(ids[i].clone());}
            }}
            let mut support=Vec::new();let mut anchor_used=false;
            let status=if row.values.iter().any(Option::is_none){"incomplete_joint_record"}
                else if !outside.is_empty(){"outside_reviewed_model_domain"}
                else if !changed.is_empty(){"unselected_offsets_differ_from_cover_anchor"}
                else{
                    let point:Vec<_>=columns.iter().map(|&i|row.values[i].unwrap_or(0.)).collect();
                    if !joint::within(&point,&cover.root_intervals){"outside_reviewed_cover_box"}
                    else{
                        // Use every matching leaf (closed boundaries can
                        // overlap); witnesses on ancestor nodes remain valid.
                        let mut good=false;let mut bad=false;
                        for n in &cover.nodes{
                            let exact=n.joint_witness.as_ref().is_some_and(|w|w==&point);
                            let member=joint::within(&point,&n.intervals);
                            if exact||(member&&n.status=="sufficient_fixed_adjustable"){good=true;support.push(n.id);}
                            if member&&n.status=="proven_empty"{bad=true;support.push(n.id);}
                        }
                        if base.witness.is_some()&&columns.iter().zip(&point).all(|(&i,&x)|base.values[i]==x){good=true;anchor_used=true;}
                        if good&&bad{return Err("external record hits contradictory cover proof".into())}
                        if good{GOOD}else if bad{BAD}else{"conditional_cover_unresolved"}
                    }
                };
            match status{GOOD=>witnessed=add_count(witnessed,row.multiplicity)?,BAD=>excluded=add_count(excluded,row.multiplicity)?,_=>unknown=add_count(unknown,row.multiplicity)?}
            results.push(RecordResult{id:row.id.clone(),multiplicity:row.multiplicity,status,supporting_node_ids:support,anchor_witness_used:anchor_used,evidence:row.evidence.clone(),
                outside_model_variable_ids:outside,changed_unselected_variable_ids:changed});
        }
        let n=add_count(add_count(witnessed,excluded)?,unknown)?;
        let references:Vec<_>=route.records.iter().collect();
        let (complete,association)=associations(&references,&columns,&ids)?;
        routes.push(RouteResult{id:route.id.clone(),source_kind:route.source_kind,source:route.source.clone(),records:results,total_units:n,
            model_witnessed_units:witnessed,model_excluded_units:excluded,unknown_units:unknown,unrepresented_units:route.unrepresented_units,
            unrepresented_evidence:route.unrepresented_evidence.clone(),finite_weight_fraction_bounds:[witnessed as f64/n as f64,(witnessed+unknown) as f64/n as f64],
            complete_record_weight_for_association:complete,descriptive_associations:association});
    }
    Ok(Report{document_key:scene.document_key.clone(),reviewer:o.reviewer.clone(),source:o.source.clone(),comparability_evidence:o.comparability_evidence.clone(),
        basis:"Externally supplied measured or simulated joint records with integer frequency weights, exact native units and original variable order. Reuse fresh adaptive numerical proof cover only when every unselected manufacturing offset equals the fixed anchor, selected point lies within root, and record is complete and in reviewed model. Unknown includes missing, outside, changed unselected offsets and unrepresented units. Weighted finite existence bounds count supplied units, not population yield or quality. Pearson is descriptive across complete joint rows (including out-of-cover rows), not inferred independence, distribution, causality or process capability. No resampling, imputation, physical guarantee or release.",
        variable_order:ids,variable_units:units,routes,analysis,requires_engineering_confirmation:true})
}
