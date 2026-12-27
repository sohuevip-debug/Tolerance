//! Shared axial dimension variables across independently reviewed B-Rep paths.
//! Same variable means identical occurrence-specific endpoints and exact normalized axis.
//! No process independence, Gaussian distribution or yield is inferred.
use crate::{approval::{self,Approval},catalog::{Catalog,Context},contact::TrimInput,proposal::Target,relations::norm};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::multi_allocation;
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub sharing_source:String,pub targets:Vec<ReviewedTarget>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReviewedTarget{
    pub id:String,pub target:Target,pub approval:Approval,
    /// One explicitly chosen physical variable ID per approved edge.
    pub variable_ids:Vec<String>,
}
#[derive(Clone,Debug,Serialize,PartialEq,Eq,PartialOrd,Ord)]
pub struct Identity{pub a:FaceKey,pub b:FaceKey,pub axis_bits:[u64;3]}
#[derive(Debug,Serialize)]
struct Variable{
    id:String,identity:Identity,direction:[f64;3],canonical_nominal_mm:f64,lower_mm:f64,upper_mm:f64,
    origin:Value,kind:String,
}
#[derive(Debug,Serialize)]
struct Output{
    id:String,nominal_mm:f64,acceptance_limits_mm:[f64;2],worst_min_mm:f64,worst_max_mm:f64,worst_case_pass:bool,
}
fn interval(n:f64,limits:[f64;2],coeff:&[f64],variables:&[Variable])->Result<(f64,f64,bool),String>{
    let(mut lo,mut hi)=(n,n);
    for (c,v) in coeff.iter().zip(variables){
        let a=c*v.lower_mm;let b=c*v.upper_mm;lo+=a.min(b);hi+=a.max(b);
    }
    if !lo.is_finite()||!hi.is_finite()||lo>hi{return Err("shared interval arithmetic overflow".into())}
    Ok((lo,hi,lo>=limits[0]&&hi<=limits[1]))
}
pub fn canonical(a:&FaceKey,b:&FaceKey,dir:[f64;3])->Result<(Identity,[f64;3],f64),String>{
    let n=norm(dir);
    if !n.is_finite()||n<1e-14||a==b{return Err("invalid physical variable direction".into())}
    let mut d=dir.map(|x|x/n);let mut sign=1.;
    if d.iter().find(|x|**x!=0.).is_some_and(|x|*x<0.){d=d.map(|x|-x);sign=-sign;}
    d=d.map(|x|if x==0.{0.}else{x});
    let (a,b)=if a<b{(a,b)}else{sign=-sign;(b,a)};
    Ok((Identity{a:a.clone(),b:b.clone(),axis_bits:d.map(f64::to_bits)},d,sign))
}
pub fn evaluate(scene:&ValidatedScene,trim:&TrimInput,rules:&Catalog,ctx:&Context,s:&Scenario,policy:Option<&multi_allocation::Policy>)->Result<Value,String>{
    if s.document_key!=scene.document_key||s.reviewer.trim().is_empty()||s.sharing_source.trim().is_empty()||s.targets.is_empty()||s.targets.len()>64{
        return Err("invalid shared scenario revision, reviewer, source or target count".into())
    }
    let mut variables=Vec::<Variable>::new();let mut by_id=BTreeMap::<String,usize>::new();
    let mut by_identity=BTreeMap::<Identity,String>::new();let mut rows=Vec::new();let mut outputs=Vec::new();let mut ids=BTreeSet::new();
    for t in &s.targets{
        if t.id.trim().is_empty()||!ids.insert(&t.id)||t.variable_ids.len()!=t.approval.edges.len(){
            return Err("invalid target ID or incomplete variable bindings".into())
        }
        let report=approval::evaluate(scene,trim,&t.target,rules,ctx,&t.approval)?;
        let mut row=BTreeMap::<usize,f64>::new();
        for (e,id) in report.edges.iter().zip(&t.variable_ids){
            if id.trim().is_empty(){return Err("empty physical variable ID".into())}
            let (identity,dir,sign)=canonical(&e.from,&e.to,t.target.direction)?;
            let nominal=sign*e.nominal_mm;
            let (lower,upper)=if sign>0.{(e.lower_deviation_mm,e.upper_deviation_mm)}else{(-e.upper_deviation_mm,-e.lower_deviation_mm)};
            let origin=serde_json::to_value(&e.origin).map_err(|e|e.to_string())?;
            let col=if let Some(&col)=by_id.get(id){
                let v=&variables[col];
                if v.identity!=identity||v.canonical_nominal_mm!=nominal||v.lower_mm!=lower||v.upper_mm!=upper||v.origin!=origin||v.kind!=e.kind{
                    return Err(format!("conflicting physical identity, nominal, bounds or evidence for shared variable {id}"))
                }
                col
            }else{
                if variables.len()>=128{return Err("shared variable budget exceeded".into())}
                if by_identity.contains_key(&identity){return Err("same exact physical dimension assigned multiple independent IDs".into())}
                let col=variables.len();by_identity.insert(identity.clone(),id.clone());by_id.insert(id.clone(),col);
                variables.push(Variable{id:id.clone(),identity,direction:dir,canonical_nominal_mm:nominal,lower_mm:lower,upper_mm:upper,origin,kind:e.kind.into()});col
            };
            *row.entry(col).or_default()+=sign;
        }
        rows.push(row);
        outputs.push(Output{id:t.id.clone(),nominal_mm:report.nominal_mm,acceptance_limits_mm:report.acceptance_limits_mm,
            worst_min_mm:0.,worst_max_mm:0.,worst_case_pass:false});
    }
    let jacobian:Vec<Vec<f64>>=rows.iter().map(|r|(0..variables.len()).map(|i|*r.get(&i).unwrap_or(&0.)).collect()).collect();
    for (o,row) in outputs.iter_mut().zip(&jacobian){
        let(lo,hi,pass)=interval(o.nominal_mm,o.acceptance_limits_mm,row,&variables)?;
        o.worst_min_mm=lo;o.worst_max_mm=hi;o.worst_case_pass=pass;
    }
    let optimization=if let Some(policy)=policy{
        if policy.variables.len()!=variables.len()||policy.variables.iter().zip(&variables).any(|(p,v)|p.id!=v.id||p.unit!="mm"){
            return Err("optimization policy variable ID/unit/order mismatch".into())
        }
        let budgets:Vec<_>=outputs.iter().map(|o|{
            let b=(o.nominal_mm-o.acceptance_limits_mm[0]).min(o.acceptance_limits_mm[1]-o.nominal_mm);
            b-64.*f64::EPSILON*o.nominal_mm.abs().max(b).max(1.)
        }).collect();
        let allocation=multi_allocation::allocate(&jacobian,&budgets,policy)?;
        let mut proposed=Vec::new();
        for (o,row) in outputs.iter().zip(&jacobian){
            let half=row.iter().zip(&allocation.allocations).map(|(c,a)|c.abs()*a.half_width).sum::<f64>();
            let lo=o.nominal_mm-half;let hi=o.nominal_mm+half;
            if !lo.is_finite()||!hi.is_finite()||lo<o.acceptance_limits_mm[0]||hi>o.acceptance_limits_mm[1]{
                return Err("final shared allocation fails target limits".into())
            }
            proposed.push(json!({"id":o.id,"worst_min_mm":lo,"worst_max_mm":hi,"acceptance_limits_mm":o.acceptance_limits_mm}));
        }
        Some(json!({"allocation":allocation,"proposed_outputs":proposed,"status":"new_symmetric_assumptions_require_review_not_applied"}))
    }else{None};
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"reviewer":s.reviewer,"sharing_source":s.sharing_source,
        "catalog_id":rules.catalog_id,"catalog_revision":rules.revision,"status":"reviewed_shared_axial_interval_scenario",
        "variables":variables,"jacobian_mm_per_mm":jacobian,"outputs":outputs,
        "optimization":optimization,"yield":null,"limitations":"same exact axial variable only; no process correlation or distribution inference"}))
}
