//! Linear ideal-mate sensitivity: A x = B per explicitly declared error variable.
//! No least-squares relaxation of inconsistent mates; no arbitrary free-motion prediction.
use crate::{mobility::{self,ConstraintSystem,MobilityScenario},contact::TrimInput,fit::CylinderTrimInput,
    relations::{dot,norm,sub},spatial};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::sdt;
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Channel{
    pub row_id:String,pub rhs_unit:String,pub coefficient_per_unit:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Input{
    pub variable:sdt::Variable,pub channels:Vec<Channel>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub a:FaceKey,pub b:FaceKey,pub confirmed:bool,
    pub point_a_mm:[f64;3],pub point_b_mm:[f64;3],pub direction:[f64;3],
    pub limits_mm:Option<[f64;2]>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub mobility:MobilityScenario,pub reviewer:String,
    /// Explicit model assumption: every row not assigned a variable is an ideal zero increment.
    pub unassigned_rows_are_ideal:bool,
    pub inputs:Vec<Input>,pub measurements:Vec<Measurement>,
    pub gaussian:Option<sdt::Gaussian>,pub max_linear_rotation_rad:f64,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub constraints:ConstraintSystem,
    pub bindings:Vec<spatial::Binding>,pub analysis:sdt::Report,
    pub max_relative_equation_residual:f64,pub status:&'static str,
}
fn inner(a:&[f64],b:&[f64])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
struct Solution{columns:Vec<Vec<f64>>,nullspace:Vec<Vec<f64>>,residual:f64}
fn solve(a:&[Vec<f64>],b:&[Vec<f64>],d:usize,n:usize,expected_rank:usize)->Result<Solution,String>{
    let mut r=Vec::new();
    for (ar,br) in a.iter().zip(b){
        let scale=ar.iter().map(|x|x.abs()).fold(0.0_f64,f64::max);
        if scale==0.{
            if br.iter().any(|x|*x!=0.){return Err("error input on fixed or zero constraint row".into())}
            continue
        }
        let row:Vec<_>=ar.iter().chain(br).map(|x|x/scale).collect();
        if row.iter().any(|x|!x.is_finite()){return Err("constraint normalization overflow".into())}
        r.push(row);
    }
    let mut pivots=Vec::new();
    for c in 0..d{
        let k=pivots.len();
        let Some(p)=(k..r.len()).max_by(|&i,&j|r[i][c].abs().total_cmp(&r[j][c].abs())) else{break};
        if r[p][c].abs()<=1e-9{continue}
        r.swap(p,k);let div=r[k][c];
        for x in &mut r[k]{*x/=div}
        let row=r[k].clone();
        for (i,other) in r.iter_mut().enumerate(){
            if i==k{continue}
            let f=other[c];for (x,v) in other.iter_mut().zip(&row){*x-=f*v}
        }
        pivots.push(c);
    }
    if pivots.len()!=expected_rank||r.iter().flatten().any(|x|!x.is_finite()){
        return Err("ill-conditioned constraint rank or arithmetic".into())
    }
    let mut columns=vec![vec![0.;d];n];
    for (i,&c) in pivots.iter().enumerate(){for j in 0..n{columns[j][c]=r[i][d+j];}}
    let mut residual=0.0_f64;
    for (ar,br) in a.iter().zip(b){for j in 0..n{
        let calc=inner(ar,&columns[j]);let scale=ar.iter().zip(&columns[j]).map(|(x,y)|(x*y).abs()).sum::<f64>().max(br[j].abs()).max(1e-15);
        let error=(calc-br[j]).abs()/scale;
        if !error.is_finite()||error>1e-8{return Err("inconsistent redundant mate error channels".into())}
        residual=residual.max(error);
    }}
    let mut nullspace=Vec::new();
    for c in 0..d{
        if pivots.contains(&c){continue}
        let mut v=vec![0.;d];v[c]=1.;
        for (i,&p) in pivots.iter().enumerate(){v[p]=-r[i][c]}
        for ar in a{
            let scale=ar.iter().zip(&v).map(|(x,y)|(x*y).abs()).sum::<f64>().max(1e-15);
            if inner(ar,&v).abs()>1e-8*scale{return Err("unstable constraint nullspace".into())}
        }
        nullspace.push(v);
    }
    Ok(Solution{columns,nullspace,residual})
}
/// Project reviewed ideal-mate error channels onto arbitrary geometric probes.
// The caller must validate the probe references and geometry (surface or axis).
pub(crate) fn project(system:&ConstraintSystem,inputs:&[Input],probes:&[Measurement],allow_size_only:bool)->Result<(Vec<sdt::Measurement>,f64),String>{
    if inputs.is_empty()||inputs.len()>128||probes.is_empty()||probes.len()>64{return Err("projection input budget exceeded".into())}
    let d=system.free_occurrences.len()*6;let n=inputs.len();
    if d>192||system.rows.len()>256{return Err("mate SDT solve budget exceeded".into())}
    let row_index:BTreeMap<_,_>=system.rows.iter().enumerate().map(|(i,r)|(r.id.as_str(),i)).collect();
    let mut rhs=vec![vec![0.;n];system.rows.len()];
    for (j,v) in inputs.iter().enumerate(){
        if v.channels.is_empty()&&!allow_size_only{return Err("variable requires explicit mate channel".into())}
        let mut used=BTreeSet::new();
        for c in &v.channels{
            let i=*row_index.get(c.row_id.as_str()).ok_or("unknown mate channel")?;
            let desc=&system.rows[i];
            if c.rhs_unit!=desc.rhs_unit||!used.insert(i)||!c.coefficient_per_unit.is_finite()||c.coefficient_per_unit==0.{
                return Err("invalid or duplicate mate channel coefficient".into())
            }
            rhs[i][j]=if desc.rhs_unit=="mm"{c.coefficient_per_unit/system.reference_length_mm}else{c.coefficient_per_unit};
        }
    }
    let sol=solve(&system.normalized_jacobian,&rhs,d,n,system.mobility.independent_constraint_rank)?;
    let bodies:BTreeMap<_,_>=system.free_occurrences.iter().enumerate().map(|(i,k)|(k.as_str(),i)).collect();
    let origin=system.reference_origin_mm;let len=system.reference_length_mm;
    let mut measurements=Vec::new();
    for q in probes{
        let axis_norm=norm(q.direction);
        if !axis_norm.is_finite()||axis_norm<1e-14{return Err("invalid measurement direction".into())}
        let axis=q.direction.map(|x|x/axis_norm);
        let mut observable=vec![0.;d];let mut effects=Vec::new();
        for (key,p,sign,endpoint) in [(&q.a,q.point_a_mm,-1.,sdt::Endpoint::A),(&q.b,q.point_b_mm,1.,sdt::Endpoint::B)]{
            if let Some(&i)=bodies.get(key.occurrence_key.as_str()){
                let moment=mobility::cross(sub(p,origin),axis);
                for j in 0..3{observable[6*i+j]+=sign*axis[j]*len;observable[6*i+3+j]+=sign*moment[j];}
                for (j,input) in inputs.iter().enumerate(){
                    let x=&sol.columns[j];let t=std::array::from_fn(|k|x[6*i+k]*len);let w=std::array::from_fn(|k|x[6*i+3+k]);
                    effects.push(sdt::Effect{variable_id:input.variable.id.clone(),endpoint,pivot_mm:origin,
                        translation_mm_per_unit:t,rotation_rad_per_unit:w});
                }
            }
        }
        for v in &sol.nullspace{
            let scale=inner(&observable,&observable).sqrt()*inner(v,v).sqrt();
            let projection=inner(&observable,v);
            if !scale.is_finite()||!projection.is_finite()||projection.abs()>1e-9*scale{
                return Err(format!("measurement {} depends on uncontrolled free motion",q.id))
            }
        }
        // Gauge-fixed small displacement sensitivities, observable under *any*
        // infinitesimal nullspace motion; no finite motion bound is inferred.
        measurements.push(sdt::Measurement{id:q.id.clone(),point_a_mm:q.point_a_mm,point_b_mm:q.point_b_mm,
            direction:q.direction,effects,limits_mm:q.limits_mm});
    }
    Ok((measurements,sol.residual))
}
pub fn evaluate(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:Scenario)->Result<Report,String>{
    if !s.unassigned_rows_are_ideal||s.reviewer.trim().is_empty()||s.inputs.is_empty()||s.inputs.len()>128||
        s.measurements.is_empty()||s.measurements.len()>64{return Err("invalid or unconfirmed mate SDT model".into())}
    let system=mobility::system(scene,planes,cylinders,&s.mobility)?;
    let (measurements,residual)=project(&system,&s.inputs,&s.measurements,false)?;
    let bindings=s.measurements.iter().map(|q|spatial::Binding{measurement_id:q.id.clone(),a:q.a.clone(),b:q.b.clone(),confirmed:q.confirmed}).collect();
    let model=spatial::Scenario{document_key:s.mobility.document_key.clone(),reviewer:s.reviewer.clone(),bindings,
        model:sdt::Scenario{variables:s.inputs.into_iter().map(|v|v.variable).collect(),measurements,gaussian:s.gaussian,max_linear_rotation_rad:s.max_linear_rotation_rad}};
    let analysis=spatial::evaluate(scene,&model)?;
    Ok(Report{document_key:model.document_key,reviewer:model.reviewer,constraints:system,bindings:model.bindings,
        analysis,max_relative_equation_residual:residual,
        status:"observable_first_order_ideal_mate_sensitivity_not_nonlinear_contact_or_free_motion_bound"})
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn redundant_inconsistent_rhs_rejected(){
        let a=vec![vec![1.,0.],vec![1.,0.]];
        assert!(solve(&a,&[vec![1.],vec![2.]],2,1,1).is_err());
        let s=solve(&a,&[vec![1.],vec![1.]],2,1,1).unwrap();
        assert_eq!(s.columns,vec![vec![1.,0.]]);
        assert_eq!(s.nullspace,vec![vec![0.,1.]]);
    }
    #[test]fn fixed_row_rejects_error(){
        assert!(solve(&[vec![]],&[vec![1.]],0,1,0).is_err());
    }
}
