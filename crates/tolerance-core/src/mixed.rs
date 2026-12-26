//! Shared-variable mixed affine / radial / clearance constraints. The linear
//! geometry model and process data are explicitly supplied upstream.
use crate::{material_zone,zone_sdt,multi_allocation,sdt,monte_carlo::Rng};
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
#[derive(Clone,Debug,Serialize)]
pub struct Affine{pub nominal:f64,pub coefficients:Vec<f64>}
impl Affine{
    fn check(&self,n:usize)->bool{self.nominal.is_finite()&&self.coefficients.len()==n&&self.coefficients.iter().all(|x|x.is_finite())}
    fn at(&self,x:&[f64])->f64{self.nominal+self.coefficients.iter().zip(x).map(|(a,b)|a*b).sum::<f64>()}
    fn interval(&self,b:&[(f64,f64)])->(f64,f64){
        let(mut lo,mut hi)=(self.nominal,self.nominal);
        for (c,(l,h)) in self.coefficients.iter().zip(b){let a=c*l;let z=c*h;lo+=a.min(z);hi+=a.max(z);}
        (lo,hi)
    }
}
#[derive(Debug,Serialize)]
#[serde(tag="kind",rename_all="snake_case")]
pub enum Constraint{
    Interval{id:String,value:Affine,limits:[f64;2]},
    RadialMax{id:String,offset:[Affine;2],limit_mm:f64},
    /// gap = radial size allowance minus transverse axis eccentricity.
    ClearanceMin{id:String,gap:Affine,offset:[Affine;2],minimum_mm:f64},
}
impl Constraint{
    fn id(&self)->&str{match self{Self::Interval{id,..}|Self::RadialMax{id,..}|Self::ClearanceMin{id,..}=>id}}
    fn valid(&self,n:usize)->bool{match self{
        Self::Interval{value,limits,..}=>value.check(n)&&limits[0].is_finite()&&limits[1].is_finite()&&limits[0]<=limits[1],
        Self::RadialMax{offset,limit_mm,..}=>offset.iter().all(|v|v.check(n))&&limit_mm.is_finite()&&*limit_mm>=0.,
        Self::ClearanceMin{gap,offset,minimum_mm,..}=>gap.check(n)&&offset.iter().all(|v|v.check(n))&&minimum_mm.is_finite(),
    }}
    fn margin(&self,b:&[(f64,f64)])->Result<f64,String>{
        let m=match self{
            Self::Interval{value,limits,..}=>{let(l,h)=value.interval(b);(l-limits[0]).min(limits[1]-h)},
            Self::RadialMax{offset,limit_mm,..}=>limit_mm-zone_sdt::radial([offset[0].nominal,offset[1].nominal],
                [&offset[0].coefficients,&offset[1].coefficients],b)?,
            Self::ClearanceMin{gap,offset,minimum_mm,..}=>{
                // -2 margin = 2||offset|| - 2(gap - minimum).
                let c:Vec<_>=gap.coefficients.iter().map(|x|2.*x).collect();
                -0.5*material_zone::worst_excess([offset[0].nominal,offset[1].nominal],
                    [&offset[0].coefficients,&offset[1].coefficients],2.*(gap.nominal-minimum_mm),&c,b)?
            }
        };
        if !m.is_finite(){return Err("nonfinite mixed worst-case margin".into())}
        Ok(m)
    }
    fn sample_margin(&self,x:&[f64])->f64{match self{
        Self::Interval{value,limits,..}=>{let v=value.at(x);(v-limits[0]).min(limits[1]-v)},
        Self::RadialMax{offset,limit_mm,..}=>limit_mm-offset[0].at(x).hypot(offset[1].at(x)),
        Self::ClearanceMin{gap,offset,minimum_mm,..}=>gap.at(x)-offset[0].at(x).hypot(offset[1].at(x))-minimum_mm,
    }}
    fn symmetric_envelope(&self)->(Vec<f64>,f64){
        match self{
            Self::Interval{value,limits,..}=>(value.coefficients.iter().map(|x|x.abs()).collect(),(value.nominal-limits[0]).min(limits[1]-value.nominal)),
            Self::RadialMax{offset,limit_mm,..}=>(offset[0].coefficients.iter().zip(&offset[1].coefficients).map(|(x,y)|x.hypot(*y)).collect(),limit_mm-offset[0].nominal.hypot(offset[1].nominal)),
            Self::ClearanceMin{gap,offset,minimum_mm,..}=>(gap.coefficients.iter().zip(offset[0].coefficients.iter().zip(&offset[1].coefficients)).map(|(g,(x,y))|g.abs()+x.hypot(*y)).collect(),
                gap.nominal-minimum_mm-offset[0].nominal.hypot(offset[1].nominal)),
        }
    }
}
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Process{
    Gaussian{model:sdt::Gaussian},
    /// Complete observed joint records in variable order, not independent
    /// resampling of columns. No assumption of random representative sampling.
    Empirical{source:String,samples:Vec<Vec<f64>>},
}
#[derive(Debug,Serialize)]
pub struct ConstraintResult{pub id:String,pub worst_margin_mm:f64,pub worst_case_certified_in_linear_model:bool}
#[derive(Debug,Serialize)]
pub struct Quality{
    pub source:String,pub method:&'static str,pub seed:Option<u64>,pub records:usize,pub in_box:usize,
    pub out_of_box:usize,pub accepted_in_box:usize,pub rejected_in_box:usize,
    pub per_constraint_rejections_in_box:Vec<usize>,
    pub conditional_pass_fraction:Option<f64>,pub all_records_pass_fraction_bounds:[f64;2],
    pub gaussian_wilson_95:Option<[f64;2]>,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Optimization{
    pub allocation:multi_allocation::Report,pub final_constraints:Vec<ConstraintResult>,
    pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub variable_ids:Vec<String>,pub constraints:Vec<ConstraintResult>,pub all_worst_case_certified:bool,
    pub quality:Option<Quality>,pub optimization:Option<Optimization>,
}
fn evaluate_bounds(c:&[Constraint],b:&[(f64,f64)])->Result<Vec<ConstraintResult>,String>{
    c.iter().map(|q|{let m=q.margin(b)?;Ok(ConstraintResult{id:q.id().into(),worst_margin_mm:m,worst_case_certified_in_linear_model:m>=0.})}).collect()
}
fn wilson(p:f64,n:f64)->[f64;2]{
    let z=1.959963984540054_f64;let z2=z*z;
    let center=(p+z2/(2.*n))/(1.+z2/n);let d=z*(p*(1.-p)/n+z2/(4.*n*n)).sqrt()/(1.+z2/n);
    [(center-d).max(0.),(center+d).min(1.)]
}
fn process_result(c:&[Constraint],b:&[(f64,f64)],p:&Process)->Result<Quality,String>{
    let n=b.len();let (source,method,seed,count)=match p{
        Process::Gaussian{model}=>{let s=model.monte_carlo.as_ref().ok_or("joint Gaussian sampling configuration required")?;
            (model.source.as_str(),"joint_gaussian_scenario",Some(s.seed),s.samples)},
        Process::Empirical{source,samples}=>(source.as_str(),"joint_empirical_records",None,samples.len()),
    };
    if source.trim().is_empty()||count==0||count>1_000_000||count.saturating_mul(n).saturating_mul(n.max(c.len()))>100_000_000{
        return Err("invalid process evidence or sample budget".into())
    }
    let mut outside=0;let mut accepted=0;let mut rejected=vec![0usize;c.len()];
    let mut consume=|x:&[f64]|->Result<(),String>{
        if x.len()!=n||x.iter().any(|v|!v.is_finite()){return Err("invalid process vector".into())}
        if x.iter().zip(b).any(|(v,(l,h))|v<l||v>h){outside+=1;return Ok(())}
        let mut pass=true;
        for (i,q) in c.iter().enumerate(){let m=q.sample_margin(x);if !m.is_finite(){return Err("process margin overflow".into())}
            if m<0.{rejected[i]+=1;pass=false;}}
        accepted+=usize::from(pass);Ok(())
    };
    match p{
        Process::Empirical{samples,..}=>{for x in samples{consume(x)?;}},
        Process::Gaussian{model}=>{
            let l=sdt::factor(model,n)?;let mut rng=Rng::new(seed.ok_or("missing seed")?);let mut z=vec![0.;n];let mut x=vec![0.;n];
            for _ in 0..count{
                for v in &mut z{*v=rng.standard_normal()}
                for i in 0..n{x[i]=model.means[i]+l[i].iter().zip(&z).map(|(a,b)|a*b).sum::<f64>();}
                consume(&x)?;
            }
        }
    }
    let valid=count-outside;let total=count as f64;
    Ok(Quality{source:source.into(),method,seed,records:count,in_box:valid,out_of_box:outside,accepted_in_box:accepted,
        rejected_in_box:valid-accepted,per_constraint_rejections_in_box:rejected,
        conditional_pass_fraction:(valid>0).then(||accepted as f64/valid as f64),
        all_records_pass_fraction_bounds:[accepted as f64/total,(accepted+outside) as f64/total],
        gaussian_wilson_95:(seed.is_some()&&outside==0).then(||wilson(accepted as f64/total,total)),
        status:if outside>0{"outside_reviewed_box_unknown_not_counted_as_pass_or_fail"}else{"all_records_in_reviewed_linear_box_not_measured_production_yield"}})
}
pub fn evaluate(v:&[sdt::Variable],c:&[Constraint],process:Option<&Process>,policy:Option<&multi_allocation::Policy>)->Result<Report,String>{
    let n=v.len();
    if n==0||n>128||c.is_empty()||c.len()>64{return Err("mixed model budget exceeded".into())}
    let mut ids=BTreeSet::new();
    if v.iter().any(|x|x.id.trim().is_empty()||x.unit.trim().is_empty()||x.source.trim().is_empty()||
        !ids.insert(&x.id)||!x.lower.is_finite()||!x.upper.is_finite()||x.lower>x.upper){return Err("invalid mixed variables".into())}
    let mut qids=BTreeSet::new();if c.iter().any(|q|q.id().trim().is_empty()||!qids.insert(q.id())||!q.valid(n)){return Err("invalid mixed constraints".into())}
    let bounds:Vec<_>=v.iter().map(|x|(x.lower,x.upper)).collect();
    let constraints=evaluate_bounds(c,&bounds)?;
    let quality=process.map(|p|process_result(c,&bounds,p)).transpose()?;
    let optimization=if let Some(p)=policy{
        if p.variables.len()!=n||p.variables.iter().zip(v).any(|(a,b)|a.id!=b.id||a.unit!=b.unit){return Err("mixed allocation policy ID/unit order mismatch".into())}
        let (j,b):(Vec<_>,Vec<_>)=c.iter().map(Constraint::symmetric_envelope).unzip();
        let budgets:Vec<_>=b.into_iter().map(|x|x-1024.*f64::EPSILON*x.abs().max(1.)).collect();
        let allocation=multi_allocation::allocate(&j,&budgets,p)?;
        let new_bounds:Vec<_>=allocation.allocations.iter().map(|x|(-x.half_width,x.half_width)).collect();
        let final_constraints=evaluate_bounds(c,&new_bounds)?;
        if final_constraints.iter().any(|x|!x.worst_case_certified_in_linear_model){return Err("mixed allocation final verification failed".into())}
        Some(Optimization{allocation,final_constraints,status:"conservative_symmetric_envelope_proposal_not_applied_or_process_recalibrated"})
    }else{None};
    Ok(Report{variable_ids:v.iter().map(|x|x.id.clone()).collect(),all_worst_case_certified:constraints.iter().all(|x|x.worst_case_certified_in_linear_model),
        constraints,quality,optimization})
}
