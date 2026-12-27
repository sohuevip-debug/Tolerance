//! Explicit Gaussian-copula joint process records. Correlation matrix is
//! that of latent normal variables, not the Pearson correlation of the
//! transformed manufacturing dimensions. No law or correlation is inferred.
use serde::Deserialize;
use crate::{sdt,monte_carlo::Rng,process_records::Metadata};
#[derive(Debug,Deserialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Marginal{
    Normal{mean:f64,sigma:f64},
    Uniform{lower:f64,upper:f64},
    Triangular{lower:f64,mode:f64,upper:f64},
    Discrete{values:Vec<f64>,probabilities:Vec<f64>},
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VariableMarginal{pub variable_id:String,pub source:String,pub distribution:Marginal}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model{
    pub source:String,pub seed:u64,pub samples:usize,
    pub marginals:Vec<VariableMarginal>,pub latent_correlation:Vec<Vec<f64>>,
}
fn finite(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
fn range(a:f64,b:f64)->bool{finite(a)&&finite(b)&&a<=b}
impl Marginal{
    fn valid(&self)->bool{
        match self{
            Self::Normal{mean,sigma}=>finite(*mean)&&finite(*sigma)&&*sigma>=0.0,
            Self::Uniform{lower,upper}=>range(*lower,*upper),
            Self::Triangular{lower,mode,upper}=>range(*lower,*upper)&&finite(*mode)&&*mode>=*lower&&*mode<=*upper,
            Self::Discrete{values,probabilities}=>!values.is_empty()&&values.len()<=4096&&values.len()==probabilities.len()&&
                values.iter().copied().all(finite)&&values.windows(2).all(|x|x[0]<x[1])&&
                probabilities.iter().all(|p|p.is_finite()&&*p>0.0&&*p<=1.0)&&
                (probabilities.iter().sum::<f64>()-1.0).abs()<=1e-12,
        }
    }
    fn sample(&self,z:f64)->Result<f64,String>{
        let u=crate::normal_cdf(z).clamp(0.0,1.0);
        let x=match self{
            Self::Normal{mean,sigma}=>mean+sigma*z,
            Self::Uniform{lower,upper}=>lower+(upper-lower)*u,
            Self::Triangular{lower,mode,upper}=>{
                let width=upper-lower;
                if width==0.0{*lower}else if u<(mode-lower)/width{
                    lower+(u*width*(mode-lower)).sqrt()
                }else{upper-((1.0-u)*width*(upper-mode)).sqrt()}
            }
            Self::Discrete{values,probabilities}=>{
                let mut sum=0.0;let mut value=*values.last().ok_or("empty discrete marginal")?;
                for (&v,&p) in values.iter().zip(probabilities){sum+=p;if u<=sum{value=v;break}}
                value
            }
        };
        if !x.is_finite(){return Err("nonfinite transformed process sample".into())}
        Ok(x)
    }
}
pub fn metadata(p:&Model)->Result<Metadata,String>{
    if p.source.trim().is_empty()||p.samples==0{return Err("missing copula process evidence or sample count".into())}
    Ok(Metadata{source:p.source.clone(),method:"joint_gaussian_copula_explicit_marginals",seed:Some(p.seed),records:p.samples})
}
pub fn visit(p:&Model,variable_ids:&[String],max_records:usize,mut consume:impl FnMut(&[f64])->Result<(),String>)->Result<Metadata,String>{
    let meta=metadata(p)?;let n=variable_ids.len();
    if n==0||n>128||p.marginals.len()!=n||meta.records>max_records||
        meta.records.saturating_mul(n).saturating_mul(n)>100_000_000||
        p.marginals.iter().zip(variable_ids).any(|(m,id)|m.variable_id!=*id||m.source.trim().is_empty()||!m.distribution.valid()){
        return Err("invalid copula marginal identity, evidence, distribution or budget".into())
    }
    // Existing Gaussian PSD factorization on unit-variance latent variables.
    let latent=sdt::Gaussian{source:p.source.clone(),means:vec![0.;n],sigmas:vec![1.;n],
        correlation:p.latent_correlation.clone(),monte_carlo:None};
    let l=sdt::factor(&latent,n)?;
    let mut rng=Rng::new(p.seed);let mut base=vec![0.0;n];let mut x=vec![0.0;n];
    for _ in 0..meta.records{
        for z in &mut base{*z=rng.standard_normal()}
        for i in 0..n{
            let z=l[i].iter().zip(&base).map(|(a,b)|a*b).sum::<f64>();
            x[i]=p.marginals[i].distribution.sample(z)?;
        }
        consume(&x)?;
    }
    Ok(meta)
}
