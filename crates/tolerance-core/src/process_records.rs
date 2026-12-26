//! Shared correlated-process record generation using the existing PSD factor
//! and deterministic RNG. No manufacturing law is inferred by this module.
use crate::{mixed::Process,sdt,monte_carlo::Rng};
use serde::Serialize;
#[derive(Debug,Serialize)]
pub struct Metadata{pub source:String,pub method:&'static str,pub seed:Option<u64>,pub records:usize}
pub fn metadata(p:&Process)->Result<Metadata,String>{
    let (source,method,seed,records)=match p{
        Process::Gaussian{model}=>{let s=model.monte_carlo.as_ref().ok_or("joint Gaussian sampling configuration required")?;
            (model.source.as_str(),"joint_gaussian_scenario",Some(s.seed),s.samples)},
        Process::Empirical{source,samples}=>(source.as_str(),"joint_empirical_records",None,samples.len()),
    };
    if source.trim().is_empty()||records==0{return Err("missing process source or joint records".into())}
    Ok(Metadata{source:source.into(),method,seed,records})
}
pub fn visit(p:&Process,n:usize,max_records:usize,mut consume:impl FnMut(&[f64])->Result<(),String>)->Result<Metadata,String>{
    let meta=metadata(p)?;
    if n==0||n>128||meta.records>max_records||meta.records.saturating_mul(n).saturating_mul(n)>100_000_000{
        return Err("joint record dimensions or sampling budget exceeded".into())
    }
    let mut checked=|x:&[f64]|->Result<(),String>{
        if x.len()!=n||x.iter().any(|v|!v.is_finite()){return Err("invalid joint process vector".into())}
        consume(x)
    };
    match p{
        Process::Empirical{samples,..}=>{for x in samples{checked(x)?;}}
        Process::Gaussian{model}=>{
            let l=sdt::factor(model,n)?;let mut rng=Rng::new(meta.seed.ok_or("missing seed")?);
            let mut z=vec![0.;n];let mut x=vec![0.;n];
            for _ in 0..meta.records{
                for v in &mut z{*v=rng.standard_normal()}
                for i in 0..n{x[i]=model.means[i]+l[i].iter().zip(&z).map(|(a,b)|a*b).sum::<f64>();}
                checked(&x)?;
            }
        }
    }
    Ok(meta)
}
/// Wilson interval for a Bernoulli count, not a confidence interval for
/// model uncertainty or nonrandom empirical records.
pub fn wilson_95(k:usize,n:usize)->Option<[f64;2]>{
    if n==0||k>n{return None}
    let n=n as f64;let p=k as f64/n;let z=1.959963984540054_f64;let z2=z*z;
    let center=(p+z2/(2.*n))/(1.+z2/n);let d=z*(p*(1.-p)/n+z2/(4.*n*n)).sqrt()/(1.+z2/n);
    Some([(center-d).max(0.),(center+d).min(1.)])
}
#[derive(Default,Debug)]
pub struct Moments{n:usize,mean:f64,m2:f64,lo:f64,hi:f64}
impl Moments{
    pub fn add(&mut self,x:f64)->Result<(),String>{
        if !x.is_finite(){return Err("nonfinite measurement".into())}
        if self.n==0{self.lo=x;self.hi=x;}else{self.lo=self.lo.min(x);self.hi=self.hi.max(x);}
        self.n+=1;let d=x-self.mean;self.mean+=d/self.n as f64;self.m2+=d*(x-self.mean);
        if !self.mean.is_finite()||!self.m2.is_finite(){return Err("measurement moment overflow".into())}Ok(())
    }
    pub fn count(&self)->usize{self.n}
    pub fn mean(&self)->Option<f64>{(self.n>0).then_some(self.mean)}
    pub fn sigma(&self)->Option<f64>{(self.n>1).then(||(self.m2.max(0.)/(self.n-1) as f64).sqrt())}
    pub fn range(&self)->Option<[f64;2]>{(self.n>0).then_some([self.lo,self.hi])}
}
#[derive(Default,Debug)]
pub struct Association{n:usize,mx:f64,my:f64,sx:f64,sy:f64,c:f64}
impl Association{
    pub fn add(&mut self,x:f64,y:f64)->Result<(),String>{
        self.n+=1;let dx=x-self.mx;let dy=y-self.my;self.mx+=dx/self.n as f64;self.my+=dy/self.n as f64;
        self.sx+=dx*(x-self.mx);self.sy+=dy*(y-self.my);self.c+=dx*(y-self.my);
        if [self.mx,self.my,self.sx,self.sy,self.c].iter().any(|v|!v.is_finite()){return Err("association overflow".into())}Ok(())
    }
    pub fn pearson(&self)->Option<f64>{
        if self.n<3||self.sx<=0.||self.sy<=0.{return None}
        let r=(self.c/self.sx.sqrt())/self.sy.sqrt();r.is_finite().then(||r.clamp(-1.,1.))
    }
}
