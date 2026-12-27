//! First-order small-displacement propagation, not finite-motion/contact solving.
//! Each scalar variable can move both endpoints and multiple measurements.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use crate::{normal_cdf,monte_carlo::Rng};
type V=[f64;3];
fn sub(a:V,b:V)->V{std::array::from_fn(|i|a[i]-b[i])}
fn dot(a:V,b:V)->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn cross(a:V,b:V)->V{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite())}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Variable{
    pub id:String,pub unit:String,pub source:String,pub lower:f64,pub upper:f64,
}
#[derive(Clone,Copy,Debug,Deserialize)]
#[serde(rename_all="snake_case")]
pub enum Endpoint{A,B}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Effect{
    pub variable_id:String,pub endpoint:Endpoint,pub pivot_mm:V,
    pub translation_mm_per_unit:V,pub rotation_rad_per_unit:V,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub point_a_mm:V,pub point_b_mm:V,pub direction:V,
    pub effects:Vec<Effect>,pub limits_mm:Option<[f64;2]>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gaussian{
    pub source:String,
    /// Same order as variables, signed offsets from nominal.
    pub means:Vec<f64>,pub sigmas:Vec<f64>,pub correlation:Vec<Vec<f64>>,
    pub monte_carlo:Option<Sampling>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sampling{pub seed:u64,pub samples:usize}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub variables:Vec<Variable>,pub measurements:Vec<Measurement>,
    pub gaussian:Option<Gaussian>,
    /// Explicit limit on worst possible summed rotation magnitude at each endpoint.
    pub max_linear_rotation_rad:f64,
}
#[derive(Debug,Serialize)]
pub struct Output{
    pub id:String,pub nominal_mm:f64,pub worst_min_mm:f64,pub worst_max_mm:f64,
    pub worst_case_pass:Option<bool>,pub mean_mm:Option<f64>,pub sigma_mm:Option<f64>,
    pub marginal_gaussian_yield:Option<f64>,
}
#[derive(Debug,Serialize)]
pub struct JointSampling{
    pub seed:u64,pub samples:usize,pub accepted:usize,pub joint_yield:f64,
    pub wilson_95:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub variable_ids:Vec<String>,pub variable_units:Vec<String>,pub variable_sources:Vec<String>,
    pub gaussian_source:Option<String>,pub jacobian_mm_per_unit:Vec<Vec<f64>>,pub outputs:Vec<Output>,
    pub covariance_mm2:Option<Vec<Vec<f64>>>,pub joint_sampling:Option<JointSampling>,pub status:&'static str,
}
fn valid_interval(x:f64,y:f64)->bool{x.is_finite()&&y.is_finite()&&x<=y}
fn name(s:&str)->bool{!s.trim().is_empty()}
pub(crate) fn factor(g:&Gaussian,n:usize)->Result<Vec<Vec<f64>>,String>{
    if !name(&g.source)||g.means.len()!=n||g.sigmas.len()!=n||g.correlation.len()!=n||
        g.correlation.iter().any(|r|r.len()!=n)||g.means.iter().any(|x|!x.is_finite())||
        g.sigmas.iter().any(|x|!x.is_finite()||*x<0.){
        return Err("invalid Gaussian process metadata".into())
    }
    let c=&g.correlation;
    for i in 0..n{for j in 0..n{
        if !c[i][j].is_finite()||c[i][j].abs()>1.|| (c[i][j]-c[j][i]).abs()>1e-12||
            (i==j&&(c[i][j]-1.).abs()>1e-12){return Err("invalid correlation matrix".into())}
    }}
    let mut l=vec![vec![0.;n];n];
    for i in 0..n{for j in 0..=i{
        let x=c[i][j]-(0..j).map(|k|l[i][k]*l[j][k]).sum::<f64>();
        if i==j{
            if x< -1e-12{return Err("correlation not positive semidefinite".into())}
            l[i][j]=x.max(0.).sqrt();
        }else if l[j][j]>0.{l[i][j]=x/l[j][j];}
        else if x.abs()>1e-12{return Err("inconsistent singular correlation".into())}
    }}
    // Verify reconstruction, including singular and near-singular matrices.
    for i in 0..n{for j in 0..n{
        let x=(0..n).map(|k|l[i][k]*l[j][k]).sum::<f64>();
        if !x.is_finite()||(x-c[i][j]).abs()>1e-10{return Err("unstable correlation factorization".into())}
    }}
    for i in 0..n{for v in &mut l[i]{*v*=g.sigmas[i];}}
    Ok(l)
}
pub fn evaluate(s:&Scenario)->Result<Report,String>{
    let n=s.variables.len();let m=s.measurements.len();
    if n==0||n>128||m==0||m>64||!s.max_linear_rotation_rad.is_finite()||
        s.max_linear_rotation_rad<=0.||s.max_linear_rotation_rad>0.05{return Err("invalid scenario budget or small-angle limit".into())}
    let mut index=BTreeMap::new();
    for (i,v) in s.variables.iter().enumerate(){
        if !name(&v.id)||!name(&v.unit)||!name(&v.source)||!valid_interval(v.lower,v.upper)||
            index.insert(v.id.as_str(),i).is_some(){return Err("invalid or duplicate variable".into())}
    }
    let gaussian_factor=s.gaussian.as_ref().map(|g|factor(g,n)).transpose()?;
    let mut seen=BTreeSet::new();let mut rows=Vec::new();let mut outputs=Vec::new();
    for q in &s.measurements{
        let len=dot(q.direction,q.direction).sqrt();
        if !name(&q.id)||!seen.insert(&q.id)||!finite(q.point_a_mm)||!finite(q.point_b_mm)||
            !len.is_finite()||len<1e-14||q.effects.len()>256||
            q.limits_mm.is_some_and(|x|!valid_interval(x[0],x[1])){return Err("invalid measurement".into())}
        let axis=q.direction.map(|x|x/len);
        let nominal=dot(sub(q.point_b_mm,q.point_a_mm),axis);
        let mut row=vec![0.;n];let mut angle=[0.;2];
        for e in &q.effects{
            let i=*index.get(e.variable_id.as_str()).ok_or("unknown effect variable")?;
            if !finite(e.pivot_mm)||!finite(e.translation_mm_per_unit)||!finite(e.rotation_rad_per_unit){
                return Err("nonfinite twist influence".into())
            }
            let (p,sign,k)=match e.endpoint{Endpoint::A=>(q.point_a_mm,-1.,0),Endpoint::B=>(q.point_b_mm,1.,1)};
            let delta=cross(e.rotation_rad_per_unit,sub(p,e.pivot_mm));
            row[i]+=sign*dot(axis,std::array::from_fn(|j|delta[j]+e.translation_mm_per_unit[j]));
            let v=&s.variables[i];
            let bound=v.lower.abs().max(v.upper.abs());
            let bound=if let Some(g)=&s.gaussian{bound.max(g.means[i].abs()+6.*g.sigmas[i])}else{bound};
            angle[k]+=dot(e.rotation_rad_per_unit,e.rotation_rad_per_unit).sqrt()*bound;
        }
        if angle.iter().any(|a|!a.is_finite()||*a>s.max_linear_rotation_rad){return Err("small-angle interval exceeded".into())}
        let (mut lo,mut hi)=(nominal,nominal);
        for (&j,v) in row.iter().zip(&s.variables){
            let a=j*v.lower;let b=j*v.upper;lo+=a.min(b);hi+=a.max(b);
        }
        if !nominal.is_finite()||!lo.is_finite()||!hi.is_finite()||row.iter().any(|x|!x.is_finite()){
            return Err("SDT arithmetic overflow".into())
        }
        outputs.push(Output{id:q.id.clone(),nominal_mm:nominal,worst_min_mm:lo,worst_max_mm:hi,
            worst_case_pass:q.limits_mm.map(|x|lo>=x[0]&&hi<=x[1]),mean_mm:None,sigma_mm:None,marginal_gaussian_yield:None});
        rows.push(row);
    }
    let mut covariance=None;let mut joint_sampling=None;
    if let Some(g)=&s.gaussian{
        let l=gaussian_factor.as_ref().ok_or("missing Gaussian factor")?;
        // Propagate the common latent normals, preserving cross-output correlation.
        let p:Vec<Vec<f64>>=rows.iter().map(|r|(0..n).map(|k|(0..n).map(|j|r[j]*l[j][k]).sum()).collect()).collect();
        let cov:Vec<Vec<f64>>=p.iter().map(|r|p.iter().map(|t|r.iter().zip(t).map(|(x,y)|x*y).sum()).collect()).collect();
        if cov.iter().flatten().any(|x|!x.is_finite()){return Err("covariance overflow".into())}
        for (i,o) in outputs.iter_mut().enumerate(){
            let mean=o.nominal_mm+rows[i].iter().zip(&g.means).map(|(a,b)|a*b).sum::<f64>();
            let sigma=cov[i][i].sqrt();if !mean.is_finite()||!sigma.is_finite(){return Err("Gaussian overflow".into())}
            o.mean_mm=Some(mean);o.sigma_mm=Some(sigma);
            o.marginal_gaussian_yield=s.measurements[i].limits_mm.map(|[a,b]|if sigma==0.{
                if mean>=a&&mean<=b{1.}else{0.}
            }else{(normal_cdf((b-mean)/sigma)-normal_cdf((a-mean)/sigma)).clamp(0.,1.)});
        }
        if let Some(c)=&g.monte_carlo{
            if c.samples==0||c.samples>1_000_000||c.samples.saturating_mul(n*m)>100_000_000||
                s.measurements.iter().any(|q|q.limits_mm.is_none()){
                return Err("joint sampling requires explicit limits for all outputs and bounded samples".into())
            }
            let mut rng=Rng::new(c.seed);let mut accepted=0;
            let mut z=vec![0.;n];
            for _ in 0..c.samples{
                for v in &mut z{*v=rng.standard_normal();}
                let mut pass=true;
                for i in 0..m{
                    let v=outputs[i].mean_mm.ok_or("missing mean")?+p[i].iter().zip(&z).map(|(a,b)|a*b).sum::<f64>();
                    if !v.is_finite(){return Err("sampling overflow".into())}
                    let [lo,hi]=s.measurements[i].limits_mm.ok_or("missing limits")?;
                    pass &= v>=lo&&v<=hi;
                }
                accepted+=usize::from(pass);
            }
            let count=c.samples as f64;let rate=accepted as f64/count;let z=1.959963984540054_f64;let z2=z*z;
            let center=(rate+z2/(2.*count))/(1.+z2/count);let radius=z*((rate*(1.-rate)/count+z2/(4.*count*count)).sqrt())/(1.+z2/count);
            joint_sampling=Some(JointSampling{seed:c.seed,samples:c.samples,accepted,joint_yield:rate,wilson_95:[(center-radius).max(0.),(center+radius).min(1.)]});
        }
        covariance=Some(cov);
    }
    Ok(Report{variable_ids:s.variables.iter().map(|v|v.id.clone()).collect(),variable_units:s.variables.iter().map(|v|v.unit.clone()).collect(),
        variable_sources:s.variables.iter().map(|v|v.source.clone()).collect(),gaussian_source:s.gaussian.as_ref().map(|g|g.source.clone()),
        jacobian_mm_per_unit:rows,outputs,covariance_mm2:covariance,joint_sampling,
        status:"first_order_fixed_direction_interval_and_optional_unbounded_gaussian_scenario"})
}
