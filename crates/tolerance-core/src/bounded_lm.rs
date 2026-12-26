//! Bounded local nonlinear least-squares feasibility. Numerical Jacobian,
//! damped normal equations and projected trial steps. Not global optimization.
use serde::Serialize;
#[derive(Debug,Serialize)]
pub struct Report {
    pub parameters:Vec<f64>,pub iterations:usize,pub residual_evaluations:usize,
    pub max_abs_residual:f64,pub squared_residual:f64,pub converged:bool,
}
fn metrics(r:&[f64])->Result<(f64,f64),String>{
    if r.is_empty()||r.len()>4096||r.iter().any(|v|!v.is_finite()||v.abs()>1e100){return Err("invalid nonlinear residual".into())}
    Ok((r.iter().map(|v|v.abs()).fold(0.,f64::max),r.iter().map(|v|v*v).sum()))
}
fn linear(mut a:Vec<Vec<f64>>,mut b:Vec<f64>)->Option<Vec<f64>>{
    let n=b.len();
    for k in 0..n{
        let p=(k..n).max_by(|&i,&j|a[i][k].abs().total_cmp(&a[j][k].abs()))?;
        if !a[p][k].is_finite()||a[p][k].abs()<1e-30{return None}a.swap(k,p);b.swap(k,p);
        for i in k+1..n{let f=a[i][k]/a[k][k];a[i][k]=0.;for j in k+1..n{a[i][j]-=f*a[k][j];}b[i]-=f*b[k];}
    }
    let mut x=vec![0.;n];
    for i in (0..n).rev(){x[i]=(b[i]-(i+1..n).map(|j|a[i][j]*x[j]).sum::<f64>())/a[i][i];}
    x.iter().all(|v|v.is_finite()).then_some(x)
}
pub fn solve(initial:&[f64],lower:&[f64],upper:&[f64],tol:f64,max_iterations:usize,
    eval:impl Fn(&[f64])->Result<Vec<f64>,String>)->Result<Report,String>{
    let n=initial.len();
    if n==0||n>96||lower.len()!=n||upper.len()!=n||!tol.is_finite()||tol<=0.||tol>0.01||max_iterations==0||max_iterations>200||
        (0..n).any(|i|[initial[i],lower[i],upper[i]].iter().any(|v|!v.is_finite()||v.abs()>1e12)||lower[i]>upper[i]){
        return Err("invalid nonlinear solve domain".into())
    }
    let mut x:Vec<_>=(0..n).map(|i|initial[i].clamp(lower[i],upper[i])).collect();
    let active:Vec<_>=(0..n).filter(|&i|lower[i]<upper[i]).collect();
    let m=active.len();
    let mut r=eval(&x)?;let(mut v,mut cost)=metrics(&r)?;let mut count=1;let mut iterations=0;
    let mut damping=1e-3;
    for it in 1..=max_iterations{
        if v<=tol||m==0{break}iterations=it;
        let mut cols=Vec::with_capacity(m);
        for &i in &active{
            let step=(1e-6*x[i].abs().max(1.)).min((upper[i]-lower[i])*0.25);
            let l=(x[i]-step).max(lower[i]);let h=(x[i]+step).min(upper[i]);
            let mut col=vec![0.;r.len()];
            if h>l{
                let mut y=x.clone();y[i]=h;let rp=eval(&y)?;y[i]=l;let rm=eval(&y)?;count+=2;
                metrics(&rp)?;metrics(&rm)?;
                if rp.len()!=r.len()||rm.len()!=r.len(){return Err("nonlinear residual dimension changed".into())}
                for j in 0..r.len(){col[j]=(rp[j]-rm[j])/(h-l);}
            }
            cols.push(col);
        }
        let mut a=vec![vec![0.;m];m];let mut b=vec![0.;m];
        for i in 0..m{
            b[i]=-cols[i].iter().zip(&r).map(|(a,b)|a*b).sum::<f64>();
            for j in 0..=i{let d=cols[i].iter().zip(&cols[j]).map(|(a,b)|a*b).sum::<f64>();a[i][j]=d;a[j][i]=d;}
        }
        if a.iter().flatten().chain(&b).any(|v|!v.is_finite()){return Err("nonlinear Jacobian overflow".into())}
        let mut accepted=false;
        for _ in 0..12{
            let mut d=a.clone();for i in 0..m{d[i][i]+=damping*(a[i][i]+1.);}
            let Some(step)=linear(d,b.clone()) else{damping=(damping*10.).min(1e20);continue};
            let mut y=x.clone();for(i,&k)in active.iter().enumerate(){y[k]=(x[k]+step[i]).clamp(lower[k],upper[k]);}
            let ry=eval(&y)?;count+=1;let(vy,cy)=metrics(&ry)?;
            if ry.len()!=r.len(){return Err("nonlinear residual dimension changed".into())}
            if cy<cost{x=y;r=ry;v=vy;cost=cy;damping=(damping*0.3).max(1e-12);accepted=true;break}
            damping=(damping*10.).min(1e20);
        }
        if !accepted{break}
    }
    Ok(Report{parameters:x,iterations,residual_evaluations:count,max_abs_residual:v,squared_residual:cost,converged:v<=tol})
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn nonlinear_root(){
        let r=solve(&[0.5],&[0.],&[3.],1e-9,80,|x|Ok(vec![x[0]*x[0]-4.])).unwrap();
        assert!(r.converged&&(r.parameters[0]-2.).abs()<1e-8);
    }
    #[test]fn fixed_and_bounded_infeasible_not_global_claim(){
        let r=solve(&[0.,0.],&[0.,0.],&[0.,1.],1e-9,20,|x|Ok(vec![x[0]+x[1]-2.])).unwrap();
        assert!(!r.converged&&r.parameters[0]==0.&&r.parameters[1]<=1.);
    }
    #[test]fn coupled_nonlinear(){
        let r=solve(&[0.2,0.1],&[-1.;2],&[1.;2],1e-9,80,|x|Ok(vec![x[0].sin()+x[1]-0.2,x[0]-x[1]])).unwrap();
        assert!(r.converged);
    }
}
