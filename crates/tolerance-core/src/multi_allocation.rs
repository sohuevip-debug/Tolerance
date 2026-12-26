//! Convex multi-output worst-case allocation. Explicit reciprocal surrogate cost,
//! symmetric variable intervals, no inference of process distributions.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Variable{
    pub id:String,pub unit:String,pub source:String,
    pub min_half_width:f64,pub max_half_width:f64,pub cost_coefficient:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub cost_model_source:String,pub variables:Vec<Variable>,
}
#[derive(Debug,Serialize)]
pub struct Allocation{
    pub variable_id:String,pub unit:String,pub source:String,pub half_width:f64,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub allocations:Vec<Allocation>,pub worst_half_widths_mm:Vec<f64>,
    pub surrogate_cost:f64,pub dual_cost_lower_bound:f64,pub relative_optimality_gap:f64,
    pub sweeps:usize,pub cost_model_source:String,pub status:&'static str,
}
fn sum(a:&[f64],b:&[f64])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn cost(v:&[Variable],t:&[f64])->f64{v.iter().zip(t).map(|(v,x)|v.cost_coefficient/x).sum()}
fn selected(v:&[Variable],p:&[f64])->Vec<f64>{
    v.iter().zip(p).map(|(q,p)|if *p<=0.{q.max_half_width}else{(q.cost_coefficient/p).sqrt().clamp(q.min_half_width,q.max_half_width)}).collect()
}
/// Rows of J and explicit symmetric functional budgets in mm. The solver
/// works on |J|/budget. A dual feasible vector gives a lower cost bound;
/// returned primal tolerances are verified feasible, even at iteration limit.
pub fn allocate(j:&[Vec<f64>],budgets:&[f64],policy:&Policy)->Result<Report,String>{
    let v=&policy.variables;let n=v.len();let m=j.len();
    if n==0||n>128||m==0||m>64||budgets.len()!=m||policy.cost_model_source.trim().is_empty(){
        return Err("invalid optimization dimensions or source".into())
    }
    let mut ids=BTreeSet::new();
    for q in v{
        if q.id.trim().is_empty()||!ids.insert(&q.id)||q.unit.trim().is_empty()||q.source.trim().is_empty()||
            !q.min_half_width.is_finite()||!q.max_half_width.is_finite()||!q.cost_coefficient.is_finite()||
            q.min_half_width<=0.||q.max_half_width<q.min_half_width||q.cost_coefficient<=0.{
            return Err("invalid variable bounds or cost evidence".into())
        }
    }
    let a:Vec<Vec<f64>>=j.iter().zip(budgets).map(|(r,b)|{
        if r.len()!=n||!b.is_finite()||*b<=0.||r.iter().any(|x|!x.is_finite()){return Err("invalid sensitivity or budget")}
        let row:Vec<_>=r.iter().map(|x|x.abs()/b).collect();
        if row.iter().any(|x|!x.is_finite()){return Err("normalized sensitivity overflow")}
        Ok(row)
    }).collect::<Result<_,_>>()?;
    let lo:Vec<_>=v.iter().map(|q|q.min_half_width).collect();let hi:Vec<_>=v.iter().map(|q|q.max_half_width).collect();
    let min_load:Vec<_>=a.iter().map(|r|sum(r,&lo)).collect();
    if min_load.iter().any(|x|!x.is_finite()||*x>1.){return Err("minimum process widths infeasible".into())}
    if !cost(v,&lo).is_finite(){return Err("surrogate cost overflow".into())}
    let mut lambda=vec![0.;m];let mut sweeps=0;
    let mut best=lo.clone();let mut best_cost=cost(v,&best);let mut lower_bound=cost(v,&hi);
    for sweep in 0..160{
        sweeps=sweep+1;
        // Coordinate maximization of concave Lagrange dual.
        for k in 0..m{
            lambda[k]=0.;
            let base:Vec<f64>=(0..n).map(|i|(0..m).map(|j|lambda[j]*a[j][i]).sum()).collect();
            if base.iter().any(|x|!x.is_finite()){return Err("dual arithmetic overflow".into())}
            let at=|l:f64|selected(v,&base.iter().zip(&a[k]).map(|(x,q)|x+l*q).collect::<Vec<_>>());
            if sum(&a[k],&at(0.))<=1.{continue}
            let mut upper=1.;
            for _ in 0..256{if sum(&a[k],&at(upper))<=1.{break}upper*=2.;}
            if !upper.is_finite(){return Err("dual multiplier overflow".into())}
            let mut lower=0.;
            for _ in 0..65{
                let mid=lower+(upper-lower)/2.;
                if sum(&a[k],&at(mid))>1.{lower=mid}else{upper=mid}
            }
            lambda[k]=upper;
        }
        let p:Vec<_>=(0..n).map(|i|(0..m).map(|k|lambda[k]*a[k][i]).sum()).collect();
        if p.iter().any(|x:&f64|!x.is_finite()){return Err("dual arithmetic overflow".into())}
        let candidate=selected(v,&p);
        let load:Vec<_>=a.iter().map(|r|sum(r,&candidate)).collect();
        let dual=cost(v,&candidate)+lambda.iter().zip(&load).map(|(l,x)|l*(x-1.)).sum::<f64>();
        if !dual.is_finite(){return Err("dual cost overflow".into())}
        // A conservative interpolation to the feasible minimum box avoids
        // clipping individual constraints inconsistently.
        let mut alpha=1.0_f64;
        for (x,l) in load.iter().zip(&min_load){
            if *x>1.{alpha=alpha.min(((1.-l)/(x-l)).clamp(0.,1.)*(1.-1e-12))}
        }
        let feasible:Vec<_>=lo.iter().zip(&candidate).map(|(l,t)|l+alpha*(t-l)).collect();
        if a.iter().all(|r|sum(r,&feasible)<=1.) && j.iter().zip(budgets).all(|(r,b)|r.iter().zip(&feasible).map(|(x,t)|x.abs()*t).sum::<f64>()<=*b){
            let c=cost(v,&feasible);if c<best_cost{best_cost=c;best=feasible;}
        }
        // Floating-point dual values are diagnostic bounds, with a small
        // numerical margin; never report a negative optimality gap.
        lower_bound=lower_bound.max(dual*(1.-1e-10));
        if lower_bound>best_cost*(1.+1e-8){return Err("numerically inconsistent cost bounds".into())}
        if (best_cost-lower_bound).max(0.)/best_cost<=1e-7{break}
    }
    let widths:Vec<_>=j.iter().map(|r|r.iter().zip(&best).map(|(x,t)|x.abs()*t).sum::<f64>()).collect();
    if widths.iter().zip(budgets).any(|(w,b)|!w.is_finite()||w>b){return Err("final allocation fails functional budget".into())}
    let gap=(best_cost-lower_bound).max(0.)/best_cost;
    Ok(Report{allocations:v.iter().zip(best).map(|(q,t)|Allocation{variable_id:q.id.clone(),unit:q.unit.clone(),source:q.source.clone(),half_width:t}).collect(),
        worst_half_widths_mm:widths,surrogate_cost:best_cost,dual_cost_lower_bound:lower_bound.min(best_cost),relative_optimality_gap:gap,
        sweeps,cost_model_source:policy.cost_model_source.clone(),
        status:if gap<=1e-7{"feasible_near_optimal_convex_surrogate_numerical_gap"}else{"feasible_iteration_limited_surrogate_with_gap"}})
}
#[cfg(test)]
mod tests{
    use super::*;
    fn policy()->Policy{Policy{cost_model_source:"synthetic".into(),variables:["a","b"].map(|id|Variable{id:id.into(),unit:"mm".into(),source:"synthetic".into(),min_half_width:0.01,max_half_width:1.,cost_coefficient:1.}).into()}}
    #[test]fn symmetric_known_optimum(){
        let r=allocate(&[vec![1.,-1.]],&[0.2],&policy()).unwrap();
        assert!((r.allocations[0].half_width-0.1).abs()<1e-8);
        assert!((r.allocations[1].half_width-0.1).abs()<1e-8);assert!(r.relative_optimality_gap<1e-6);
    }
    #[test]fn multiple_active_budgets(){
        let r=allocate(&[vec![1.,1.],vec![1.,0.]],&[0.3,0.08],&policy()).unwrap();
        assert!((r.allocations[0].half_width-0.08).abs()<1e-6);
        assert!((r.allocations[1].half_width-0.22).abs()<1e-6);
        assert!(r.relative_optimality_gap<1e-6);
    }
    #[test]fn infeasible_and_missing_cost_source(){
        assert!(allocate(&[vec![1.,1.]],&[0.01],&policy()).is_err());
        let mut p=policy();p.cost_model_source.clear();assert!(allocate(&[vec![1.,1.]],&[0.2],&p).is_err());
    }
}
