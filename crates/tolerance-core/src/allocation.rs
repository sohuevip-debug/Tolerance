//! Continuous inverse tolerance allocation for a *given* RSS budget.
//! This is a transparent engineering scenario optimizer, not an AI guess.
//! Assumptions: independent symmetric contributions, known linear sensitivities,
//! and the explicitly selected machining cost surrogate C=sum(c_i/t_i).

#[derive(Clone, Debug)]
pub struct AllocationVariable {
    pub id: String,
    pub sensitivity: f64,
    /// Strictly positive coefficient of the declared surrogate cost c/t.
    pub cost_coefficient: f64,
    pub min_half_tolerance_mm: f64,
    pub max_half_tolerance_mm: f64,
}

#[derive(Clone, Debug)]
pub struct AllocationResult {
    pub half_tolerances_mm: Vec<(String,f64)>,
    pub rss_half_width_mm: f64,
    pub surrogate_cost: f64,
    pub rss_budget_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AllocationError {
    InvalidInput,
    Infeasible,
}

fn rss(variables:&[AllocationVariable], tolerances:&[f64])->f64 {
    variables.iter().zip(tolerances)
        .map(|(v,t)|(v.sensitivity*t).powi(2)).sum::<f64>().sqrt()
}

fn tolerances_for_multiplier(variables:&[AllocationVariable], lambda:f64)->Vec<f64> {
    variables.iter().map(|v| {
        if v.sensitivity==0.0 || lambda==0.0 {v.max_half_tolerance_mm}
        else {
            (v.cost_coefficient/(2.0*lambda*v.sensitivity.powi(2))).cbrt()
                .clamp(v.min_half_tolerance_mm,v.max_half_tolerance_mm)
        }
    }).collect()
}

/// Minimize sum(cost_coefficient / tolerance_half_width)
/// subject to RSS half-width <= budget and bounds on every allocated tolerance.
/// The surrogate cost model must be provided and validated independently.
pub fn allocate_rss_budget(
    variables:&[AllocationVariable],
    budget_mm:f64,
)->Result<AllocationResult,AllocationError>{
    if variables.is_empty() || !budget_mm.is_finite() || budget_mm<=0.0 {
        return Err(AllocationError::InvalidInput);
    }
    let mut names=std::collections::HashSet::new();
    for v in variables {
        if v.id.trim().is_empty() || !names.insert(v.id.as_str()) ||
           !v.sensitivity.is_finite() || !v.cost_coefficient.is_finite() ||
           v.cost_coefficient<=0.0 || !v.min_half_tolerance_mm.is_finite() ||
           !v.max_half_tolerance_mm.is_finite() || v.min_half_tolerance_mm<=0.0 ||
           v.max_half_tolerance_mm < v.min_half_tolerance_mm {
            return Err(AllocationError::InvalidInput);
        }
    }
    let minima:Vec<f64>=variables.iter().map(|v|v.min_half_tolerance_mm).collect();
    let maxima:Vec<f64>=variables.iter().map(|v|v.max_half_tolerance_mm).collect();
    let min_rss=rss(variables,&minima);
    if !min_rss.is_finite() || !rss(variables,&maxima).is_finite() {
        return Err(AllocationError::InvalidInput);
    }
    if min_rss>budget_mm*(1.0+1e-12) {
        return Err(AllocationError::Infeasible);
    }
    let selected=if rss(variables,&maxima)<=budget_mm {
        maxima
    } else if min_rss >= budget_mm {
        minima
    } else {
        // Find a Lagrange multiplier that meets the budget.
        let mut lo=0.0;
        let mut hi=1.0;
        while rss(variables,&tolerances_for_multiplier(variables,hi))>budget_mm {
            hi*=2.0;
            if !hi.is_finite() {return Err(AllocationError::Infeasible);}
        }
        for _ in 0..130 {
            let mid=lo+(hi-lo)/2.0;
            if rss(variables,&tolerances_for_multiplier(variables,mid))>budget_mm {
                lo=mid;
            } else {
                hi=mid;
            }
        }
        tolerances_for_multiplier(variables,hi)
    };
    let width=rss(variables,&selected);
    let cost=variables.iter().zip(selected.iter())
        .map(|(v,t)|v.cost_coefficient/t).sum::<f64>();
    if !width.is_finite() || !cost.is_finite() {
        return Err(AllocationError::InvalidInput);
    }
    Ok(AllocationResult {
        half_tolerances_mm:variables.iter().zip(selected)
            .map(|(v,t)|(v.id.clone(),t)).collect(),
        rss_half_width_mm:width,
        surrogate_cost:cost,
        rss_budget_mm:budget_mm,
    })
}

#[cfg(test)]
mod tests{
    use super::*;
    fn v(id:&str,cost:f64,lo:f64,hi:f64)->AllocationVariable{
        AllocationVariable{id:id.into(),sensitivity:1.0,cost_coefficient:cost,
            min_half_tolerance_mm:lo,max_half_tolerance_mm:hi}
    }
    #[test]
    fn equal_costs_equal_optimum(){
        let vars=[v("a",1.0,0.01,1.0),v("b",1.0,0.01,1.0)];
        let r=allocate_rss_budget(&vars,0.2).unwrap();
        let t=0.2/2.0_f64.sqrt();
        assert!((r.half_tolerances_mm[0].1-t).abs()<1e-9);
        assert!((r.half_tolerances_mm[1].1-t).abs()<1e-9);
        assert!(r.rss_half_width_mm<=0.2+1e-10);
    }
    #[test]
    fn costly_process_gets_looser_tolerance(){
        let vars=[v("low_cost",1.0,0.01,1.0),v("high_cost",8.0,0.01,1.0)];
        let r=allocate_rss_budget(&vars,0.3).unwrap();
        assert!((r.half_tolerances_mm[1].1/r.half_tolerances_mm[0].1-2.0).abs()<1e-8);
        assert!(r.rss_half_width_mm<=0.3+1e-10);
    }
    #[test]
    fn reject_infeasible(){
        let vars=[v("a",1.0,0.2,1.0),v("b",1.0,0.2,1.0)];
        assert_eq!(allocate_rss_budget(&vars,0.1).unwrap_err(),AllocationError::Infeasible);
    }
    #[test]
    fn unconstrained_case_uses_upper_bounds(){
        let vars=[v("a",1.0,0.1,0.2),v("b",1.0,0.1,0.3)];
        let r=allocate_rss_budget(&vars,1.0).unwrap();
        assert_eq!(r.half_tolerances_mm[0].1,0.2);
        assert_eq!(r.half_tolerances_mm[1].1,0.3);
    }
    #[test]
    fn zero_sensitivity_gets_max_tolerance(){
        let mut vars=[v("a",1.0,0.01,0.2),v("b",1.0,0.01,1.0)];
        vars[1].sensitivity=0.0;
        let r=allocate_rss_budget(&vars,0.1).unwrap();
        assert_eq!(r.half_tolerances_mm[1].1,1.0);
    }
}
