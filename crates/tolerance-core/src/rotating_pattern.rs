//! Bounded common planar rotation plus translation for a pattern of observed
//! axis endpoints. Exact trigonometric motion; bounded numerical global
//! angular search with Lipschitz lower estimates, never independent hole shifts.
use crate::disk_pattern::{self,Disk,P};
#[derive(Clone,Copy,Debug)]
pub struct Endpoint{
    /// Nominal station center relative to the reviewed rotation pivot.
    pub nominal_from_pivot:P,
    /// Observed minus nominal station center before the shared pose.
    pub residual:P,
    pub radius:f64,
}
#[derive(Debug)]
pub struct Solution{
    pub angle_rad:f64,pub shift:P,pub maximum_radial_excess:f64,
    pub global_lower_estimate:f64,pub numerical_band:f64,
    pub angle_evaluations:usize,pub remaining_intervals:usize,pub requested_gap_mm:f64,
    pub gap_reached:bool,
}
pub fn displacement(p:P,theta:f64)->P{
    // R(theta)*p-p; stable cosine-minus-one for very small angles.
    let s=theta.sin();let c=-2.*(theta/2.).sin().powi(2);
    [c*p[0]-s*p[1],s*p[0]+c*p[1]]
}
fn disks(endpoints:&[Endpoint],theta:f64)->Vec<Disk>{
    endpoints.iter().map(|e|{let d=displacement(e.nominal_from_pivot,theta);
        Disk{center:[e.residual[0]-d[0],e.residual[1]-d[1]],radius:e.radius}
    }).collect()
}
struct Sample{theta:f64,shift:P,upper:f64,lower:f64,band:f64}
struct Interval{lo:f64,hi:f64,lower:f64}
pub fn minimize(endpoints:&[Endpoint],cap:f64,max_angle:f64,gap:f64,max_evals:usize)->Result<Solution,String>{
    if endpoints.is_empty()||endpoints.len()>64||!cap.is_finite()||cap<0.||cap>1e9||
        !max_angle.is_finite()||!(0.0..=std::f64::consts::PI).contains(&max_angle)||
        !gap.is_finite()||gap<=0.||gap>1e3||max_evals==0||max_evals>129||
        endpoints.iter().any(|e|!e.radius.is_finite()||e.radius<0.||e.radius>1e9||
            e.nominal_from_pivot.iter().chain(&e.residual).any(|v|!v.is_finite()||v.abs()>1e9)){
        return Err("invalid shared rotation domain or search budget".into())
    }
    let lipschitz=endpoints.iter().map(|e|e.nominal_from_pivot[0].hypot(e.nominal_from_pivot[1])).fold(0.0_f64,f64::max);
    let scale=endpoints.iter().map(|e|e.residual[0].hypot(e.residual[1]).max(e.radius)).fold(lipschitz.max(cap).max(1.),f64::max);
    let numeric=(4096.*f64::EPSILON*scale).max(1e-12);
    let sample=|theta:f64|->Result<Sample,String>{
        let ds=disks(endpoints,theta);
        let r=disk_pattern::minimize(&ds,cap)?;
        let band=numeric.max(r.numerical_band);
        let lower=disk_pattern::analytic_lower(&ds,cap,r.shift,band)?.min(r.maximum_radial_excess);
        Ok(Sample{theta,shift:r.shift,upper:r.maximum_radial_excess,lower,band})
    };
    let mut best=sample(0.)?;let mut evaluations=1;
    let mut band=best.band;
    let mut intervals=vec![Interval{lo:-max_angle,hi:max_angle,lower:best.lower-lipschitz*max_angle-band}];
    // For fixed translation and any endpoint, its norm changes by at most
    // |nominal-pivot|*|delta angle|. Minimizing over the same shift disk
    // preserves that Lipschitz constant for the optimum value.
    while evaluations+2<=max_evals{
        let Some((index,cell))=intervals.iter().enumerate().min_by(|a,b|a.1.lower.total_cmp(&b.1.lower))else{break};
        if best.upper-cell.lower<=gap.max(8.*band)||cell.hi<=cell.lo{break}
        let cell=intervals.swap_remove(index);let mid=cell.lo/2.+cell.hi/2.;
        if mid<=cell.lo||mid>=cell.hi{intervals.push(cell);break}
        for (lo,hi) in [(cell.lo,mid),(mid,cell.hi)]{
            let theta=lo/2.+hi/2.;let s=sample(theta)?;evaluations+=1;band=band.max(s.band);
            let lower=(s.lower-lipschitz*(hi-lo)/2.-band).max(cell.lower);
            intervals.push(Interval{lo,hi,lower});
            if s.upper<best.upper{best=s;}
        }
    }
    let lower=intervals.iter().map(|i|i.lower).fold(best.upper,f64::min);
    if !lower.is_finite()||!best.upper.is_finite(){return Err("shared rotation search overflow".into())}
    Ok(Solution{angle_rad:best.theta,shift:best.shift,maximum_radial_excess:best.upper,global_lower_estimate:lower,
        numerical_band:band,angle_evaluations:evaluations,remaining_intervals:intervals.len(),requested_gap_mm:gap,gap_reached:best.upper-lower<=gap})
}
