//! Exact linear-model joint radial-zone versus affine allowance over box
//! variables. Numerical angular envelope, not an ISO/ASME interpretation.
use std::f64::consts::TAU;
/// Maximize 2||nominal + J x|| - (allowance0 + coefficient·x).
/// Partition support-direction circle at generator sign changes; maximize
/// the resulting sinusoid on every interval. Preserves size/position dependence.
pub fn worst_excess(nominal:[f64;2],rows:[&[f64];2],allowance0:f64,coefficient:&[f64],bounds:&[(f64,f64)])->Result<f64,String>{
    let n=bounds.len();
    if n==0||n>128||coefficient.len()!=n||rows.iter().any(|r|r.len()!=n)||
        nominal.iter().chain(coefficient).chain(rows.iter().flat_map(|r|r.iter())).any(|v|!v.is_finite())||
        !allowance0.is_finite()||bounds.iter().any(|(l,h)|!l.is_finite()||!h.is_finite()||l>h){return Err("invalid affine zone input".into())}
    let mut events=vec![0.,TAU];
    let mut scale=2.*(nominal[0].abs()+nominal[1].abs())+allowance0.abs();
    for i in 0..n{
        let r=2.*rows[0][i].hypot(rows[1][i]);
        if !r.is_finite(){return Err("affine zone generator overflow".into())}
        scale+=(r+coefficient[i].abs())*bounds[i].0.abs().max(bounds[i].1.abs());
        if r>0.&&coefficient[i].abs()<r{
            let a=rows[1][i].atan2(rows[0][i]);let b=(coefficient[i]/r).acos();
            events.push((a+b).rem_euclid(TAU));events.push((a-b).rem_euclid(TAU));
        }
    }
    if !scale.is_finite(){return Err("affine zone arithmetic overflow".into())}
    events.sort_by(f64::total_cmp);events.dedup();
    let mut best=f64::NEG_INFINITY;
    let support=|theta:f64|{
        let(c,s)=(theta.cos(),theta.sin());
        let mut value=2.*(nominal[0]*c+nominal[1]*s)-allowance0;
        for i in 0..n{let a=2.*(rows[0][i]*c+rows[1][i]*s)-coefficient[i];value+=(a*bounds[i].0).max(a*bounds[i].1);}value
    };
    for w in events.windows(2){
        let mid=(w[0]+w[1])/2.;let(c,s)=(mid.cos(),mid.sin());
        let mut v=nominal;
        for i in 0..n{
            let r=2.*rows[0][i].hypot(rows[1][i]);
            let x=if coefficient[i]>=r{bounds[i].0}else if coefficient[i]<=-r{bounds[i].1}else if 2.*(rows[0][i]*c+rows[1][i]*s)-coefficient[i]>=0.{bounds[i].1}else{bounds[i].0};
            v[0]+=rows[0][i]*x;v[1]+=rows[1][i]*x;
        }
        best=best.max(support(w[0])).max(support(w[1]));
        let a=v[1].atan2(v[0]).rem_euclid(TAU);
        if a>=w[0]&&a<=w[1]{best=best.max(support(a));}
    }
    let result=best+1024.*f64::EPSILON*scale;
    if !result.is_finite(){return Err("affine zone excess overflow".into())}Ok(result)
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn agrees_with_vertex_enumeration(){
        let n=[0.1,0.2];let x=[1.,-0.3,0.5];let y=[0.2,2.,-1.];let c=[0.4,-0.2,0.3];
        let b=[(-0.3,0.1),(-0.2,0.4),(-0.2,0.3)];let mut best=f64::NEG_INFINITY;
        for k in 0..8{let mut p:[f64;2]=n;let mut a=0.3;for i in 0..3{let v=if k&(1<<i)==0{b[i].0}else{b[i].1};p[0]+=x[i]*v;p[1]+=y[i]*v;a+=c[i]*v;}
            best=best.max(2.*p[0].hypot(p[1])-a);}
        let r=worst_excess(n,[&x,&y],0.3,&c,&b).unwrap();assert!(r>=best-1e-12&&(r-best).abs()<1e-10);
    }
    #[test]fn dependent_bonus_not_independent_extrema(){
        let r=worst_excess([0.1,0.],[&[1.],&[0.]],0.2,&[2.],&[(0.,0.1)]).unwrap();
        assert!(r.abs()<1e-10);
    }
    #[test]fn invalid_and_constant(){
        assert!(worst_excess([0.;2],[&[0.],&[0.]],0.,&[0.],&[(1.,-1.)]).is_err());
        assert!((worst_excess([0.;2],[&[0.],&[0.]],0.2,&[0.],&[(0.,1.)]).unwrap()+0.2).abs()<1e-12);
    }
}
