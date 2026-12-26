//! Exact-in-linear-model 2D radial worst-case over a bounded scalar interval
//! box, preserving shared variable correlation instead of combining independent
//! component extrema. Output is a numerical estimate, not directed rounding.
pub fn radial(nominal:[f64;2],rows:[&[f64];2],bounds:&[(f64,f64)])->Result<f64,String>{
    if bounds.is_empty()||bounds.len()>128||rows.iter().any(|r|r.len()!=bounds.len())||
        nominal.iter().any(|x|!x.is_finite())||rows.iter().flat_map(|r|r.iter()).any(|x|!x.is_finite()){
        return Err("invalid radial zone dimensions".into())
    }
    let mut center=nominal;let mut g=Vec::new();
    for (i,&(l,h)) in bounds.iter().enumerate(){
        if !l.is_finite()||!h.is_finite()||l>h{return Err("invalid radial input interval".into())}
        let m=l/2.+h/2.;let w=h/2.-l/2.;
        for j in 0..2{center[j]+=rows[j][i]*m;}
        let mut v=[rows[0][i]*w,rows[1][i]*w];
        if v.iter().any(|x|!x.is_finite()){return Err("radial generator overflow".into())}
        if v==[0.;2]{continue}
        if v[1]<0.||(v[1]==0.&&v[0]<0.){v=v.map(|x|-x);}
        g.push(v);
    }
    g.sort_by(|a,b|a[1].atan2(a[0]).total_cmp(&b[1].atan2(b[0])));
    // The Minkowski sum of intervals is a zonotope. Its boundary is
    // traversed by sorting the unoriented generator vectors by angle.
    let mut p=center;let mut scale=center[0].abs()+center[1].abs();
    for v in &g{p[0]-=v[0];p[1]-=v[1];scale+=v[0].abs()+v[1].abs();}
    let mut best=p[0].hypot(p[1]);
    for sign in [1.,-1.]{for v in &g{p[0]+=sign*2.*v[0];p[1]+=sign*2.*v[1];best=best.max(p[0].hypot(p[1]));}}
    let upper=best+512.*f64::EPSILON*scale;
    if !upper.is_finite(){return Err("radial zone arithmetic overflow".into())}Ok(upper)
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn shared_interval_not_rectangle(){
        let r=radial([0.;2],[&[1.,1.],&[1.,-1.]],&[(-1.,1.),(-1.,1.)]).unwrap();
        assert!(r>=2.&&(r-2.).abs()<1e-10);
    }
    #[test]fn matches_brute_force(){
        let x=[1.,-2.,0.3,4.];let y=[-0.4,2.,-3.,0.5];let b=[(-0.5,0.3),(-0.2,0.8),(0.,0.4),(-0.1,0.1)];
        let n:[f64;2]=[0.3,-0.5];let mut best=0.0_f64;
        for k in 0..16{let mut p=n;for i in 0..4{let v=if k&(1<<i)==0{b[i].0}else{b[i].1};p[0]+=x[i]*v;p[1]+=y[i]*v;}best=best.max(p[0].hypot(p[1]));}
        let r=radial(n,[&x,&y],&b).unwrap();assert!(r+1e-12>=best&&(r-best).abs()<1e-10);
    }
    #[test]fn zero_and_invalid(){
        assert_eq!(radial([0.;2],[&[0.],&[0.]],&[(-1.,1.)]).unwrap(),0.);
        assert!(radial([0.;2],[&[0.],&[0.]],&[(1.,-1.)]).is_err());
    }
}
