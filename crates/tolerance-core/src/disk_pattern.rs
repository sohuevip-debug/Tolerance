//! Numerical two-dimensional common-translation feasibility/minimax solver.
//! A bounded shift must belong to all disks. This is not a GD&T standards
//! interpretation; caller supplies explicit observed errors and allowances.
pub type P=[f64;2];
#[derive(Clone,Copy,Debug)]
pub struct Disk{pub center:P,pub radius:f64}
#[derive(Debug)]
pub struct Solution{
    pub shift:P,
    pub maximum_radial_excess:f64,
    pub search_lower_estimate:f64,
    pub numerical_band:f64,
}
fn delta(a:P,b:P)->P{[a[0]-b[0],a[1]-b[1]]}
fn norm(a:P)->f64{a[0].hypot(a[1])}
fn excess(p:P,ds:&[Disk])->f64{
    ds.iter().map(|d|norm(delta(p,d.center))-d.radius).fold(f64::NEG_INFINITY,f64::max)
}
fn clamp_shift(p:P,cap:f64)->P{
    let n=norm(p);
    if n>cap{p.map(|x|x/n*cap)}else{p}
}
/// If a disk intersection is nonempty, it contains a disk center or a
/// boundary intersection (including tangent/zero-radius degeneracies).
/// Numerical candidates are checked against every original disk.
fn witness(ds:&[Disk],cap:f64,slack:f64,eps:f64)->Option<P>{
    let mut disks=Vec::with_capacity(ds.len()+1);
    disks.push(Disk{center:[0.;2],radius:cap});
    for d in ds{
        let radius=d.radius+slack;
        if radius< -eps{return None}
        disks.push(Disk{center:d.center,radius:radius.max(0.)});
    }
    let valid=|p:P|->Option<P>{
        if p.iter().any(|x|!x.is_finite()){return None}
        let p=clamp_shift(p,cap);
        (disks.iter().all(|d|norm(delta(p,d.center))<=d.radius+eps)).then_some(p)
    };
    for d in &disks{if let Some(p)=valid(d.center){return Some(p)}}
    for (i,a) in disks.iter().enumerate(){for b in &disks[i+1..]{
        let p=delta(b.center,a.center);let d=norm(p);
        if d==0.||d>a.radius+b.radius+eps||d<(a.radius-b.radius).abs()-eps{continue}
        let u=p.map(|x|x/d);
        // Product form avoids subtracting almost equal squared radii.
        let x=0.5*(d+(a.radius-b.radius)*(a.radius+b.radius)/d);
        if !x.is_finite(){continue}
        let h2=(a.radius-x)*(a.radius+x);
        if h2 < -eps*(a.radius+x.abs()+eps){continue}
        let h=h2.max(0.).sqrt();
        let center=[a.center[0]+x*u[0],a.center[1]+x*u[1]];
        for sign in [-1.,1.]{let q=[center[0]-sign*h*u[1],center[1]+sign*h*u[0]];
            if let Some(q)=valid(q){return Some(q)}
        }
    }}
    None
}
/// Minimize max(distance(shift, center)-radius) over |shift| <= cap.
/// Upper value is recomputed at a bounded witness, lower is a numerical
/// search estimate, not an interval-arithmetic certificate.
pub fn minimize(ds:&[Disk],cap:f64)->Result<Solution,String>{
    if ds.is_empty()||ds.len()>64||!cap.is_finite()||cap<0.||cap>1e9||
        ds.iter().any(|d|!d.radius.is_finite()||d.radius<0.||d.radius>1e9||d.center.iter().any(|x|!x.is_finite()||x.abs()>1e9)){
        return Err("invalid disk pattern domain or budget".into())
    }
    let scale=ds.iter().map(|d|norm(d.center).max(d.radius)).fold(cap.max(1.),f64::max);
    let eps=(1024.*f64::EPSILON*scale).max(1e-12);
    let mut best=[0.;2];let mut upper=excess(best,ds);
    let mut lower=ds.iter().map(|d|-d.radius).fold(f64::NEG_INFINITY,f64::max);
    if cap==0.{return Ok(Solution{shift:best,maximum_radial_excess:upper,search_lower_estimate:upper,numerical_band:eps})}
    for _ in 0..64{
        if upper-lower<=4.*eps{break}
        let mid=lower/2.+upper/2.;
        if let Some(p)=witness(ds,cap,mid,eps){
            let value=excess(p,ds);
            if value<upper{best=p;upper=value}
            if value>mid+eps{break}
            if upper-mid<=eps&&mid-lower<=4.*eps{break}
        }else{lower=mid;}
    }
    if !upper.is_finite()||!lower.is_finite()||norm(best)>cap+eps{return Err("disk minimax numerical failure".into())}
    Ok(Solution{shift:best,maximum_radial_excess:upper,search_lower_estimate:lower,numerical_band:eps})
}

/// Mathematical lower bound in exact arithmetic: cap, pair separation, and
/// supporting-plane dual convex combinations. Floating-point guard is not
/// directed rounding; callers must retain a numerical boundary band.
pub fn analytic_lower(ds:&[Disk],cap:f64,witness:P,band:f64)->Result<f64,String>{
    if ds.is_empty()||ds.len()>64||!cap.is_finite()||cap<0.||!band.is_finite()||band<0.||
        witness.iter().any(|v|!v.is_finite())||
        ds.iter().any(|d|!d.radius.is_finite()||d.radius<0.||d.center.iter().any(|v|!v.is_finite())){
        return Err("invalid disk lower bound input".into())
    }
    let mut lower=f64::NEG_INFINITY;
    for (i,a) in ds.iter().enumerate(){
        lower=lower.max(-a.radius).max(norm(a.center)-cap-a.radius);
        for b in &ds[i+1..]{
            lower=lower.max((norm(delta(a.center,b.center))-a.radius-b.radius)/2.);
        }
    }
    let mut support:Vec<(P,f64)>=ds.iter().map(|d|{
        let diff=delta(witness,d.center);let len=norm(diff);
        let g=if len>0.{diff.map(|x|x/len)}else{[0.;2]};
        (g,len-d.radius)
    }).collect();
    support.sort_by(|a,b|b.1.total_cmp(&a.1));support.truncate(8);
    let dual=|g:P,value:f64|value-g[0]*witness[0]-g[1]*witness[1]-cap*norm(g);
    let cross=|a:P,b:P|a[0]*b[1]-a[1]*b[0];
    for (i,(a,va)) in support.iter().enumerate(){
        lower=lower.max(dual(*a,*va));
        for (j,(b,vb)) in support.iter().enumerate().skip(i+1){
            lower=lower.max(dual([(a[0]+b[0])/2.,(a[1]+b[1])/2.],(va+vb)/2.));
            for (c,vc) in support.iter().skip(j+1){
                let denom=cross(delta(*b,*a),delta(*c,*a));
                if denom.abs()<=1e-12{continue}
                let wa=cross(*b,*c)/denom;let wb=cross(*c,*a)/denom;let wc=cross(*a,*b)/denom;
                if [wa,wb,wc].iter().any(|w|!w.is_finite()||*w<0.){continue}
                let sum=wa+wb+wc;if sum<=0.{continue}
                let w=[wa/sum,wb/sum,wc/sum];
                let g=[w[0]*a[0]+w[1]*b[0]+w[2]*c[0],w[0]*a[1]+w[1]*b[1]+w[2]*c[1]];
                lower=lower.max(dual(g,w[0]*va+w[1]*vb+w[2]*vc));
            }
        }
    }
    let result=lower-4.*band;
    if !result.is_finite(){return Err("disk lower bound arithmetic overflow".into())}Ok(result)
}
