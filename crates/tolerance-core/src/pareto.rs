//! Deterministic finite-design Pareto ranking; no stochastic or continuous
//! optimality claim. Quality intervals are scenario outcome bounds, not
//! confidence intervals.
#[derive(Debug,Clone,Copy)]
pub struct Point{pub cost:f64,pub lower_pass:f64,pub upper_pass:f64}
pub struct Fronts{
    /// Non-dominated on attempt cost and conservative verified-pass fraction.
    pub conservative:Vec<usize>,
    /// Not definitely dominated, treating unresolved quality as an interval.
    pub possibly_efficient:Vec<usize>,
}
pub fn fronts(points:&[Point])->Result<Fronts,String>{
    if points.is_empty()||points.len()>256||points.iter().any(|p|!p.cost.is_finite()||p.cost<0.||
        !p.lower_pass.is_finite()||!p.upper_pass.is_finite()||p.lower_pass<0.||p.upper_pass>1.||p.lower_pass>p.upper_pass){
        return Err("invalid finite Pareto points".into())
    }
    let mut conservative=Vec::new();let mut possible=Vec::new();
    for (i,p) in points.iter().enumerate(){
        let dominated=points.iter().enumerate().any(|(j,q)|i!=j&&q.cost<=p.cost&&q.lower_pass>=p.lower_pass&&
            (q.cost<p.cost||q.lower_pass>p.lower_pass));
        let definite=points.iter().enumerate().any(|(j,q)|i!=j&&q.cost<=p.cost&&q.lower_pass>=p.upper_pass&&
            (q.cost<p.cost||q.lower_pass>p.upper_pass));
        if !dominated{conservative.push(i)}
        if !definite{possible.push(i)}
    }
    Ok(Fronts{conservative,possibly_efficient:possible})
}
/// Paired scenario outcomes: +1 pass, 0 reject, -1 unresolved. The delta
/// interval preserves identical record indices rather than treating designs
/// as independent statistical samples.
pub fn paired_delta(base:&[i8],candidate:&[i8])->Result<(usize,usize,usize,[f64;2]),String>{
    if base.is_empty()||base.len()!=candidate.len()||base.iter().chain(candidate).any(|x|!(-1..=1).contains(x)){
        return Err("invalid paired outcome records".into())
    }
    let (mut improved,mut degraded,mut unknown)=(0,0,0);
    let (mut lo,mut hi)=(0i64,0i64);
    for (&a,&b) in base.iter().zip(candidate){
        if a<0||b<0{unknown+=1;}
        else if b>a{improved+=1;}else if b<a{degraded+=1;}
        let interval=|x:i8|if x<0{(0,1)}else{(x as i64,x as i64)};
        let (al,ah)=interval(a);let(bl,bh)=interval(b);
        lo+=bl-ah;hi+=bh-al;
    }
    let n=base.len() as f64;
    Ok((improved,degraded,unknown,[lo as f64/n,hi as f64/n]))
}
