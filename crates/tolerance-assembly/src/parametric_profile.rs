//! Conservative rectangular cover normal-displacement enclosure.
//! This is a conditional engineering model, not a GD&T datum simulator.
use serde::{Serialize,Deserialize};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric};
type V=[f64;3];
fn sub(a:V,b:V)->V{[a[0]-b[0],a[1]-b[1],a[2]-b[2]]}
fn cross(a:V,b:V)->V{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn norm(a:V)->f64{a[0].hypot(a[1]).hypot(a[2])}
fn valid(r:[f64;2])->bool{r[0].is_finite()&&r[1].is_finite()&&r[0]<=r[1]}
fn amp(r:[f64;2])->f64{r[0].abs().max(r[1].abs())}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub document_key:String,
    pub reviewer:String,
    pub checks:Vec<Check>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Check {
    pub id:String,
    pub face:FaceKey,
    pub pivot_mm:V,
    /// Independent enclosing intervals for the relative displacement of the nominal surface.
    pub translation_mm:[[f64;2];3],
    pub rotation_vector_rad:[[f64;2];3],
    /// Explicit uniform bound on additional signed displacement along nominal normals.
    pub form_mm:[f64;2],
    pub form_evidence:String,
    pub allowed_mm:[f64;2],
    /// Number of subdivisions in each UV direction.
    pub divisions:[usize;2],
}
#[derive(Clone,Debug,Serialize)]
pub struct FaceReport {
    pub id:String,
    pub face:FaceKey,
    pub occt_tshape_id:u64,
    pub trim_evidence:String,
    pub form_evidence:String,
    pub regularity_evidence:Option<String>,
    pub retained_uv_cells:usize,
    pub excluded_uv_cells:usize,
    pub linear_trim_evidence:Option<String>,
    pub sampled_linear_mm:[f64;2],
    pub continuous_remainder_mm:f64,
    pub finite_rotation_remainder_mm:f64,
    pub geometric_error_mm:f64,
    pub envelope_mm:[f64;2],
    pub allowed_mm:[f64;2],
    /// False means not enclosed on the evaluated rectangle, not necessarily a physical failure (especially for conservative covers).
    pub enclosed:bool,
}
#[derive(Clone,Debug,Serialize)]
pub struct Report {
    pub document_key:String,
    pub reviewer:String,
    pub basis:&'static str,
    pub all_enclosed:bool,
    pub faces:Vec<FaceReport>,
}
fn linear(c:V,r:[[f64;2];3])->[f64;2]{
    let mut b=[0.0;2];
    for i in 0..3{
        let a=c[i]*r[i][0]; let z=c[i]*r[i][1];
        b[0]+=a.min(z); b[1]+=a.max(z);
    }
    b
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    if s.document_key!=exchange.document_key||s.reviewer.trim().is_empty()||s.checks.is_empty()||s.checks.len()>1024 {
        return Err("profile scenario revision, reviewer or check count invalid".into())
    }
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let mut ids=std::collections::HashSet::new();
    let mut faces=Vec::new();
    let mut total_nodes=0usize;
    for c in &s.checks {
        if c.id.trim().is_empty()||!ids.insert(&c.id)||c.form_evidence.trim().is_empty()||
            !c.pivot_mm.iter().all(|x|x.is_finite())||!c.translation_mm.iter().copied().all(valid)||
            !c.rotation_vector_rad.iter().copied().all(valid)||!valid(c.form_mm)||!valid(c.allowed_mm)||
            !c.divisions.iter().all(|n|*n>=1&&*n<=512) {
            return Err(format!("invalid profile check {}",c.id))
        }
        total_nodes+=(c.divisions[0]+1)*(c.divisions[1]+1);
        if total_nodes>1_000_000 {return Err("profile node budget exceeded".into())}
        let p=patches.iter().find(|p|p.key==c.face).ok_or_else(||format!("{}: no verified parametric face",c.id))?;
        let [nu,nv]=c.divisions;
        let [u0,u1]=p.patch.u; let [v0,v1]=p.patch.v;
        let b=p.bounds();
        let du=(u1-u0)/(2.0*nu as f64); let dv=(v1-v0)/(2.0*nv as f64);
        let spatial=b.point[0]*du+b.point[1]*dv;
        let normal=(b.normal[0]*du+b.normal[1]*dv).min(2.0);
        let t=norm(c.translation_mm.map(amp));
        let w=norm(c.rotation_vector_rad.map(amp));
        let mut lever=0.0_f64;
        let mut lo=f64::INFINITY; let mut hi=f64::NEG_INFINITY;
        let mut retained=0usize;let mut excluded=0usize;
        let grid=|lo:f64,hi:f64,i:usize,n:usize|if i==n{hi}else{lo+(hi-lo)*(i as f64/n as f64)};
        for i in 0..nu {for j in 0..nv{
            let ur=[grid(u0,u1,i,nu),grid(u0,u1,i+1,nu)];
            let vr=[grid(v0,v1,j,nv),grid(v0,v1,j+1,nv)];
            if p.patch.trim_domain.as_ref().is_some_and(|d|!d.keep_cell(ur,vr)){
                excluded+=1;continue
            }
            retained+=1;
            let u=ur[0]+(ur[1]-ur[0])*0.5;
            let v=vr[0]+(vr[1]-vr[0])*0.5;
            let q=p.sample(u,v).map_err(|e|format!("{}: {e:?}",c.id))?;
            let r=sub(q.point_mm,c.pivot_mm);
            lever=lever.max(norm(r));
            let a=linear(q.normal,c.translation_mm);
            let z=linear(cross(r,q.normal),c.rotation_vector_rad);
            lo=lo.min(a[0]+z[0]); hi=hi.max(a[1]+z[1]);
        }}
        if retained==0{return Err(format!("{}: no cells in reviewed UV domain",c.id))}
        // Each retained cell center distance implies |P-Pnode|<=spatial and |N-Nnode|<=normal.
        // |N·(T+W×r)-Nnode·(T+W×rnode)| <= normal*(|T|+|W|*|rnode|)+|W|*spatial.
        let continuous=normal*(t+w*lever)+w*spatial;
        // Taylor integral remainder for exp([W]x): <= |W|²|r|/2.
        let finite=0.5*w*w*(lever+spatial);
        let error=p.geometric_error_mm;
        let padding=continuous+finite+error;
        let envelope=[lo+c.form_mm[0]-padding,hi+c.form_mm[1]+padding];
        if ![lo,hi,continuous,finite,error,envelope[0],envelope[1]].iter().all(|x|x.is_finite()){
            return Err(format!("{}: non-finite envelope",c.id))
        }
        faces.push(FaceReport{id:c.id.clone(),face:c.face.clone(),occt_tshape_id:p.occt_tshape_id,
            trim_evidence:p.patch.trim_evidence.clone(),form_evidence:c.form_evidence.clone(),
            regularity_evidence:match &p.patch.surface {parametric::Surface::Nurbs{data}=>Some(data.regularity_evidence.clone()),_=>None},
            retained_uv_cells:retained,excluded_uv_cells:excluded,
            linear_trim_evidence:p.patch.trim_domain.as_ref().map(|d|d.evidence.clone()),
            sampled_linear_mm:[lo,hi],continuous_remainder_mm:continuous,finite_rotation_remainder_mm:finite,
            geometric_error_mm:error,envelope_mm:envelope,allowed_mm:c.allowed_mm,
            enclosed:envelope[0]>=c.allowed_mm[0]&&envelope[1]<=c.allowed_mm[1]});
    }
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),
        basis:"Conditional nominal-normal displacement; reviewed enclosing UV cover or linear-wire cell exclusion assertion; NURBS regularity and normal derivative certificate conditional; box motion; uniform reviewed form bound; geometric error treated as additive normal offset; no datum fit, normal uncertainty, nearest-surface distance or certified floating-point rounding",
        all_enclosed:faces.iter().all(|f|f.enclosed),faces})
}
