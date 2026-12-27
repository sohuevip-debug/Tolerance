//! Conservative rectangular cover normal-displacement enclosure.
//! This is a conditional engineering model, not a GD&T datum simulator.
use serde::{Serialize,Deserialize};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric,trim_domain::CellClass};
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
    pub adaptive:Option<Adaptive>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Adaptive {
    pub max_depth:u8,
    pub target_continuous_mm:f64,
    pub refine_boundary:bool,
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
    pub subdivided_uv_cells:usize,
    pub curved_trim:bool,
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
        let p=patches.iter().find(|p|p.key==c.face).ok_or_else(||format!("{}: no verified parametric face",c.id))?;
        let [nu,nv]=c.divisions;
        let [u0,u1]=p.patch.u; let [v0,v1]=p.patch.v;
        let b=p.bounds();
        if b.point.iter().chain(b.normal.iter()).any(|v|!v.is_finite()||*v<0.0){return Err("invalid patch derivative bounds".into())}
        let t=norm(c.translation_mm.map(amp));
        let w=norm(c.rotation_vector_rad.map(amp));
        let mut lo=f64::INFINITY; let mut hi=f64::NEG_INFINITY;
        let mut envelope=[f64::INFINITY,f64::NEG_INFINITY];
        let mut continuous=0.0_f64;let mut finite=0.0_f64;
        let error=p.geometric_error_mm;
        let mut retained=0usize;let mut excluded=0usize;let mut subdivided=0usize;
        let grid=|lo:f64,hi:f64,i:usize,n:usize|if i==n{hi}else{lo+(hi-lo)*(i as f64/n as f64)};
        let mut stack=Vec::new();
        for i in 0..nu {for j in 0..nv{
            stack.push(([grid(u0,u1,i,nu),grid(u0,u1,i+1,nu)],
                        [grid(v0,v1,j,nv),grid(v0,v1,j+1,nv)],0u8));
        }}
        while let Some((ur,vr,depth))=stack.pop(){
            total_nodes+=1;
            if total_nodes>1_000_000{return Err("profile cell visit budget exceeded".into())}
            let class=p.patch.trim_domain.as_ref().map_or(CellClass::Inside,|d|d.classify_cell(ur,vr));
            if class==CellClass::Outside{excluded+=1;continue}
            let u=ur[0]+(ur[1]-ur[0])*0.5;
            let v=vr[0]+(vr[1]-vr[0])*0.5;
            let q=p.sample(u,v).map_err(|e|format!("{}: {e:?}",c.id))?;
            let r=sub(q.point_mm,c.pivot_mm);
            let lever=norm(r);
            let du=(u-ur[0]).max(ur[1]-u);let dv=(v-vr[0]).max(vr[1]-v);
            let spatial=b.point[0]*du+b.point[1]*dv;
            let normal=(b.normal[0]*du+b.normal[1]*dv).min(2.0);
            // Bound every point in the retained UV cell from its center.
            let rem=normal*(t+w*lever)+w*spatial;
            let rot=0.5*w*w*(lever+spatial);
            if !rem.is_finite()||!rot.is_finite(){return Err("non-finite local profile bounds".into())}
            if c.adaptive.as_ref().is_some_and(|a|depth<a.max_depth&&
                (rem>a.target_continuous_mm||(a.refine_boundary&&class==CellClass::Boundary)))&&
                u>ur[0]&&u<ur[1]&&v>vr[0]&&v<vr[1]{
                for a in [[ur[0],u],[u,ur[1]]]{for b in [[vr[0],v],[v,vr[1]]]{stack.push((a,b,depth+1));}}
                subdivided+=1;continue
            }
            retained+=1;
            let a=linear(q.normal,c.translation_mm);
            let z=linear(cross(r,q.normal),c.rotation_vector_rad);
            let low=a[0]+z[0];let high=a[1]+z[1];
            let pad=rem+rot+error;
            let cell=[low+c.form_mm[0]-pad,high+c.form_mm[1]+pad];
            if ![low,high,cell[0],cell[1]].iter().all(|x|x.is_finite()){return Err(format!("{}: non-finite envelope",c.id))}
            lo=lo.min(low);hi=hi.max(high);
            continuous=continuous.max(rem);finite=finite.max(rot);
            envelope[0]=envelope[0].min(cell[0]);envelope[1]=envelope[1].max(cell[1]);
        }
        if retained==0{return Err(format!("{}: no cells in reviewed UV domain",c.id))}
        faces.push(FaceReport{id:c.id.clone(),face:c.face.clone(),occt_tshape_id:p.occt_tshape_id,
            trim_evidence:p.patch.trim_evidence.clone(),form_evidence:c.form_evidence.clone(),
            regularity_evidence:match &p.patch.surface {parametric::Surface::Nurbs{data}=>Some(data.regularity_evidence.clone()),_=>None},
            retained_uv_cells:retained,excluded_uv_cells:excluded,subdivided_uv_cells:subdivided,
            curved_trim:p.patch.trim_domain.as_ref().is_some_and(|d|!d.boundary_boxes.is_empty()),
            linear_trim_evidence:p.patch.trim_domain.as_ref().map(|d|d.evidence.clone()),
            sampled_linear_mm:[lo,hi],continuous_remainder_mm:continuous,finite_rotation_remainder_mm:finite,
            geometric_error_mm:error,envelope_mm:envelope,allowed_mm:c.allowed_mm,
            enclosed:envelope[0]>=c.allowed_mm[0]&&envelope[1]<=c.allowed_mm[1]});
    }
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),
        basis:"Conditional nominal-normal displacement; reviewed enclosing UV cover or reviewed wire cell exclusion assertion with adaptive boundary boxes; NURBS regularity and normal derivative certificate conditional; box motion; uniform reviewed form bound; geometric error treated as additive normal offset; no datum fit, normal uncertainty, nearest-surface distance or certified floating-point rounding",
        all_enclosed:faces.iter().all(|f|f.enclosed),faces})
}
