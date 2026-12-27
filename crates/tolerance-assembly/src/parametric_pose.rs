//! Local finite SE(3) solution for reviewed parametric contact correspondences, including bounded UV sliding.
//! Reuses the existing rigid transform and bounded nonlinear least-squares
//! engine. No global feasibility, whole-solid separation or friction claim.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,Sample,WorldPatch},trim_domain::CellClass};
use tolerance_core::bounded_lm;
use crate::{finite_position::{self as pose,Pose},parametric_constraints::{self,ContactKind,Witness},
    parametric_contact::{sub,add,norm,dot},rigid_contact::Part};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Mate{
    pub id:String,pub a:Witness,pub b:Witness,pub kind:ContactKind,
    pub engineering_evidence:String,
    pub max_tangential_mm:f64,pub max_opposition_rad:f64,
    /// Maximum distance for the reviewed local point correspondence.
    pub max_pair_distance_mm:f64,
    /// Optional bounded sliding chart on each reviewed face.
    pub a_sliding:Option<SlidingWindow>,pub b_sliding:Option<SlidingWindow>,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct SlidingWindow{
    pub u:[f64;2],pub v:[f64;2],
    /// Independent engineering/native trim evidence that the ENTIRE window
    /// lies on the physical face, not just on the underlying support.
    pub evidence:String,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,pub source:String,
    pub parts:Vec<Part>,pub mates:Vec<Mate>,
    pub rotation_scale_mm:f64,pub residual_mm:f64,pub max_iterations:usize,
}
#[derive(Debug,Serialize)]
pub struct PartPose{pub occurrence_key:String,pub pose:Pose}
#[derive(Debug,Serialize)]
pub struct MateResult{
    pub id:String,pub a:FaceKey,pub b:FaceKey,
    pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub a_uv:[f64;2],pub b_uv:[f64;2],
    pub a_initial_uv:[f64;2],pub b_initial_uv:[f64;2],
    pub a_sliding:Option<SlidingWindow>,pub b_sliding:Option<SlidingWindow>,
    pub a_window_limit_reached:bool,pub b_window_limit_reached:bool,
    pub a_point_mm:V,pub b_point_mm:V,pub a_normal:V,pub b_normal:V,
    pub signed_gap_mm:f64,pub tangential_offset_mm:f64,pub opposition_error_rad:f64,pub pair_distance_mm:f64,
    pub geometry_error_sum_mm:f64,pub constraints_within_numeric_residual:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub source:String,
    pub parts:Vec<PartPose>,pub mates:Vec<MateResult>,pub solver:bounded_lm::Report,
    pub locally_satisfied:bool,pub status:&'static str,
}
struct SlidingParam{start:usize,lo:[f64;2],hi:[f64;2],scale:[f64;2]}
struct PreparedMate<'a>{mate:&'a Mate,ia:usize,ib:usize,a:Sample,b:Sample,pa:&'a WorldPatch,pb:&'a WorldPatch,
    a_slide:Option<SlidingParam>,b_slide:Option<SlidingParam>,error:f64}
fn finite(v:f64)->bool{v.is_finite()&&v.abs()<=1e12}
fn valid_gap(kind:&ContactKind)->bool{
    match kind{
        ContactKind::Bilateral{allowed_gap_mm:r}=>r.iter().copied().all(finite)&&r[0]<=r[1],
        ContactKind::Unilateral{minimum_gap_mm:v}=>finite(*v),
    }
}
fn violation(kind:&ContactKind,gap:f64)->f64{
    match kind{
        ContactKind::Bilateral{allowed_gap_mm:r}=>(r[0]-gap).max(gap-r[1]).max(0.0),
        ContactKind::Unilateral{minimum_gap_mm:v}=>(v-gap).max(0.0),
    }
}
fn poses(s:&Scenario,x:&[f64])->Result<Vec<Pose>,String>{
    let p:Vec<_>=s.parts.iter().enumerate().map(|(i,p)|Pose{pivot_mm:p.pivot_mm,
        translation_mm:std::array::from_fn(|j|x[6*i+j]),rotation_vector_rad:std::array::from_fn(|j|x[6*i+3+j]/s.rotation_scale_mm)}).collect();
    for v in &p{pose::validate(v)?}
    Ok(p)
}
fn prepare_sliding(p:&WorldPatch,w:&Witness,window:Option<&SlidingWindow>,initial:&mut Vec<f64>,lower:&mut Vec<f64>,upper:&mut Vec<f64>)->Result<Option<SlidingParam>,String>{
    let Some(win)=window else{return Ok(None)};
    let lo=[win.u[0],win.v[0]];let hi=[win.u[1],win.v[1]];
    if win.evidence.trim().is_empty()||!(0..2).all(|j|finite(lo[j])&&finite(hi[j])&&lo[j]<=hi[j]&&lo[j]<=w.uv[j]&&w.uv[j]<=hi[j])||
        lo==hi||lo[0]<p.patch.u[0]||hi[0]>p.patch.u[1]||lo[1]<p.patch.v[0]||hi[1]>p.patch.v[1]{
        return Err("invalid sliding UV window or initial parameter".into())
    }
    // Only reviewer-certified interior windows. If partition evidence is
    // available it must additionally classify the full window as interior.
    if p.patch.trim_domain.as_ref().is_some_and(|d|d.classify_cell(win.u,win.v)!=CellClass::Inside){
        return Err("sliding window crosses or approaches trim boundary".into())
    }
    let b=p.bounds();
    if b.point.iter().any(|v|!v.is_finite()||*v<0.0){return Err("invalid sliding derivative bound".into())}
    let scale:[f64;2]=std::array::from_fn(|j|((hi[j]-lo[j])*b.point[j]).clamp(1e-6,1e6));
    if !scale.iter().all(|v|v.is_finite()){return Err("invalid sliding parameter scale".into())}
    let start=initial.len();
    if start+2>96{return Err("finite pose and sliding variable budget exceeded".into())}
    for j in 0..2{
        let width=hi[j]-lo[j];let active=width>0.0;
        let q=if active{((w.uv[j]-lo[j])/width).clamp(0.0,1.0)*scale[j]}else{0.0};
        initial.push(q);lower.push(0.0);upper.push(if active{scale[j]}else{0.0});
    }
    Ok(Some(SlidingParam{start,lo,hi,scale}))
}
fn current(patch:&WorldPatch,fixed:Sample,w:&Witness,sliding:Option<&SlidingParam>,x:&[f64])->Result<(Sample,[f64;2],bool),String>{
    let Some(slide)=sliding else{return Ok((fixed,w.uv,false))};
    let q=[x[slide.start]/slide.scale[0],x[slide.start+1]/slide.scale[1]];
    if q.iter().any(|v|!v.is_finite()||*v<0.0||*v>1.0){return Err("sliding iterate outside parameter box".into())}
    let uv=std::array::from_fn(|j|if q[j]==1.0{slide.hi[j]}else{slide.lo[j]+(slide.hi[j]-slide.lo[j])*q[j]});
    let at_limit=(0..2).any(|j|slide.lo[j]<slide.hi[j]&&(q[j]<=1e-8||q[j]>=1.0-1e-8));
    let sample=patch.sample(uv[0],uv[1]).map_err(|e|format!("invalid sliding evaluation: {e:?}"))?;
    Ok((sample,uv,at_limit))
}
fn eval(c:&PreparedMate<'_>,p:&[Pose],s:&Scenario,x:&[f64],variation:&impl Fn(&WorldPatch,[f64;2],Sample)->Result<Sample,String>)->Result<(Vec<f64>,MateResult),String>{
    let (sa,ua,la)=current(c.pa,c.a,&c.mate.a,c.a_slide.as_ref(),x)?;
    let (sb,ub,lb)=current(c.pb,c.b,&c.mate.b,c.b_slide.as_ref(),x)?;
    let sa=variation(c.pa,ua,sa)?;let sb=variation(c.pb,ub,sb)?;
    let a=pose::transform(sa.point_mm,&p[c.ia]);let b=pose::transform(sb.point_mm,&p[c.ib]);
    let na=pose::rotate(sa.normal,p[c.ia].rotation_vector_rad);
    let nb=pose::rotate(sb.normal,p[c.ib].rotation_vector_rad);
    let d=sub(b,a);let gap=dot(na,d);let tangent=norm(sub(d,na.map(|x|gap*x)));
    let chord=norm(add(na,nb));let angle=2.0*(chord*0.5).clamp(0.0,1.0).asin();
    let dist=norm(d);
    if ![gap,tangent,chord,angle,dist].iter().copied().all(finite){return Err("nonfinite parametric pose geometry".into())}
    let m=c.mate;
    let residuals=vec![violation(&m.kind,gap),(tangent-m.max_tangential_mm).max(0.0),
        (chord-2.0*(m.max_opposition_rad*0.5).sin()).max(0.0)*s.rotation_scale_mm,
        (dist-m.max_pair_distance_mm).max(0.0)];
    let ok=residuals.iter().all(|x|x.is_finite()&&*x<=s.residual_mm);
    Ok((residuals,MateResult{id:m.id.clone(),a:m.a.face.clone(),b:m.b.face.clone(),
        a_occt_tshape_id:m.a.occt_tshape_id,b_occt_tshape_id:m.b.occt_tshape_id,a_uv:ua,b_uv:ub,
        a_initial_uv:m.a.uv,b_initial_uv:m.b.uv,a_sliding:m.a_sliding.clone(),b_sliding:m.b_sliding.clone(),
        a_window_limit_reached:la,b_window_limit_reached:lb,
        a_point_mm:a,b_point_mm:b,a_normal:na,b_normal:nb,signed_gap_mm:gap,tangential_offset_mm:tangent,opposition_error_rad:angle,
        pair_distance_mm:dist,geometry_error_sum_mm:c.error,constraints_within_numeric_residual:ok}))
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    evaluate_variant(exchange,s,&|_,_,sample|Ok(sample),None)
}
/// Re-solve a shared parametric assembly under explicit manufacturing perturbations.
/// Warm start is a local continuation hint, not a uniqueness assumption.
pub(crate) fn evaluate_variant(exchange:&Exchange,s:&Scenario,variation:&impl Fn(&WorldPatch,[f64;2],Sample)->Result<Sample,String>,warm:Option<&[f64]>)->Result<Report,String>{
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let (prepared,mut initial,lower,upper)=prepare(exchange,s,&patches)?;
    solve_prepared(s,variation,warm,&prepared,&mut initial,&lower,&upper)
}
/// Validate exactly the same inputs as the solver, without running it.
pub(crate) fn validate_scenario(exchange:&Exchange,s:&Scenario)->Result<(),String>{
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    prepare(exchange,s,&patches)?;
    Ok(())
}
fn prepare<'a>(exchange:&Exchange,s:&'a Scenario,patches:&'a [WorldPatch])
    ->Result<(Vec<PreparedMate<'a>>,Vec<f64>,Vec<f64>,Vec<f64>),String>{
    if s.document_key!=exchange.document_key||s.reviewer.trim().is_empty()||s.source.trim().is_empty()||
        !(2..=16).contains(&s.parts.len())||s.mates.is_empty()||s.mates.len()>128||
        !s.rotation_scale_mm.is_finite()||s.rotation_scale_mm<=0.0||s.rotation_scale_mm>1e6||
        !s.residual_mm.is_finite()||s.residual_mm<=0.0||s.residual_mm>0.01||!(1..=200).contains(&s.max_iterations){
        return Err("invalid parametric finite pose scenario".into())
    }
    let mut index=BTreeMap::new();let mut lower=Vec::new();let mut upper=Vec::new();let mut initial=Vec::new();
    let mut fixed=BTreeSet::new();
    for (i,p) in s.parts.iter().enumerate(){
        if index.insert(p.occurrence_key.as_str(),i).is_some()||!patches.iter().any(|f|f.key.occurrence_key==p.occurrence_key)||
            !p.pivot_mm.iter().copied().all(finite)||p.rotation_bounds_rad.iter().flatten().any(|v|!v.is_finite()||v.abs()>1.0) {
            return Err("invalid finite pose part or rotation chart".into())
        }
        initial.extend(p.initial_translation_mm);initial.extend(p.initial_rotation_rad.map(|v|v*s.rotation_scale_mm));
        lower.extend(p.translation_bounds_mm[0]);lower.extend(p.rotation_bounds_rad[0].map(|v|v*s.rotation_scale_mm));
        upper.extend(p.translation_bounds_mm[1]);upper.extend(p.rotation_bounds_rad[1].map(|v|v*s.rotation_scale_mm));
        if p.translation_bounds_mm[0]==p.translation_bounds_mm[1]&&p.rotation_bounds_rad[0]==p.rotation_bounds_rad[1]{fixed.insert(i);}
    }
    if fixed.is_empty()||initial.iter().chain(&lower).chain(&upper).any(|x|!finite(*x))||
        (0..initial.len()).any(|i|lower[i]>upper[i]||initial[i]<lower[i]||initial[i]>upper[i]){
        return Err("finite pose requires bounded initial state and fixed reference".into())
    }
    let mut ids=BTreeSet::new();let mut used=BTreeSet::new();let mut prepared=Vec::new();let mut graph=vec![Vec::new();s.parts.len()];
    for m in &s.mates{
        if m.id.trim().is_empty()||!ids.insert(m.id.as_str())||m.engineering_evidence.trim().is_empty()||
            !valid_gap(&m.kind)||!finite(m.max_tangential_mm)||m.max_tangential_mm<0.0||
            !finite(m.max_pair_distance_mm)||m.max_pair_distance_mm<=0.0||!m.max_opposition_rad.is_finite()||
            m.max_opposition_rad<0.0||m.max_opposition_rad>std::f64::consts::FRAC_PI_2{return Err("invalid finite contact policy".into())}
        let ia=*index.get(m.a.face.occurrence_key.as_str()).ok_or("missing contact body A")?;
        let ib=*index.get(m.b.face.occurrence_key.as_str()).ok_or("missing contact body B")?;
        if ia==ib{return Err("same-body contact".into())}
        let key=|w:&Witness|(w.face.clone(),w.uv.map(|v|if v==0.0{0}else{v.to_bits()}));
        let ka=key(&m.a);let kb=key(&m.b);
        if !used.insert(if ka<=kb{(ka,kb)}else{(kb,ka)}){return Err("duplicate finite correspondence".into())}
        let (pa,a)=parametric_constraints::sample(patches,&m.a)?;
        let (pb,b)=parametric_constraints::sample(patches,&m.b)?;
        graph[ia].push(ib);graph[ib].push(ia);
        let a_slide=prepare_sliding(pa,&m.a,m.a_sliding.as_ref(),&mut initial,&mut lower,&mut upper)?;
        let b_slide=prepare_sliding(pb,&m.b,m.b_sliding.as_ref(),&mut initial,&mut lower,&mut upper)?;
        prepared.push(PreparedMate{mate:m,ia,ib,a,b,pa,pb,a_slide,b_slide,error:pa.geometric_error_mm+pb.geometric_error_mm});
    }
    // Every modeled body component must have an explicit fixed reference.
    let mut reached=fixed.clone();let mut stack:Vec<_>=fixed.iter().copied().collect();
    while let Some(i)=stack.pop(){for &j in &graph[i]{if reached.insert(j){stack.push(j)}}}
    if reached.len()!=s.parts.len(){return Err("unanchored parametric contact component".into())}
    Ok((prepared,initial,lower,upper))
}
fn solve_prepared(s:&Scenario,variation:&impl Fn(&WorldPatch,[f64;2],Sample)->Result<Sample,String>,warm:Option<&[f64]>,
    prepared:&[PreparedMate<'_>],initial:&mut [f64],lower:&[f64],upper:&[f64])->Result<Report,String>{
    if let Some(w)=warm{
        if w.len()!=initial.len()||(0..w.len()).any(|i|!w[i].is_finite()||w[i]<lower[i]||w[i]>upper[i]){
            return Err("invalid finite pose continuation seed".into())
        }
        initial.copy_from_slice(w);
    }
    let sol=bounded_lm::solve(initial,lower,upper,s.residual_mm,s.max_iterations,|x|{
        let p=poses(s,x)?;let mut r=Vec::new();
        for c in prepared{r.extend(eval(c,&p,s,x,variation)?.0)}
        Ok(r)
    })?;
    let p=poses(s,&sol.parameters)?;let mut mates=Vec::new();
    for c in prepared{mates.push(eval(c,&p,s,&sol.parameters,variation)?.1)}
    let locally_satisfied=sol.converged&&mates.iter().all(|m|m.constraints_within_numeric_residual);
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),source:s.source.clone(),
        parts:s.parts.iter().zip(p).map(|(v,pose)|PartPose{occurrence_key:v.occurrence_key.clone(),pose}).collect(),mates,solver:sol,
        locally_satisfied,status:if locally_satisfied{"local_finite_point_correspondences_satisfied_not_solid_contact"}else{"local_search_unverified_not_infeasibility_certificate"}})
}

#[path="parametric_pose_diagnostic.rs"]
pub mod diagnostic;
