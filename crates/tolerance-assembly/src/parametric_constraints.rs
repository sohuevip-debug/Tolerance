//! Reviewed parametric point-contact Jacobian and bounded linear pose model.
//! Inequalities are unilateral; their active-row rank is NOT mobility rank.
//! No sliding contact re-projection, finite rotation, friction or solid contact.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,WorldPatch,Sample},trim_domain::CellClass};
use tolerance_core::bounded_envelope as be;
use crate::{mobility::{self,cross},parametric_contact::{sub,norm,dot,add}};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Witness{
    pub face:FaceKey,
    pub occt_tshape_id:u64,
    pub uv:[f64;2],
    /// Explicit native trim membership and material-side engineering evidence.
    pub evidence:String,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum ContactKind{
    Bilateral{allowed_gap_mm:[f64;2]},
    Unilateral{minimum_gap_mm:f64},
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Contact{
    pub id:String,pub a:Witness,pub b:Witness,pub kind:ContactKind,
    pub engineering_evidence:String,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Body{
    pub occurrence_key:String,
    pub translation_mm:[[f64;2];3],
    pub rotation_rad:[[f64;2];3],
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub document_key:String,pub reviewer:String,
    pub fixed_occurrences:Vec<String>,pub free_bodies:Vec<Body>,
    pub reference_origin_mm:V,pub reference_length_mm:f64,
    pub max_nominal_separation_mm:f64,pub max_opposition_error_rad:f64,
    pub active_gap_tolerance_mm:f64,
    pub contacts:Vec<Contact>,
    /// Optional bounded linear feasibility/projection analysis.
    pub policy:Option<be::Policy>,
    #[serde(default)]pub probe_contacts:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Row{
    pub id:String,pub a:FaceKey,pub b:FaceKey,pub a_uv:[f64;2],pub b_uv:[f64;2],
    pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub a_evidence:String,pub b_evidence:String,pub engineering_evidence:String,
    pub kind:ContactKind,pub a_point_mm:V,pub b_point_mm:V,pub normal:V,
    pub nominal_gap_mm:f64,pub nominal_tangential_offset_mm:f64,pub nominal_opposition_rad:f64,
    pub geometry_error_sum_mm:f64,pub nominal_satisfies:bool,pub nominal_active:bool,
    /// q = [translation/reference_length, rotation] per free body;
    /// coefficients are gap derivative in millimetres per unit q.
    pub jacobian_mm:Vec<f64>,pub linearized_allowed_increment:be::Interval,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:String,pub model:&'static str,
    pub reference_origin_mm:V,pub reference_length_mm:f64,
    pub free_occurrences:Vec<String>,pub fixed_occurrences:Vec<String>,pub unmodeled_reviewed_occurrences:Vec<String>,
    pub normalized_motion_bounds:Vec<be::Interval>,
    pub free_dof_before_constraints:usize,pub bilateral_centerline_rank:usize,
    pub bilateral_ideal_remaining_dof:usize,pub nominal_active_row_rank:usize,
    pub unilateral_rows:usize,pub all_nominal_satisfied:bool,
    pub rows:Vec<Row>,pub probe_contact_ids:Vec<String>,pub bounded_linear:Option<be::Report>,
}
fn interval(r:[f64;2])->bool{r[0].is_finite()&&r[1].is_finite()&&r[0]<=r[1]}
pub(crate) fn sample<'a>(patches:&'a [WorldPatch],w:&Witness)->Result<(&'a WorldPatch,Sample),String>{
    if w.evidence.trim().is_empty()||w.uv.iter().any(|x|!x.is_finite()){return Err("missing reviewed native witness evidence".into())}
    let p=patches.iter().find(|p|p.key==w.face&&p.occt_tshape_id==w.occt_tshape_id).ok_or("contact witness native identity mismatch")?;
    let [u,v]=w.uv;
    if p.patch.trim_domain.as_ref().is_some_and(|d|d.classify_cell([u,u],[v,v])==CellClass::Outside){return Err("contact witness outside reviewed trimmed domain".into())}
    let q=p.sample(u,v).map_err(|e|format!("invalid contact witness: {e:?}"))?;
    Ok((p,q))
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    if s.document_key!=exchange.document_key||s.reviewer.trim().is_empty()||s.fixed_occurrences.is_empty()||s.free_bodies.len()>32||
        s.contacts.is_empty()||s.contacts.len()>256||!s.reference_origin_mm.iter().all(|x|x.is_finite())||
        !s.reference_length_mm.is_finite()||s.reference_length_mm<=0.0||
        !s.max_nominal_separation_mm.is_finite()||s.max_nominal_separation_mm<0.0||
        !s.max_opposition_error_rad.is_finite()||s.max_opposition_error_rad<0.0||s.max_opposition_error_rad>std::f64::consts::FRAC_PI_2||
        !s.active_gap_tolerance_mm.is_finite()||s.active_gap_tolerance_mm<0.0||s.probe_contacts.len()>64||
        (s.policy.is_none()&&!s.probe_contacts.is_empty()){
        return Err("invalid parametric constraint scenario".into())
    }
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let occurrences:BTreeSet<_>=patches.iter().map(|p|p.key.occurrence_key.clone()).collect();
    let fixed:BTreeSet<_>=s.fixed_occurrences.iter().cloned().collect();
    if fixed.len()!=s.fixed_occurrences.len()||!fixed.is_subset(&occurrences){return Err("invalid fixed occurrence list".into())}
    let mut free=BTreeMap::new();let mut bounds=Vec::new();
    for (i,b) in s.free_bodies.iter().enumerate(){
        if !occurrences.contains(&b.occurrence_key)||fixed.contains(&b.occurrence_key)||free.insert(b.occurrence_key.clone(),i).is_some()||
            !b.translation_mm.iter().copied().all(interval)||!b.rotation_rad.iter().copied().all(interval){
            return Err("invalid or duplicate free body".into())
        }
        for r in b.translation_mm{bounds.push(be::Interval(r[0]/s.reference_length_mm,r[1]/s.reference_length_mm));}
        for r in b.rotation_rad{bounds.push(be::Interval(r[0],r[1]));}
    }
    if bounds.iter().any(|b|!b.0.is_finite()||!b.1.is_finite()){return Err("motion normalization overflow".into())}
    let modeled=|key:&str|fixed.contains(key)||free.contains_key(key);
    let dof=bounds.len();let mut rows=Vec::new();let mut ids=BTreeSet::new();
    let mut used=BTreeSet::new();let mut bilateral=Vec::new();let mut active=Vec::new();let mut constraints=Vec::new();
    for c in &s.contacts{
        if c.id.trim().is_empty()||!ids.insert(c.id.clone())||c.engineering_evidence.trim().is_empty()||
            c.a.face.occurrence_key==c.b.face.occurrence_key||
            !modeled(&c.a.face.occurrence_key)||!modeled(&c.b.face.occurrence_key){return Err("invalid confirmed contact".into())}
        // Duplicate rows at the same two parameter witnesses are not allowed,
        // but multiple distinct contact points per face pair are meaningful.
        let key=|w:&Witness|(w.face.clone(),w.uv.map(|v|if v==0.0{0}else{v.to_bits()}));
        let ka=key(&c.a);let kb=key(&c.b);
        if !used.insert(if ka<=kb{(ka,kb)}else{(kb,ka)}){return Err("duplicate contact sample".into())}
        let (pa,a)=sample(&patches,&c.a)?;let (pb,b)=sample(&patches,&c.b)?;
        let d=sub(b.point_mm,a.point_mm);let distance=norm(d);
        let chord=norm(add(a.normal,b.normal));
        let angle=2.0*(chord*0.5).clamp(0.0,1.0).asin();
        if !distance.is_finite()||distance>s.max_nominal_separation_mm||!angle.is_finite()||angle>s.max_opposition_error_rad{
            return Err(format!("{}: reviewed points lack nominal near-contact geometry",c.id))
        }
        let gap=dot(a.normal,d);
        let tangent=norm(sub(d,a.normal.map(|x|x*gap)));
        // g=n_a·(p_b-p_a), with n_a co-rotating with A.
        // dg=n_a·(v_b-v_a)+(omega_a×n_a)·d.
        // About the common reference this simplifies to the same lever p_b
        // for both body twists, with opposite signs.
        let r=sub(b.point_mm,s.reference_origin_mm);let w=cross(r,a.normal);
        let mut jac=vec![0.0;dof];
        for (key,sign) in [(&c.a.face.occurrence_key,-1.0),(&c.b.face.occurrence_key,1.0)]{
            if let Some(&i)=free.get(key){for j in 0..3{
                jac[6*i+j]=sign*a.normal[j]*s.reference_length_mm;
                jac[6*i+3+j]=sign*w[j];
            }}
        }
        let full=be::affine_interval(&be::Affine{coefficients:jac.clone(),nominal:0.0},&bounds)?;
        let (allowed,satisfied,is_active,ideal)=match &c.kind{
            ContactKind::Bilateral{allowed_gap_mm:r} if interval(*r)=>
                (be::Interval(r[0]-gap,r[1]-gap),gap>=r[0]&&gap<=r[1],true,true),
            ContactKind::Unilateral{minimum_gap_mm:m} if m.is_finite()=>{
                let lower=m-gap;
                (be::Interval(lower,full.1.max(lower)),gap>=*m,(gap-*m).abs()<=s.active_gap_tolerance_mm,false)
            }
            _=>return Err("invalid contact gap policy".into()),
        };
        if !allowed.0.is_finite()||!allowed.1.is_finite()||!gap.is_finite()||!tangent.is_finite(){return Err("invalid contact equation".into())}
        if ideal{bilateral.push(jac.clone())}
        if is_active{active.push(jac.clone())}
        constraints.push(be::Constraint{coefficients:jac.clone(),allowed});
        rows.push(Row{id:c.id.clone(),a:c.a.face.clone(),b:c.b.face.clone(),a_uv:c.a.uv,b_uv:c.b.uv,
            a_occt_tshape_id:c.a.occt_tshape_id,b_occt_tshape_id:c.b.occt_tshape_id,a_evidence:c.a.evidence.clone(),b_evidence:c.b.evidence.clone(),
            engineering_evidence:c.engineering_evidence.clone(),kind:c.kind.clone(),a_point_mm:a.point_mm,b_point_mm:b.point_mm,normal:a.normal,
            nominal_gap_mm:gap,nominal_tangential_offset_mm:tangent,nominal_opposition_rad:angle,
            geometry_error_sum_mm:pa.geometric_error_mm+pb.geometric_error_mm,nominal_satisfies:satisfied,nominal_active:is_active,
            jacobian_mm:jac,linearized_allowed_increment:allowed});
    }
    let brank=mobility::rank(&bilateral)?;let arank=mobility::rank(&active)?;
    let mut probes=Vec::new();let mut probe_seen=BTreeSet::new();
    for id in &s.probe_contacts{
        if !probe_seen.insert(id){return Err("duplicate contact probe".into())}
        let r=rows.iter().find(|r|&r.id==id).ok_or("unknown contact probe")?;
        let allowed=match &r.kind{
            ContactKind::Bilateral{allowed_gap_mm:v}=>be::Interval(v[0],v[1]),
            ContactKind::Unilateral{minimum_gap_mm:m}=>{
                let full=be::affine_interval(&be::Affine{coefficients:r.jacobian_mm.clone(),nominal:r.nominal_gap_mm},&bounds)?;
                be::Interval(*m,full.1.max(*m))
            }
        };
        probes.push(be::Probe{coefficients:r.jacobian_mm.clone(),nominal:r.nominal_gap_mm,limits:allowed});
    }
    let bounded_linear=s.policy.map(|p|be::evaluate(&bounds,&constraints,&probes,p)).transpose()?;
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),
        model:"Reviewed nominal point correspondences; co-rotating normal signed-gap Jacobian; bilateral centerline rank is idealized, active unilateral rank is diagnostic only; bounded feasibility is linearized nominal geometry, not finite sliding or solid interference; geometry errors reported not included in gap bands",
        reference_origin_mm:s.reference_origin_mm,reference_length_mm:s.reference_length_mm,
        free_occurrences:s.free_bodies.iter().map(|b|b.occurrence_key.clone()).collect(),fixed_occurrences:s.fixed_occurrences.clone(),
        unmodeled_reviewed_occurrences:occurrences.iter().filter(|k|!modeled(k)).cloned().collect(),normalized_motion_bounds:bounds,
        free_dof_before_constraints:dof,bilateral_centerline_rank:brank,bilateral_ideal_remaining_dof:dof-brank,nominal_active_row_rank:arank,
        unilateral_rows:rows.len()-bilateral.len(),all_nominal_satisfied:rows.iter().all(|r|r.nominal_satisfies),
        rows,probe_contact_ids:s.probe_contacts.clone(),bounded_linear})
}
