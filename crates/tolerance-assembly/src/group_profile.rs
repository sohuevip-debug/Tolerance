//! Common-motion multi-face profile enclosure. All member faces use the same
//! reviewed pivot, motion box and signed tolerance zone; no independent fit.
use serde::{Deserialize,Serialize};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::parametric_profile::{self,Adaptive,Check,FaceReport,Scenario};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroupScenario{
    pub document_key:String,
    pub reviewer:String,
    pub groups:Vec<Group>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Group{
    pub id:String,
    pub motion_evidence:String,
    pub pivot_mm:V,
    pub translation_mm:[[f64;2];3],
    pub rotation_vector_rad:[[f64;2];3],
    pub allowed_mm:[f64;2],
    pub members:Vec<Member>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Member{
    pub face:FaceKey,
    pub form_mm:[f64;2],
    pub form_evidence:String,
    pub divisions:[usize;2],
    pub adaptive:Option<Adaptive>,
}
#[derive(Clone,Debug,Serialize)]
pub struct GroupReport{
    pub id:String,
    pub motion_evidence:String,
    pub pivot_mm:V,
    pub translation_mm:[[f64;2];3],
    pub rotation_vector_rad:[[f64;2];3],
    pub allowed_mm:[f64;2],
    pub envelope_mm:[f64;2],
    pub lower_controlling_face:FaceKey,
    pub upper_controlling_face:FaceKey,
    pub enclosing_margin_mm:f64,
    pub all_enclosed:bool,
    pub members:Vec<FaceReport>,
}
#[derive(Clone,Debug,Serialize)]
pub struct Report{
    pub document_key:String,
    pub reviewer:String,
    pub basis:&'static str,
    pub all_enclosed:bool,
    pub groups:Vec<GroupReport>,
}
pub fn evaluate(exchange:&Exchange,s:&GroupScenario)->Result<Report,String>{
    if s.groups.is_empty()||s.groups.len()>256{return Err("invalid profile group count".into())}
    let mut ids=std::collections::HashSet::new();
    let mut checks=Vec::new();
    for (i,g) in s.groups.iter().enumerate(){
        if g.id.trim().is_empty()||!ids.insert(&g.id)||g.motion_evidence.trim().is_empty()||g.members.len()<2{
            return Err(format!("{}: invalid group identity, evidence or member count",g.id))
        }
        let mut seen=std::collections::HashSet::new();
        for (j,m) in g.members.iter().enumerate(){
            if !seen.insert(&m.face){return Err(format!("{}: duplicate member face",g.id))}
            if checks.len()>=1024{return Err("group profile member budget exceeded".into())}
            checks.push(Check{id:format!("group/{i}/member/{j}"),face:m.face.clone(),pivot_mm:g.pivot_mm,
                translation_mm:g.translation_mm,rotation_vector_rad:g.rotation_vector_rad,
                form_mm:m.form_mm,form_evidence:m.form_evidence.clone(),allowed_mm:g.allowed_mm,
                divisions:m.divisions,adaptive:m.adaptive.clone()});
        }
    }
    // Evaluate in one call, sharing the global work and validation budget.
    let report=parametric_profile::evaluate(exchange,&Scenario{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),checks})?;
    let mut available=report.faces.into_iter();
    let mut groups=Vec::new();
    for g in &s.groups{
        let members=available.by_ref().take(g.members.len()).collect::<Vec<_>>();
        if members.len()!=g.members.len(){return Err("profile result count mismatch".into())}
        let low=members.iter().min_by(|a,b|a.envelope_mm[0].total_cmp(&b.envelope_mm[0])).ok_or("missing lower bound")?;
        let high=members.iter().max_by(|a,b|a.envelope_mm[1].total_cmp(&b.envelope_mm[1])).ok_or("missing upper bound")?;
        let envelope=[low.envelope_mm[0],high.envelope_mm[1]];
        let margin=(envelope[0]-g.allowed_mm[0]).min(g.allowed_mm[1]-envelope[1]);
        if !margin.is_finite(){return Err("nonfinite group envelope margin".into())}
        let lower=low.face.clone();let upper=high.face.clone();
        groups.push(GroupReport{id:g.id.clone(),motion_evidence:g.motion_evidence.clone(),pivot_mm:g.pivot_mm,
            translation_mm:g.translation_mm,rotation_vector_rad:g.rotation_vector_rad,allowed_mm:g.allowed_mm,
            envelope_mm:envelope,lower_controlling_face:lower,upper_controlling_face:upper,enclosing_margin_mm:margin,
            all_enclosed:members.iter().all(|r|r.enclosed),members});
    }
    if available.next().is_some(){return Err("unexpected profile results".into())}
    Ok(Report{document_key:s.document_key.clone(),reviewer:s.reviewer.clone(),
        basis:"Common reviewed relative motion box and signed profile zone; union of conditional per-face normal-displacement enclosures; no independent face fit, datum simulation, joint extreme-pose witness or measured conformity verdict",
        all_enclosed:groups.iter().all(|g|g.all_enclosed),groups})
}
