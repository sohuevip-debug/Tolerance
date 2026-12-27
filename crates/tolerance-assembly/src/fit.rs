//! Finite cylindrical fit hypotheses from explicit exact trim witnesses.
//! Full circumference and material-side flags must be supplied by a trusted
//! geometry producer. This is not collision detection or a nominal mate proof.
use crate::relations::{dot,sub,norm,aligned};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{WorldCylinder,exchange::{AnalyticSurface,FaceKey,ValidatedScene}};

#[derive(Clone,Copy,Debug,PartialEq,Eq,Deserialize)]
#[serde(rename_all="snake_case")]
pub enum MaterialSide { InsideRadius, OutsideRadius }
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CylinderPatch {
    pub face:FaceKey,
    /// Full 2π lateral band, bounded by two circular cross sections.
    /// Partial sectors, cutouts and unrelated trim patterns are unsupported.
    pub exact_full_band:bool,
    pub material_side:MaterialSide,
    /// World-mm axis points at the two physical trim limits.
    pub axis_endpoints_mm:[[f64;3];2],
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CylinderTrimInput {
    pub document_key:String,pub cylinders:Vec<CylinderPatch>,
}
#[derive(Debug,Serialize)]
pub struct FitCandidate {
    pub hole:FaceKey,pub shaft:FaceKey,
    pub nominal_radial_clearance_mm:f64,
    pub axial_overlap_mm:f64,
    pub maximum_axis_offset_mm:f64,
    pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct FitReport {
    pub candidates:Vec<FitCandidate>,
    pub skipped_unsupported:usize,
    /// Cross-occurrence, opposite material-side pairs evaluated.\n    pub checked_pairs:usize,pub truncated:bool,
}
#[derive(Clone,Copy)]
pub struct FitPolicy {
    pub coaxial_mm:f64,pub min_overlap_mm:f64,pub max_abs_radial_clearance_mm:f64,pub max_pairs:usize,
}
impl Default for FitPolicy{
    fn default()->Self{Self{coaxial_mm:1e-5,min_overlap_mm:1e-5,max_abs_radial_clearance_mm:1.,max_pairs:200_000}}
}
fn offset(p:[f64;3],c:&WorldCylinder)->f64{
    let d=sub(p,c.axis_point_mm);
    let v=dot(d,c.axis_direction);
    norm([d[0]-v*c.axis_direction[0],d[1]-v*c.axis_direction[1],d[2]-v*c.axis_direction[2]])
}
pub(crate) struct Band<'a>{pub(crate) p:&'a CylinderPatch,pub(crate) c:&'a WorldCylinder,pub(crate) error:f64}
/// Common finite-band evidence validation, independent of pair-search budget.
pub(crate) fn validated_bands<'a>(scene:&'a ValidatedScene,input:&'a CylinderTrimInput)->Result<(Vec<Band<'a>>,usize),String>{
    if scene.document_key!=input.document_key||input.cylinders.len()>100_000{return Err("invalid cylinder-band revision or budget".into())}
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut bands=BTreeMap::new();let mut seen=BTreeSet::new();
    let mut skipped=0;
    for p in &input.cylinders{
        if !seen.insert(&p.face){return Err("duplicate cylinder trim".into())}
        let f=faces.get(&p.face).ok_or("unknown cylinder face")?;
        if !p.exact_full_band{skipped+=1;continue}
        let AnalyticSurface::Cylinder(c)=&f.surface else{return Err("not a cylindrical face".into())};
        let error=f.geometric_error_mm;
        if !error.is_finite()||error<0.{return Err("invalid cylinder error".into())}
        for v in p.axis_endpoints_mm{
            let d=offset(v,c);
            if !d.is_finite()||d>error.max(1e-9){return Err("trim endpoint off cylinder axis".into())}
        }
        let span=dot(c.axis_direction,sub(p.axis_endpoints_mm[1],p.axis_endpoints_mm[0])).abs();
        if !span.is_finite()||span<=2.*error.max(1e-9){return Err("degenerate cylindrical band".into())}
        bands.insert(&p.face,Band{p,c,error});
    }
    Ok((bands.into_values().collect(),skipped))
}

pub fn discover(scene:&ValidatedScene,input:&CylinderTrimInput,policy:FitPolicy)->Result<FitReport,String>{
    if scene.document_key!=input.document_key{return Err("cylinder trim document mismatch".into())}
    if !policy.coaxial_mm.is_finite()||policy.coaxial_mm<=0.||
        !policy.min_overlap_mm.is_finite()||policy.min_overlap_mm<=0.||
        !policy.max_abs_radial_clearance_mm.is_finite()||policy.max_abs_radial_clearance_mm<0.||
        policy.max_pairs==0||policy.max_pairs>1_000_000||input.cylinders.len()>100_000{return Err("invalid fit policy".into())}
    let (bands,skipped_unsupported)=validated_bands(scene,input)?;
    let mut out=FitReport{candidates:vec![],skipped_unsupported,checked_pairs:0,truncated:false};
    // Material-side roles are already validated sidecar evidence. Same-role
    // and same-occurrence pairs cannot be fits, so neither consumes search
    // budget. Both filtered lists retain the stable FaceKey ordering.
    let holes:Vec<_>=bands.iter().filter(|b|b.p.material_side==MaterialSide::OutsideRadius).collect();
    let shafts:Vec<_>=bands.iter().filter(|b|b.p.material_side==MaterialSide::InsideRadius).collect();
    for h in holes{
        let occurrence=h.p.face.occurrence_key.as_str();
        let lo=shafts.partition_point(|s|s.p.face.occurrence_key.as_str()<occurrence);
        let hi=shafts.partition_point(|s|s.p.face.occurrence_key.as_str()<=occurrence);
        for &s in shafts[..lo].iter().chain(&shafts[hi..]){
        if out.checked_pairs>=policy.max_pairs{out.truncated=true;return Ok(out)}
        out.checked_pairs+=1;
        if !aligned(h.c.axis_direction,s.c.axis_direction,1e-10){continue}
        let mut off=0.0_f64;
        for d in h.p.axis_endpoints_mm.iter().map(|p|offset(*p,s.c)).chain(s.p.axis_endpoints_mm.iter().map(|p|offset(*p,h.c))){
            if !d.is_finite(){return Err("axis offset overflow".into())}off=off.max(d);
        }
        if off+h.error+s.error>policy.coaxial_mm{continue}
        let span=|b:&Band<'_>| {
            let a=dot(h.c.axis_direction,sub(b.p.axis_endpoints_mm[0],h.c.axis_point_mm));
            let c=dot(h.c.axis_direction,sub(b.p.axis_endpoints_mm[1],h.c.axis_point_mm));
            if !a.is_finite()||!c.is_finite(){None}else{Some((a.min(c),a.max(c)))}
        };
        let (hl,hh)=span(h).ok_or("axis projection overflow")?;
        let (sl,sh)=span(s).ok_or("axis projection overflow")?;
        let overlap=hh.min(sh)-hl.max(sl);
        let clearance=h.c.radius_mm-s.c.radius_mm;
        if !overlap.is_finite()||!clearance.is_finite(){return Err("fit arithmetic overflow".into())}
        if overlap-h.error-s.error<policy.min_overlap_mm||clearance.abs()>policy.max_abs_radial_clearance_mm{continue}
        out.candidates.push(FitCandidate{hole:h.p.face.clone(),shaft:s.p.face.clone(),nominal_radial_clearance_mm:clearance,
            axial_overlap_mm:overlap,maximum_axis_offset_mm:off,requires_engineering_confirmation:true});
    }}
    Ok(out)
}
