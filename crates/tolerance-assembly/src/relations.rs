//! Deterministic first-pass ARG. These are supporting-surface hypotheses,
//! never verified contact or mating constraints: the trimmed overlap, material
//! side, functional purpose and degrees of freedom still require verification.
use tolerance_drafton_bridge::exchange::{AnalyticSurface, FaceKey, ValidatedScene};
use serde::Serialize;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all="snake_case")]
pub enum RelationKind { ParallelPlane, NearCoplanarPlanes, CoaxialCylinders }

#[derive(Clone, Debug, Serialize)]
pub struct RelationCandidate {
    pub a: FaceKey,
    pub b: FaceKey,
    pub kind: RelationKind,
    /// Absolute support-plane distance or axis-to-axis offset, not contact gap.
    pub offset_mm: f64,
    /// Radius B minus radius A; neither face has been classified as shaft/hole.
    pub radius_difference_mm: Option<f64>,
    pub same_occurrence: bool,
    pub needs_trim_and_semantic_verification: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct RelationReport {
    pub candidates: Vec<RelationCandidate>,
    pub checked_pairs: usize,
    pub truncated: bool,
}
#[derive(Clone, Copy, Debug)]
pub struct SearchOptions {
    pub angular_sine_limit: f64,
    pub near_coplanar_mm: f64,
    pub coaxial_mm: f64,
    pub max_pairs: usize,
    pub max_candidates: usize,
}
impl Default for SearchOptions {
    fn default()->Self { Self{angular_sine_limit:1e-8,near_coplanar_mm:1e-5,coaxial_mm:1e-5,max_pairs:200_000,max_candidates:10_000} }
}
pub(crate) fn dot(a:[f64;3],b:[f64;3])->f64 {a.iter().zip(b).map(|(x,y)|x*y).sum()}
pub(crate) fn sub(a:[f64;3],b:[f64;3])->[f64;3] {[a[0]-b[0],a[1]-b[1],a[2]-b[2]]}
fn cross(a:[f64;3],b:[f64;3])->[f64;3] {[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
pub(crate) fn norm(a:[f64;3])->f64 { dot(a,a).sqrt() }
pub(crate) fn aligned(a:[f64;3],b:[f64;3],limit:f64)->bool {norm(cross(a,b))<=limit}
pub fn discover(scene:&ValidatedScene,opts:SearchOptions)->Result<RelationReport,&'static str> {
    if !opts.angular_sine_limit.is_finite()||opts.angular_sine_limit<=0.||opts.angular_sine_limit>0.01 ||
        !opts.near_coplanar_mm.is_finite()||opts.near_coplanar_mm<0. ||
        !opts.coaxial_mm.is_finite()||opts.coaxial_mm<0. ||
        opts.max_pairs==0||opts.max_pairs>1_000_000||opts.max_candidates==0||opts.max_candidates>100_000 {
        return Err("invalid relation search policy")
    }
    let mut out=RelationReport{candidates:vec![],checked_pairs:0,truncated:false};
    for (i,a) in scene.faces.iter().enumerate() {
        for b in &scene.faces[i+1..] {
            if out.checked_pairs>=opts.max_pairs || out.candidates.len()>=opts.max_candidates {
                out.truncated=true;return Ok(out)
            }
            out.checked_pairs+=1;
            let pair=match (&a.surface,&b.surface) {
                (AnalyticSurface::Plane(p),AnalyticSurface::Plane(q)) if aligned(p.normal,q.normal,opts.angular_sine_limit)=>{
                    let d=dot(p.normal,sub(q.point_mm,p.point_mm)).abs();
                    let kind=if d<=opts.near_coplanar_mm { RelationKind::NearCoplanarPlanes } else {RelationKind::ParallelPlane};
                    Some((kind,d,None))
                }
                (AnalyticSurface::Cylinder(p),AnalyticSurface::Cylinder(q)) if aligned(p.axis_direction,q.axis_direction,opts.angular_sine_limit)=>{
                    // Symmetric max of offsets to both support axes. For
                    // near-parallel lines this only describes anchor alignment.
                    let d=sub(q.axis_point_mm,p.axis_point_mm);
                    let offset=norm(cross(d,p.axis_direction)).max(norm(cross(d,q.axis_direction)));
                    (offset<=opts.coaxial_mm).then_some((RelationKind::CoaxialCylinders,offset,Some(q.radius_mm-p.radius_mm)))
                }
                _=>None,
            };
            if let Some((kind,offset_mm,radius_difference_mm))=pair {
                if !offset_mm.is_finite() || radius_difference_mm.is_some_and(|d|!d.is_finite()){return Err("relation arithmetic overflow")}
                out.candidates.push(RelationCandidate{a:a.key.clone(),b:b.key.clone(),kind,offset_mm,radius_difference_mm,
                    same_occurrence:a.key.occurrence_key==b.key.occurrence_key,needs_trim_and_semantic_verification:true})
            }
        }
    }
    Ok(out)
}
