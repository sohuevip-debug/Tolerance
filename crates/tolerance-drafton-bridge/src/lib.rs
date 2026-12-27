//! Stable, dependency-light boundary for Drafton -> Tolerance.
//!
//! The source of truth stays in Drafton's cad-ir-consumer::ConsumedScene
//! and exact_geometry::ExactGeometryBundle. The Drafton-side adapter must
//! apply occurrence world transforms, verify mm units, and map source face IDs.
//! This library intentionally neither re-parses STEP nor reimplements OCCT.

pub mod exchange;
pub mod parametric;
pub mod parametric_candidate;
pub mod trim_domain;
mod curved_trim;
pub mod nurbs_patch;
pub mod display;
pub mod interference;

#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct GeometryWitness {
    pub occurrence_key: String,
    pub geometry_id: u64,
    pub source_topology_id: u64,
    pub occt_tshape_id: Option<u64>,
}

#[derive(Clone, Copy, Debug)]
pub struct ExactCapability {
    pub exact_brep: bool,
    pub unambiguous_topology_id: bool,
    /// None means unit unknown; MUST NOT silently assume millimetres.
    pub scale_to_mm: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct WorldPlane {
    pub witness: GeometryWitness,
    /// World-coordinate point on the plane, already in millimetres.
    pub point_mm: [f64; 3],
    pub normal: [f64; 3],
    pub capability: ExactCapability,
}

#[derive(Clone, Debug)]
pub struct WorldCylinder {
    pub witness: GeometryWitness,
    pub axis_point_mm: [f64; 3],
    pub axis_direction: [f64; 3],
    pub radius_mm: f64,
    pub capability: ExactCapability,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryError {
    UnavailableExactBrep,
    AmbiguousIdentity,
    UnknownUnits,
    InvalidGeometry,
    NotParallel,
    NotCoaxial,
    InvalidTransform,
}

fn check(c: ExactCapability) -> Result<(), GeometryError> {
    if !c.exact_brep { return Err(GeometryError::UnavailableExactBrep); }
    if !c.unambiguous_topology_id { return Err(GeometryError::AmbiguousIdentity); }
    match c.scale_to_mm {
        Some(x) if x.is_finite() && x > 0.0 => Ok(()),
        _ => Err(GeometryError::UnknownUnits),
    }
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 { a.iter().zip(b).map(|(x,y)| x*y).sum() }
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0]-b[0], a[1]-b[1], a[2]-b[2]] }
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
}
fn norm(a: [f64; 3]) -> f64 { dot(a,a).sqrt() }
fn unit(a: [f64; 3]) -> Result<[f64; 3], GeometryError> {
    let n=norm(a);
    if !n.is_finite() || n < 1e-14 { return Err(GeometryError::InvalidGeometry); }
    Ok([a[0]/n,a[1]/n,a[2]/n])
}
fn valid_point(a: [f64;3]) -> bool { a.iter().all(|v|v.is_finite()) }

/// Signed world-space distance of plane B relative to plane A's normal.
/// This is a nominal geometrical value, NOT a dimensional tolerance.
pub fn parallel_plane_distance_mm(a: &WorldPlane, b: &WorldPlane) -> Result<f64,GeometryError> {
    check(a.capability)?;
    check(b.capability)?;
    if !valid_point(a.point_mm) || !valid_point(b.point_mm) { return Err(GeometryError::InvalidGeometry); }
    let na=unit(a.normal)?;
    let nb=unit(b.normal)?;
    if dot(na,nb).abs() < 1.0 - 1e-8 { return Err(GeometryError::NotParallel); }
    let distance=dot(na,sub(b.point_mm,a.point_mm));
    if !distance.is_finite() { return Err(GeometryError::InvalidGeometry); }
    Ok(distance)
}

/// Nominal radial clearance of a coaxial cylindrical hole/shaft pair.
/// Requires positive physical radii and verified exact geometry. Does not
/// infer any ISO fit or deviation limits.
pub fn nominal_radial_clearance_mm(hole: &WorldCylinder, shaft: &WorldCylinder)
    -> Result<f64,GeometryError> {
    check(hole.capability)?;
    check(shaft.capability)?;
    if !valid_point(hole.axis_point_mm) || !valid_point(shaft.axis_point_mm) ||
        !hole.radius_mm.is_finite() || !shaft.radius_mm.is_finite() ||
        hole.radius_mm <= 0.0 || shaft.radius_mm <= 0.0 { return Err(GeometryError::InvalidGeometry); }
    let h=unit(hole.axis_direction)?;
    let s=unit(shaft.axis_direction)?;
    if dot(h,s).abs() < 1.0 - 1e-8 { return Err(GeometryError::NotCoaxial); }
    let off=cross(sub(shaft.axis_point_mm,hole.axis_point_mm),h);
    if norm(off)>1e-6 { return Err(GeometryError::NotCoaxial); }
    Ok(hole.radius_mm-shaft.radius_mm)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cap()->ExactCapability { ExactCapability {exact_brep:true,unambiguous_topology_id:true,scale_to_mm:Some(1.0)} }
    fn witness()->GeometryWitness {GeometryWitness {occurrence_key:"assembly/part[1]".into(),geometry_id:42,source_topology_id:77,occt_tshape_id:Some(100)}}
    #[test]
    fn signed_distance_and_reversed_normal() {
        let a=WorldPlane {witness:witness(),point_mm:[0.0;3],normal:[0.0,0.0,1.0],capability:cap()};
        let b=WorldPlane {witness:witness(),point_mm:[0.0,0.0,12.0],normal:[0.0,0.0,-1.0],capability:cap()};
        assert_eq!(parallel_plane_distance_mm(&a,&b),Ok(12.0));
    }
    #[test]
    fn unknown_units_rejected() {
        let mut a=WorldPlane {witness:witness(),point_mm:[0.0;3],normal:[0.0,0.0,1.0],capability:cap()};
        a.capability.scale_to_mm=None;
        assert_eq!(parallel_plane_distance_mm(&a,&a),Err(GeometryError::UnknownUnits));
    }
    #[test]
    fn coaxial_radial_clearance() {
        let a=WorldCylinder {witness:witness(),axis_point_mm:[0.0;3],axis_direction:[0.0,0.0,1.0],radius_mm:25.0,capability:cap()};
        let mut b=a.clone();b.radius_mm=24.98;
        assert!((nominal_radial_clearance_mm(&a,&b).unwrap()-0.02).abs()<1e-10);
        b.axis_point_mm=[1.0,0.0,0.0];
        assert_eq!(nominal_radial_clearance_mm(&a,&b),Err(GeometryError::NotCoaxial));
    }
}
