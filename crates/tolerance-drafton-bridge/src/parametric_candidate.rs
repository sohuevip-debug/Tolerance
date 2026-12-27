//! Unapproved native support and edge evidence; never consumed by a solver.
use serde::{Deserialize,Serialize};
use crate::parametric::Surface;
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Candidate {
    pub surface:Surface,
    /// Native OCCT UV coordinates (cone V is slant length).
    pub native_u:[f64;2],
    pub native_v:[f64;2],
    pub orientation:i8,
    pub native_wire_count:usize,
    pub edges:Vec<EdgeEvidence>,
    pub producer_evidence:String,
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeEvidence {
    pub topology_id:u64,
    pub occt_tshape_id:u64,
    pub seam:bool,
    pub degenerated:bool,
    pub same_parameter:bool,
    pub same_range:bool,
    pub pcurves:Vec<PCurve>,
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PCurve {
    pub rank:u32,
    pub range:[f64;2],
    pub basis_range:[f64;2],
    pub reversed:bool,
    pub degree:u32,
    pub periodic:bool,
    pub rational:bool,
    pub nurbs_found:bool,
    pub poles:Vec<[f64;2]>,
    pub weights:Vec<f64>,
    pub knots:Vec<f64>,
    pub multiplicities:Vec<i32>,
    pub conic_coefficients:Vec<f64>,
}
