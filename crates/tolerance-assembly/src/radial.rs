//! No-PMI radial functional scenario. Hole/shaft roles are explicit engineering
//! decisions; coaxial supporting surfaces alone cannot establish a fit.
use serde::Deserialize;
use tolerance_core::{analyze, AnalysisResult, Deviation, DimensionTerm, EvidenceSource, Stackup};
use tolerance_drafton_bridge::{exchange::{AnalyticSurface, FaceKey, ValidatedScene}, nominal_radial_clearance_mm};

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RadialScenario {
    pub document_key: String,
    pub hole: FaceKey,
    pub shaft: FaceKey,
    pub confirmed_fit: bool,
    /// Signed DIAMETER deviations, not radial deviations.
    pub hole_diameter_deviation: [f64; 2],
    pub shaft_diameter_deviation: [f64; 2],
    pub hole_diameter_sigma_mm: Option<f64>,
    pub shaft_diameter_sigma_mm: Option<f64>,
    pub radial_limits_mm: Option<(f64, f64)>,
}

pub fn evaluate(scene: &ValidatedScene, s: &RadialScenario) -> Result<AnalysisResult, String> {
    if scene.document_key != s.document_key { return Err("document mismatch".into()); }
    if !s.confirmed_fit || s.hole.occurrence_key == s.shaft.occurrence_key {
        return Err("cross-occurrence hole/shaft fit must be confirmed".into());
    }
    let get = |key: &FaceKey| {
        scene.faces.iter().find(|f| &f.key == key).and_then(|f| match &f.surface {
            AnalyticSurface::Cylinder(c) => Some(c),
            _ => None,
        }).ok_or_else(|| format!("missing exact cylinder: {key:?}"))
    };
    let h = get(&s.hole)?;
    let a = get(&s.shaft)?;
    let gap = nominal_radial_clearance_mm(h, a).map_err(|e| format!("{e:?}"))?;
    let term = |id: &str, radius: f64, sign: f64, d: [f64; 2], sigma: Option<f64>| DimensionTerm {
        id: id.into(), nominal_mm: radius * 2.0, sensitivity: sign * 0.5,
        deviation: Deviation { lower_mm: d[0], upper_mm: d[1] },
        evidence: EvidenceSource::UserConfirmed, independent_normal_sigma_mm: sigma,
    };
    let stack = Stackup {
        id: "radial-clearance".into(), acceptance_limits_mm: s.radial_limits_mm,
        terms: vec![term("hole-diameter", h.radius_mm, 1.0, s.hole_diameter_deviation, s.hole_diameter_sigma_mm),
                    term("shaft-diameter", a.radius_mm, -1.0, s.shaft_diameter_deviation, s.shaft_diameter_sigma_mm)],
    };
    let result = analyze(&stack).map_err(|e| format!("{e:?}"))?;
    if (result.nominal_mm - gap).abs() > 1e-10 * (1.0 + gap.abs()) {
        return Err("radial closure failed".into());
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tolerance_drafton_bridge::{ExactCapability, GeometryWitness, WorldCylinder, exchange::ExactFace};
    fn fixture() -> (ValidatedScene, RadialScenario) {
        let face = |name: &str, r: f64| {
            let key = FaceKey { occurrence_key: name.into(), geometry_id: 1, topology_id: 1 };
            ExactFace { key: key.clone(), geometric_error_mm: 0.0,
                surface: AnalyticSurface::Cylinder(WorldCylinder {
                    witness: GeometryWitness { occurrence_key: name.into(), geometry_id: 1, source_topology_id: 1, occt_tshape_id: Some(1) },
                    axis_point_mm: [0.; 3], axis_direction: [0., 0., 1.], radius_mm: r,
                    capability: ExactCapability { exact_brep: true, unambiguous_topology_id: true, scale_to_mm: Some(1.) },
                }) }
        };
        let h = face("hole", 10.05);
        let a = face("shaft", 10.0);
        let s = RadialScenario { document_key: "fixture".into(), hole: h.key.clone(), shaft: a.key.clone(),
            confirmed_fit: true, hole_diameter_deviation: [0., 0.04], shaft_diameter_deviation: [-0.02, 0.],
            hole_diameter_sigma_mm: None, shaft_diameter_sigma_mm: None, radial_limits_mm: Some((0., 0.1)) };
        (ValidatedScene { document_key: "fixture".into(), faces: vec![h, a], diagnostics: vec![] }, s)
    }
    #[test] fn diameter_to_radius_and_asymmetric_limits() {
        let (scene, s) = fixture();
        let r = evaluate(&scene, &s).unwrap();
        assert!((r.nominal_mm - 0.05).abs() < 1e-10);
        assert!((r.worst_min_mm - 0.05).abs() < 1e-10);
        assert!((r.worst_max_mm - 0.08).abs() < 1e-10);
        assert_eq!(r.worst_case_pass, Some(true));
        assert!(r.predicted_yield.is_none());
    }
    #[test] fn unconfirmed_and_stale_rejected() {
        let (scene, mut s) = fixture();
        s.confirmed_fit = false;
        assert!(evaluate(&scene, &s).is_err());
        s.confirmed_fit = true;
        s.document_key = "stale".into();
        assert!(evaluate(&scene, &s).is_err());
    }
    #[test] fn noncoaxial_rejected() {
        let (mut scene, s) = fixture();
        if let AnalyticSurface::Cylinder(c) = &mut scene.faces[1].surface { c.axis_point_mm[0] = 1.; }
        assert!(evaluate(&scene, &s).is_err());
    }
}
