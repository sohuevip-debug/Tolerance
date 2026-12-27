//! Unit-safe-by-contract millimetre stack-ups. No CAD parsing or AI inference.
//! Every input tolerance must carry an explicit provenance.
//! Probability is unavailable until every contributor has a validated independent
//! normal distribution. Real production quality must not be inferred from B-Rep alone.

pub mod monte_carlo;
pub mod allocation;
pub mod sdt;
pub mod multi_allocation;
pub mod form;
pub mod form3d;
pub mod zone_sdt;
pub mod material_zone;
pub mod mixed;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EvidenceSource {
    DesignPmi,
    UserConfirmed,
    StandardAssumption,
    ProcessEstimate,
    AiSuggestion,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Deviation {
    /// Signed lower deviation relative to the nominal dimension, in mm.
    pub lower_mm: f64,
    /// Signed upper deviation relative to the nominal dimension, in mm.
    pub upper_mm: f64,
}

impl Deviation {
    pub fn symmetric(half_width_mm: f64) -> Result<Self, AnalysisError> {
        if !half_width_mm.is_finite() || half_width_mm < 0.0 {
            return Err(AnalysisError::InvalidInput("negative/nonfinite tolerance"));
        }
        Ok(Self { lower_mm: -half_width_mm, upper_mm: half_width_mm })
    }

    pub fn validate(self) -> Result<(), AnalysisError> {
        if !self.lower_mm.is_finite() || !self.upper_mm.is_finite()
            || self.lower_mm > self.upper_mm {
            return Err(AnalysisError::InvalidInput("invalid signed deviation interval"));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct DimensionTerm {
    pub id: String,
    pub nominal_mm: f64,
    /// Positive for additive loops, negative for subtractive loops.
    pub sensitivity: f64,
    pub deviation: Deviation,
    pub evidence: EvidenceSource,
    /// Process-standard deviation in mm. Assumes independent normal error.
    /// None means the distribution is unknown; do not invent a 3-sigma model.
    pub independent_normal_sigma_mm: Option<f64>,
}

impl DimensionTerm {
    fn validate(&self) -> Result<(), AnalysisError> {
        if self.id.trim().is_empty() || !self.nominal_mm.is_finite()
            || !self.sensitivity.is_finite() {
            return Err(AnalysisError::InvalidInput("invalid dimension term"));
        }
        self.deviation.validate()?;
        if let Some(sigma) = self.independent_normal_sigma_mm {
            if !sigma.is_finite() || sigma < 0.0 {
                return Err(AnalysisError::InvalidInput("invalid normal sigma"));
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Stackup {
    pub id: String,
    pub terms: Vec<DimensionTerm>,
    /// Functional lower/upper limits in mm; neither is inferred from geometry.
    pub acceptance_limits_mm: Option<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnalysisError {
    InvalidInput(&'static str),
    MissingTerms,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AnalysisResult {
    pub nominal_mm: f64,
    pub worst_min_mm: f64,
    pub worst_max_mm: f64,
    /// Mean assumes each specified normal process is centred at its nominal
    /// plus the midpoint of the corresponding asymmetric deviation interval.
    /// Do not use this to describe measured production centring.
    pub assumed_mean_mm: Option<f64>,
    pub independent_normal_sigma_mm: Option<f64>,
    pub independent_normal_three_sigma_low_mm: Option<f64>,
    pub independent_normal_three_sigma_high_mm: Option<f64>,
    /// Fraction of normal-distribution output within explicit functional limits.
    pub predicted_yield: Option<f64>,
    pub variance_contributions: Option<Vec<(String, f64)>>,
    pub worst_case_pass: Option<bool>,
}

pub fn analyze(stack: &Stackup) -> Result<AnalysisResult, AnalysisError> {
    if stack.id.trim().is_empty() {
        return Err(AnalysisError::InvalidInput("empty stackup id"));
    }
    if stack.terms.is_empty() {
        return Err(AnalysisError::MissingTerms);
    }
    if let Some((lo, hi)) = stack.acceptance_limits_mm {
        if !lo.is_finite() || !hi.is_finite() || lo > hi {
            return Err(AnalysisError::InvalidInput("invalid acceptance limits"));
        }
    }
    let mut nominal = 0.0;
    let mut worst_min = 0.0;
    let mut worst_max = 0.0;
    let mut assumed_mean = 0.0;
    let mut variance = 0.0;
    let mut variances = Vec::with_capacity(stack.terms.len());
    let mut has_complete_distribution = true;

    for term in &stack.terms {
        term.validate()?;
        nominal += term.sensitivity * term.nominal_mm;
        let scaled_low = term.sensitivity * term.deviation.lower_mm;
        let scaled_high = term.sensitivity * term.deviation.upper_mm;
        worst_min += term.sensitivity * term.nominal_mm + scaled_low.min(scaled_high);
        worst_max += term.sensitivity * term.nominal_mm + scaled_low.max(scaled_high);
        assumed_mean += term.sensitivity *
            (term.nominal_mm + (term.deviation.lower_mm + term.deviation.upper_mm) / 2.0);
        match term.independent_normal_sigma_mm {
            Some(sigma) => {
                let part = (term.sensitivity * sigma).powi(2);
                variance += part;
                variances.push((term.id.clone(), part));
            }
            None => has_complete_distribution = false,
        }
    }
    if !nominal.is_finite() || !worst_min.is_finite()
        || !worst_max.is_finite() || !variance.is_finite()
        || !assumed_mean.is_finite() {
        return Err(AnalysisError::InvalidInput("arithmetic overflow"));
    }

    let sigma = has_complete_distribution.then(|| variance.sqrt());
    let mean = has_complete_distribution.then_some(assumed_mean);
    let predicted_yield = match (stack.acceptance_limits_mm, sigma, mean) {
        (Some((lo, hi)), Some(s), Some(m)) if s > 0.0 =>
            Some((normal_cdf((hi - m) / s) - normal_cdf((lo - m) / s)).clamp(0.0, 1.0)),
        (Some((lo, hi)), Some(0.0), Some(m)) =>
            Some(if m >= lo && m <= hi { 1.0 } else { 0.0 }),
        _ => None,
    };
    let variance_contributions = if has_complete_distribution {
        Some(variances.into_iter().map(|(id, v)| (id, if variance > 0.0 { v / variance } else { 0.0 })).collect())
    } else {
        None
    };
    Ok(AnalysisResult {
        nominal_mm: nominal,
        worst_min_mm: worst_min,
        worst_max_mm: worst_max,
        assumed_mean_mm: mean,
        independent_normal_sigma_mm: sigma,
        independent_normal_three_sigma_low_mm: sigma.map(|s| assumed_mean - 3.0 * s),
        independent_normal_three_sigma_high_mm: sigma.map(|s| assumed_mean + 3.0 * s),
        predicted_yield,
        variance_contributions,
        worst_case_pass: stack.acceptance_limits_mm.map(|(lo, hi)| worst_min >= lo && worst_max <= hi),
    })
}

/// Stable approximation of the standard normal CDF (error ~1e-7).
fn normal_cdf(z: f64) -> f64 {
    if z == f64::INFINITY { return 1.0; }
    if z == f64::NEG_INFINITY { return 0.0; }
    let x = z.abs();
    let t = 1.0 / (1.0 + 0.231_641_9 * x);
    let density = 0.398_942_280_401_432_7 * (-0.5 * x * x).exp();
    let positive = 1.0 - density * (0.319_381_530 * t
        - 0.356_563_782 * t.powi(2) + 1.781_477_937 * t.powi(3)
        - 1.821_255_978 * t.powi(4) + 1.330_274_429 * t.powi(5));
    if z >= 0.0 { positive } else { 1.0 - positive }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn term(id: &str, nominal: f64, half: f64, sign: f64) -> DimensionTerm {
        DimensionTerm {
            id: id.to_string(),
            nominal_mm: nominal,
            sensitivity: sign,
            deviation: Deviation::symmetric(half).unwrap(),
            evidence: EvidenceSource::UserConfirmed,
            independent_normal_sigma_mm: Some(half / 3.0),
        }
    }
    #[test]
    fn worst_case_and_rss_reference() {
        let stack = Stackup {
            id: "G".into(), acceptance_limits_mm: Some((0.0, 1.0)),
            terms: vec![term("L", 100.0, 0.10, 1.0),
                        term("A", 30.0, 0.05, -1.0),
                        term("B", 40.0, 0.08, -1.0),
                        term("C", 29.5, 0.05, -1.0)],
        };
        let r = analyze(&stack).unwrap();
        assert!((r.nominal_mm - 0.5).abs() < 1e-10);
        assert!((r.worst_min_mm - 0.22).abs() < 1e-10);
        assert!((r.worst_max_mm - 0.78).abs() < 1e-10);
        assert!(((r.independent_normal_sigma_mm.unwrap() * 3.0)
            - (0.1_f64.powi(2) + 0.05_f64.powi(2) + 0.08_f64.powi(2) + 0.05_f64.powi(2)).sqrt()).abs() < 1e-10);
        assert_eq!(r.worst_case_pass, Some(true));
        assert!((r.variance_contributions.unwrap().iter().map(|x| x.1).sum::<f64>() - 1.0).abs() < 1e-10);
    }
    #[test]
    fn reverse_sign_and_asymmetry() {
        let s = Stackup { id: "reverse".into(), acceptance_limits_mm: None,
            terms: vec![DimensionTerm {
                id: "A".into(), nominal_mm: 10.0, sensitivity: -2.0,
                deviation: Deviation { lower_mm: -0.1, upper_mm: 0.3 },
                evidence: EvidenceSource::StandardAssumption,
                independent_normal_sigma_mm: None,
            }] };
        let r = analyze(&s).unwrap();
        assert!((r.worst_min_mm + 20.6).abs() < 1e-10);
        assert!((r.worst_max_mm + 19.8).abs() < 1e-10);
        assert!(r.predicted_yield.is_none());
    }
    #[test]
    fn missing_process_distribution_never_yields_probability() {
        let mut t = term("a", 3.0, 0.2, 1.0);
        t.independent_normal_sigma_mm = None;
        let r = analyze(&Stackup { id: "x".into(), terms: vec![t], acceptance_limits_mm: Some((0.0, 5.0)) }).unwrap();
        assert_eq!(r.worst_case_pass, Some(true));
        assert!(r.predicted_yield.is_none());
        assert!(r.independent_normal_sigma_mm.is_none());
    }
    #[test]
    fn invalid_inputs_rejected() {
        assert!(Deviation::symmetric(-0.1).is_err());
        assert!(Deviation { lower_mm: 0.1, upper_mm: -0.1 }.validate().is_err());
        let mut t = term("x", 1.0, 0.1, 1.0);
        t.independent_normal_sigma_mm = Some(f64::NAN);
        assert!(analyze(&Stackup { id: "x".into(), terms: vec![t], acceptance_limits_mm: None }).is_err());
    }
    #[test]
    fn normal_probability_bounds() {
        let r = analyze(&Stackup {
            id: "center".into(),
            terms: vec![term("a", 0.0, 3.0, 1.0)],
            acceptance_limits_mm: Some((-3.0, 3.0)),
        }).unwrap();
        assert!((r.predicted_yield.unwrap() - 0.9973).abs() < 0.0001);
    }
    #[test]
    fn deterministic_zero_sigma() {
        let mut t = term("constant", 2.0, 0.0, 1.0);
        t.independent_normal_sigma_mm = Some(0.0);
        let r = analyze(&Stackup { id: "const".into(), terms: vec![t], acceptance_limits_mm: Some((2.0, 2.0)) }).unwrap();
        assert_eq!(r.predicted_yield, Some(1.0));
    }
}

pub mod contact_projection;

pub mod bounded_lm;

pub mod disk_pattern;

pub mod rotating_pattern;

pub mod process_records;

pub mod pareto;

pub mod bounded_envelope;

pub mod copula_records;
