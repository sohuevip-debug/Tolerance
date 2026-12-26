//! Deterministic, replayable Monte Carlo scenarios.
//! Random seeds and sampling distribution are explicit; nominal B-Rep geometry
//! is not a substitute for empirical manufacturing distributions.

use crate::{analyze, AnalysisError, Stackup};

#[derive(Clone, Copy, Debug)]
pub enum Distribution {
    /// Unbounded normal law; offset is relative to the nominal, in millimetres.
    Normal { offset_mm: f64, sigma_mm: f64 },
    /// Uniform sampling inside the provided lower/upper dimension deviations.
    Uniform,
    /// Triangular distribution bounded by the deviation interval; mode is a
    /// signed deviation relative to the nominal.
    Triangular { mode_mm: f64 },
}

#[derive(Clone, Copy, Debug)]
pub struct MonteCarloConfig {
    pub seed: u64,
    pub samples: usize,
}

#[derive(Clone, Debug)]
pub struct MonteCarloResult {
    pub seed: u64,
    pub samples: usize,
    pub mean_mm: f64,
    pub standard_deviation_mm: f64,
    pub observed_min_mm: f64,
    pub observed_max_mm: f64,
    pub yield_fraction: Option<f64>,
    /// Wilson 95% interval for the estimated accepted fraction.
    pub yield_wilson_95: Option<(f64, f64)>,
}

pub(crate) struct Rng { state: u64 }
impl Rng {
    pub(crate) fn new(seed: u64) -> Self { Self { state: seed } }
    /// SplitMix64 to make deterministic scientific regression examples possible.
    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e3779b97f4a7c15);
        let mut x = self.state;
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
        x ^ (x >> 31)
    }
    /// Nonzero open unit variate, necessary for log(U) in Box-Muller.
    fn unit_open(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    pub(crate) fn standard_normal(&mut self) -> f64 {
        (-2.0 * self.unit_open().ln()).sqrt() *
            (std::f64::consts::TAU * self.unit_open()).cos()
    }
}

pub fn simulate(
    stack: &Stackup,
    distributions: &[Distribution],
    config: MonteCarloConfig,
) -> Result<MonteCarloResult, AnalysisError> {
    // Reuse exact input validation and reject fabricated or missing distributions.
    analyze(stack)?;
    if distributions.len() != stack.terms.len() {
        return Err(AnalysisError::InvalidInput("one distribution is required per term"));
    }
    if config.samples == 0 || config.samples > 10_000_000 {
        return Err(AnalysisError::InvalidInput("invalid Monte Carlo sample count"));
    }
    for (term, model) in stack.terms.iter().zip(distributions) {
        match model {
            Distribution::Normal { offset_mm, sigma_mm }
                if !offset_mm.is_finite() || !sigma_mm.is_finite() || *sigma_mm < 0.0 =>
                    return Err(AnalysisError::InvalidInput("invalid normal distribution")),
            Distribution::Triangular { mode_mm }
                if !mode_mm.is_finite() || *mode_mm < term.deviation.lower_mm
                    || *mode_mm > term.deviation.upper_mm =>
                    return Err(AnalysisError::InvalidInput("invalid triangular mode")),
            _ => {},
        }
    }
    let mut rng = Rng::new(config.seed);
    let mut mean = 0.0;
    let mut m2 = 0.0;
    let mut smallest = f64::INFINITY;
    let mut largest = f64::NEG_INFINITY;
    let mut accepted = 0usize;

    for index in 0..config.samples {
        let mut output = 0.0;
        for (term, model) in stack.terms.iter().zip(distributions) {
            let delta = match *model {
                Distribution::Normal { offset_mm, sigma_mm } =>
                    offset_mm + sigma_mm * rng.standard_normal(),
                Distribution::Uniform => {
                    let low = term.deviation.lower_mm;
                    low + (term.deviation.upper_mm - low) * rng.unit_open()
                }
                Distribution::Triangular { mode_mm } => {
                    let low = term.deviation.lower_mm;
                    let high = term.deviation.upper_mm;
                    let width = high - low;
                    if width == 0.0 { low } else {
                        let u = rng.unit_open();
                        let fraction = (mode_mm - low) / width;
                        if u < fraction {
                            low + (u * width * (mode_mm-low)).sqrt()
                        } else {
                            high - ((1.0-u) * width * (high-mode_mm)).sqrt()
                        }
                    }
                }
            };
            output += term.sensitivity * (term.nominal_mm + delta);
        }
        if !output.is_finite() {
            return Err(AnalysisError::InvalidInput("simulation numerical overflow"));
        }
        smallest = smallest.min(output);
        largest = largest.max(output);
        let count = (index + 1) as f64;
        let change = output - mean;
        mean += change / count;
        m2 += change * (output - mean);
        if let Some((lo, hi)) = stack.acceptance_limits_mm {
            if output >= lo && output <= hi { accepted += 1; }
        }
    }
    let n = config.samples as f64;
    let yield_fraction = stack.acceptance_limits_mm.map(|_| accepted as f64/n);
    let yield_wilson_95 = yield_fraction.map(|p| {
        let z = 1.959_963_984_540_054_f64;
        let z2 = z*z;
        let center = (p + z2/(2.0*n)) / (1.0+z2/n);
        let radius = z*((p*(1.0-p)/n + z2/(4.0*n*n)).sqrt())/(1.0+z2/n);
        ((center-radius).max(0.0), (center+radius).min(1.0))
    });
    Ok(MonteCarloResult {
        seed: config.seed,
        samples: config.samples,
        mean_mm: mean,
        standard_deviation_mm: (m2/n).sqrt(),
        observed_min_mm: smallest,
        observed_max_mm: largest,
        yield_fraction,
        yield_wilson_95,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Deviation, DimensionTerm, EvidenceSource, Stackup};
    fn stack() -> Stackup {
        Stackup {
            id: "gap".into(),
            acceptance_limits_mm: Some((-1.0,1.0)),
            terms: vec![
                DimensionTerm {
                    id: "L".into(), nominal_mm: 10.0, sensitivity: 1.0,
                    deviation: Deviation::symmetric(0.2).unwrap(),
                    evidence: EvidenceSource::UserConfirmed, independent_normal_sigma_mm: None,
                },
                DimensionTerm {
                    id: "A".into(), nominal_mm: 10.0, sensitivity: -1.0,
                    deviation: Deviation::symmetric(0.2).unwrap(),
                    evidence: EvidenceSource::UserConfirmed, independent_normal_sigma_mm: None,
                },
            ]
        }
    }
    #[test]
    fn same_seed_reproducible() {
        let models = [Distribution::Uniform, Distribution::Uniform];
        let conf = MonteCarloConfig { seed: 42, samples: 5000 };
        let a=simulate(&stack(),&models,conf).unwrap();
        let b=simulate(&stack(),&models,conf).unwrap();
        assert_eq!(a.mean_mm,b.mean_mm);
        assert_eq!(a.standard_deviation_mm,b.standard_deviation_mm);
        assert_eq!(a.yield_fraction,Some(1.0));
        assert!(a.observed_min_mm > -0.4 && a.observed_max_mm < 0.4);
    }
    #[test]
    fn normal_sampling_matches_sigma() {
        let models = [Distribution::Normal{offset_mm:0.0,sigma_mm:0.1},
                      Distribution::Normal{offset_mm:0.0,sigma_mm:0.0}];
        let r=simulate(&stack(),&models,MonteCarloConfig{seed:111,samples:100_000}).unwrap();
        assert!(r.mean_mm.abs()<0.003);
        assert!((r.standard_deviation_mm-0.1).abs()<0.003);
    }
    #[test]
    fn distribution_must_be_explicit() {
        let e=simulate(&stack(), &[Distribution::Uniform],MonteCarloConfig{seed:1,samples:10});
        assert!(e.is_err());
    }
    #[test]
    fn triangular_bounds() {
        let mut s=stack();
        s.terms.truncate(1);
        let r=simulate(&s,&[Distribution::Triangular{mode_mm:0.0}],
            MonteCarloConfig{seed:123,samples:1000}).unwrap();
        assert!(r.observed_min_mm>9.8 && r.observed_max_mm<10.2);
    }
}
