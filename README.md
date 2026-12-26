# Tolerance-rs / 无 PMI 自动公差分析

[中文](README.zh-CN.md) · [Development plan](docs/ROADMAP.md)

**Status: Phase 1 foundational implementation, not a complete EZtol replacement.**

A Rust-native engineering tolerance-stackup engine intended to integrate with [Drafton](https://github.com/sohuevip-debug/Drafton), reusing its CAD-IR/OCCT exact B-Rep pipeline. The long-term scope is no-PMI assembly interpretation, engineering relation graphs, automatic functional stack-up extraction, AI-assisted engineering semantics, deterministic tolerance solvers, statistical quality prediction and cost-aware allocation.

## Implemented in the initial commit
- Signed asymmetric worst-case stackups and explicit functional acceptance limits.
- Independent normal statistical propagation only when every process sigma is explicitly supplied. Normal CDF based estimated yield and variance contributions.
- A bounded, cycle-free dimension relation graph with reversible edge directions.
- An exact-geometry exchange contract with occurrence + topology witnesses, unknown-unit rejection, plane spacing and coaxial cylinder radial clearance.
- Reproducible Monte Carlo with explicit normal, uniform, or triangular distributions, fixed seeds and Wilson confidence intervals.
- Inverse RSS tolerance allocation with explicit process bounds, known sensitivities and a declared cost surrogate.
- Headless CLI, fixtures and unit tests; standalone Windows/Linux CI.

## Not implemented yet
Direct runtime loading of Drafton documents/STEP; CAD assembly contact discovery; automatic functional datum selection; AI trained models; automatic standards-library allocation; 2D/3D tolerance solvers; GD&T semantics; process-data-backed quality prediction; optimization; Drafton ribbon and visualization. These are tracked in docs/ROADMAP.md.

## Build
```bash
cargo test --workspace --all-targets
cargo run -p tolerance-cli -- --example
cargo run -p tolerance-cli -- --csv examples/axial_gap.csv --limits 0 1
```

**Safety of claims:** Nominal B-Rep geometry cannot reveal design tolerances, process distributions, or functional intent. No missing values are fabricated. Probabilistic output is disabled without complete process sigma data. Calculated quality is a scenario estimate, not a measured capability claim.

## Drafton integration boundary
Drafton currently has a desktop binary crate, not a reusable root library; its `cad-ir-consumer` exposes `ConsumedScene`, `ConsumedExactGeometry`, instance transforms, and stable source-OCCT identity maps. The `tolerance-drafton-bridge` crate intentionally defines an exchange contract only. The next phase will implement the adapter in the Drafton integration tree, applying occurrence transformations and verifying exact geometry and units. It must **not** separately parse STEP or treat display meshes as accurate B-Rep.

## License
AGPL-3.0-only (existing repository license). Drafton's own license is PolyForm-Noncommercial-1.0.0: before any source linking or distribution, perform a license-compatibility review. The initial bridge is kept decoupled rather than claiming that a potentially incompatible static link is already permitted.

## Batch 2: B-Rep exchange and candidate assembly relations

Versioned JSON accepts local analytic faces and rigid column-major occurrence placements;
rejects unknown units and ambiguous identities. Bounded support-surface relation scan
produces hypotheses, not verified finite contact. Confirmed axial dimensional links
with explicit deviations produce auditable signed stack-ups and functional limit checks.

```sh
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --axial examples/assembly.axial.json
```

The examples are synthetic; no production STEP assembly was ingested. A Drafton-side
adapter source module is staged in [integrations/drafton](integrations/drafton), not
wired into or compiled with the Drafton executable. AI inference, finite trim-aware
contact, GD&T and native integration acceptance tests remain future work.
