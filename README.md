# Tolerance-rs / 无 PMI 自动公差分析

[中文](README.zh-CN.md) · [Development plan](docs/ROADMAP.md)

**Status: active development; native integration and engineering validation are incomplete. Not a complete EZtol replacement.**

A Rust-native engineering tolerance-stackup engine intended to integrate with [Drafton](https://github.com/sohuevip-debug/Drafton), reusing its CAD-IR/OCCT exact B-Rep pipeline. The long-term scope is no-PMI assembly interpretation, engineering relation graphs, automatic functional stack-up extraction, AI-assisted engineering semantics, deterministic tolerance solvers, statistical quality prediction and cost-aware allocation.

## Implemented in the initial commit
- Signed asymmetric worst-case stackups and explicit functional acceptance limits.
- Independent normal statistical propagation only when every process sigma is explicitly supplied. Normal CDF based estimated yield and variance contributions.
- A bounded, cycle-free dimension relation graph with reversible edge directions.
- An exact-geometry exchange contract with occurrence + topology witnesses, unknown-unit rejection, plane spacing and coaxial cylinder radial clearance.
- Reproducible Monte Carlo with explicit normal, uniform, or triangular distributions, fixed seeds and Wilson confidence intervals.
- Inverse RSS tolerance allocation with explicit process bounds, known sensitivities and a declared cost surrogate.
- Headless CLI, fixtures and unit tests; standalone Windows/Linux CI.

## Current development boundary
Tolerance is independent of DFM/DFM-rs, manufacturing assessment, CAM and other unrelated analysis systems; no integration is planned. Explicit process observations and allocation costs remain inputs to its own tolerance-statistics workflows. Drafton is used for geometry, assembly identity and visualization only.

Drafton native STEP export is staged on its separate integration branch; Tolerance provides a standalone desktop workbench and existing analytical, parametric, semantic, GD&T, quality and allocation workflows. Native compilation and real industrial STEP validation, trained industrial model weights, full standards conformance, arbitrary trimmed geometry coverage and measured production-quality validation remain open. See docs/ROADMAP.md. Historical batches below describe their state when introduced, not current overall completion.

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

## No-PMI catalog and supervised baseline (experimental)
```sh
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --suggest-tolerances examples/assembly.trim.json examples/assembly.target.json examples/catalog.synthetic.json examples/assembly.process-context.json
cargo run -p tolerance-cli -- --semantic-train examples/semantic-training.synthetic.json
cargo run -p tolerance-cli -- --inspect-export examples/assembly.exchange.json examples/assembly.trim.json
tolerance --drafton-step /path/to/drafton model.step new-output-dir revision-key
```
Catalog matches exact declared process/material/grade and (min,max] dimension ranges.
Suggestions are assumptions pending confirmation, not assigned PMI or process statistics.
Training consumes labeled feature batches (labels in exact row order), family-disjoint
train/test splits, and produces a compatible model object and held-out metrics.
Save the report's `model` object separately for `--semantic-rank`. The example
catalog, data and metrics are synthetic, not standard values or industrial accuracy.
The executable wrapper requires a separately built Drafton with the staged adapter;
it has not been validated against a real STEP assembly. No cylindrical native export yet.

## Approved tolerance stack and spatial scenario
```sh
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --approved-stackup examples/assembly.trim.json examples/assembly.target.json examples/catalog.synthetic.json examples/assembly.process-context.json examples/assembly.approval.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --sdt examples/assembly.sdt.json
```
The first path requires explicit approval of every directed link, exact rule
snapshot and functional limits. The second is a first-order, fixed-projection
SDT scenario with explicit world-space pivots, twists, marginal and joint
statistics under an explicit correlated Gaussian model. The example is synthetic.
Neither workflow infers design PMI, contact compliance, measured process
distributions, full 3D collision or production quality from nominal geometry.

## Geometry-derived datum hypotheses and ideal mate sensitivity
```sh
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --datum-candidates examples/assembly.trim.json examples/assembly.cylinders.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --constraint-system examples/assembly.mobility.json examples/assembly.trim.json examples/assembly.cylinders.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --mate-sdt examples/assembly.mate-sdt.json examples/assembly.trim.json examples/assembly.cylinders.json
```
Datum hypotheses and axial span suggestions require engineering confirmation.
Export constraint rows before assigning error channels: row IDs refer to the
ordered confirmed mate list and oriented basis (translation RHS mm, rotation
RHS rad). The solver generates first-order observable measurement coefficients,
rejecting incompatible redundant inputs and measurements affected by uncontrolled
DOF. The example is synthetic and assumes ideal bilateral mates, not clearance,
compliance, collision or finite-motion simulation. The upstream Drafton native
adapter remains an unverified integration task.

## Explicit geometric zone checks and full export
```sh
cargo run -p tolerance-cli -- --brep examples/gdt.exchange.json --gdt examples/gdt.scenario.json
cargo run -p tolerance-cli -- --inspect-export examples/assembly.exchange.json examples/assembly.trim.json examples/assembly.cylinders.json
tolerance --drafton-step-full /path/to/drafton model.step new-output-dir revision-key
```
The geometric zones use an explicitly confirmed nominal orthogonal datum
frame and supplied observations. Fixed slabs and an observed straight axis
segment are evaluated against explicit bounds; material-condition bonus is
a limited scenario, not complete standards conformance. The cylinder adapter
is staged source pending actual native compilation and real STEP validation.

## Sampled form and multi-output tolerance allocation
```sh
cargo run -p tolerance-cli -- --form examples/form.circularity.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --optimize-sdt examples/assembly.sdt.json examples/assembly.sdt-allocation.json
```
Form input is explicit measured or synthetic observations, not the nominal STEP
surface. Straightness uses a finite 2D convex-hull minimum strip. Circularity
and parallel-axis cylindrical form use bounded minimum annulus search with
numerical lower/upper estimates, a computational budget, and an indeterminate
status when appropriate. The projection frame uses u=normalize(seed cross axis),
v=axis cross u; seed is world X unless |axis X|>0.8, then world Y. The box and
returned center use these coordinates relative to the supplied origin.
Neither the finite samples nor the bounded search establish global free-axis
cylindricity or whole-surface standards compliance.

Allocation minimizes an explicit reciprocal surrogate cost with symmetric
per-variable limits and all SDT worst-case output limits, reports a numerical
primal/dual gap, and re-verifies the resulting scenario. Existing Gaussian data
is discarded because a tolerance decision is not a process distribution.
No cost or yield is inferred from nominal geometry.

## Three-dimensional form and axis-position SDT
```sh
cargo run -p tolerance-cli -- --form examples/form.flatness.json
cargo run -p tolerance-cli -- --form examples/form.cylindricity.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --position-sdt examples/assembly.position-sdt.json
```
Flatness searches all unoriented normals via three charts. Cylindrical
form searches axis anchor and slopes jointly in a user-confirmed finite
world-aligned domain relative to origin; slope components are limited to
[-1,1]. Reorient the observation coordinate system for near-horizontal axes.
Both are finite-point numerical minimum-zone intervals, not whole-surface
measurement or unrestricted cylindricity certification.
Position SDT binds exact analytic nominal cylinder IDs to an explicitly
specified segment along the target axis; no trimmed length is inferred.
The shared-variable 2D zonotope is traversed at each segment end and the
larger radial bound doubled. First-order relative rigid motions only, no
datum simulator, material-condition coupling, nonlinear motion or yield.

## Prioritized locators, material allowance, finite pose
```sh
cargo run -p tolerance-cli -- --brep examples/gdt.exchange.json --datum-321 examples/gdt.datum-321.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --position-sdt examples/assembly.material-sdt.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --finite-position examples/assembly.finite-position.json
```
Ordered 3-2-1 point contacts constrain 3, 5, then 6 rigid DOF; explicit
observations, not an automatic physical datum simulator. The position SDT
material policy uses an affine size law on the same bounded variables.
Angular support partition computes the maximum position minus allowance,
and separately checks size bounds. User confirms feature role and condition.
The finite pose uses axis-angle rigid transforms on both cylinders and
checks the specified segment, not a contact equilibrium or worst-case search.
No standard compliance, trim span or process distribution is inferred.

## Joint translation contacts
```sh
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --translation-contact examples/assembly.translation-contact.json examples/assembly.trim.json examples/assembly.cylinders.json
```
Fixed nominal orientations; bounded translations on multiple occurrences.
Cyclic Dykstra projections combine signed parallel-plane gap slabs,
full-band parallel cylinder radial disks and finite axial-overlap slabs.
Explicit radius deviations and minimum clearance are review inputs.
Finite projected polygon overlap is rechecked at the resulting poses,
not enforced during iteration. At least one fixed occurrence is required.
Negative ideal radial budgets and insufficient band lengths are rejected.
A nonconverged or unverified result is not a proof of global infeasibility.
Reported gaps are nominal analytic values within solver residual; geometric
error sums are diagnostic, not certified uncertainty intervals. No force,
compliance, general angular motion, trim collision or full-solid verification.

## Bounded finite rigid pose contact
```sh
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --rigid-contact examples/assembly.rigid-contact.json examples/assembly.trim.json examples/assembly.cylinders.json
```
Local damped least-squares feasibility over translation and axis-angle rotation,
with reviewed per-coordinate bounds, fixed occurrence, and rotation length scale.
Confirmed finite plane and full cylinder witnesses are revalidated. The solver
aligns opposed planar normals and parallel axes, checks signed vertex gap bounds,
radial centerline clearance and finite axial overlap; projected planar overlap is
verified only after solving. Angular tolerance must be at most 1e-7 rad; this is
a nominal near-parallel mate model, not general skew-cylinder collision.
No global infeasibility, optimality, force equilibrium or full-solid collision
claim. Geometry reconstruction errors are diagnostics, not propagated bounds.

## Native B-Rep integration and no-PMI draft workflow (development only)
- Drafton adapter is wired into [tolerance-native-integration](https://github.com/sohuevip-debug/Drafton/tree/tolerance-native-integration); Drafton main is untouched.
- Kernel solid common-volume analysis of eligible pairs, with explicit pose/threshold/budget, failures and coverage reported. No distance or generalized collision proof.
- Multi-target model drafting binds an explicit functional target, nominal axial path, finite contacts, supplied semantic-model score and traceable catalog suggestions. Low-score links are flagged; model scores do not select alternate paths or certify design intent.
- Draft approval templates keep all edges unconfirmed, unresolved deviations and functional limits absent, and reviewer blank. The existing approval and stack-up evaluator remains the downstream gate.
- Native compilation, tests, real STEP coverage and industrial model training are pending. No build or test executed for this batch.

## Native Rust engineering workbench (development source)
- New crates tolerance-workbench (project / job service) and tolerance-desktop
  (eframe/egui 0.38 + wgpu). Both are workspace members. No separate geometry
  parser; uses existing Drafton STEP export and Tolerance headless executable.
- Versioned JSON project, document revision, exact exchange and planar/cylindrical
  sidecars, job inputs, SHA-256 provenance and saved report. Reads reject
  malformed project versions; report freshness is checked when loading/running
  or exporting, not a continuous filesystem watcher. Executables must be chosen
  explicitly; subprocess invocation uses argument arrays, not shell strings.
- Assembly occurrence tree and stable FaceKey selection; finite planar polygons
  and full-cylinder bands shown as colored line schematics with orthographic
  and isometric projections, click selection and zoom. This is not a shaded
  solid CAD viewport, HLR or native collision visualization. Preview capped.
- Thirteen existing analysis workflows exposed. Background worker executes CLI
  jobs, keeps raw JSON and binds input/executable hashes. Report record browsing,
  related face selection, export of raw report and provenance envelope; editable
  approval/axis-position/mate-SDT/draft request templates. Existing review gates
  remain in the backend. Editing or saving JSON never grants approval.
- Native desktop development only. No compilation, runtime verification, CI or
  Windows release executable in this batch. No proprietary UI copied.
