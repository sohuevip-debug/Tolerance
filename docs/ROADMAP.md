# Implementation roadmap / 研发计划

## Architectural constraints
1. Drafton CAD-IR/OCCT is the one canonical input and exact-geometry source; no separate STEP importer.
2. Distinguish product definition from occurrence; preserve world transform, original topology IDs, source precision and unit conversion.
3. No Mesh-only or ambiguous topology will be used for exact tolerance claims.
4. Explicit provenance for nominal geometry, design tolerance, standards assumptions, measured process distributions, and AI candidate inference.
5. Rust first, native Windows x64; no runtime Python dependency; no duplicate geometry kernel.
6. Verify AGPL vs Drafton PolyForm-NC before source-level integration/distribution.
7. Tolerance is a standalone tolerance analysis product. Do not integrate DFM, DFM-rs, manufacturing feasibility/assessment, CAM or other unrelated analysis modules. Drafton remains the geometry/assembly/display source only. Explicit user-supplied process distributions, observation records and allocation costs are inputs to Tolerance's own statistical and optimization analyses, not an external manufacturing-module integration.

| Phase | Deliverables | Gate |
|---|---|---|
| P1 foundation | core stackups, interval arithmetic, statistics, graph, DTO, CLI | reference analytic tests and CI |
| P2 exact input | Drafton-side cad-ir-consumer adapter, coordinate transforms, topology witness, unit normalization, plane/cylinder extraction | real B-Rep geometry reference checks |
| P3 ARG | broad-phase search, precise contact/coaxial/planar constraints, confidence+DOF, reversible relations | positive/negative assembly fixtures |
| P4 chains | datum selection, manual target picking, bounded K candidate paths, loop closure, 1D axial/radial | hand-authored reference chains |
| P5 standards | licensed ISO/GB/ASME tables and validity ranges, process capability scenarios, explicit user confirmation | table crosschecks / no provenance downgrade |
| P6 AI | optional GNN assembly semantics, feature/datum ranking, abstention and calibration | held-out assemblies and confidence calibration |
| P7 2D/3D | Jacobian/SDT, covariance, non-linear contact, reproducible Monte Carlo and correlations | analytic+OTAF comparative tests |
| P8 GD&T | datum reference frames, material conditions, feature tolerance zones, form deviation | standard and NIST reference cases |
| P9 tolerance statistics and allocation | measured capability, sensitivity, yield-cost constraints, allocation | scenario/real inspection comparisons |
| P10 UI | Drafton ribbon, tree+3D/2D linked highlighting, reports, optional PMI writeback | Windows Release and real assembly end-to-end |

## First next integrations
- Add Drafton-side conversion from `cad_ir_consumer::ConsumedExactGeometry` plus `ConsumedModelRef` and `world_transform`.
- Use `occt_face_ids`, `occt_edge_ids`, `occt_vertex_ids`; reject ambiguous reverse mappings.
- Gate on `GeometryCapabilities` from `src/exact_geometry.rs`; never reconstruct approximate CAD tolerances from display meshes.
- Obtain world-space planes and cylinders through a narrow query trait from Drafton's existing OCCT service, not duplicate shape extraction.
- Implement alignment-respecting contact search and functional-target candidate ranking; require confirmation of engineering function.
- Run real STEP assembly regression with 100 / 1,000 / full-sample gates and report precision/recall, chain closure, runtime and memory.

## Second implementation batch: exact exchange and first ARG / axial workflow

- P2: versioned JSON exchange v1; definition/occurrence separation, column-major rigid placement,
  millimetre conversion, reverse-map ambiguity and unknown units checks. Drafton source adapter
  staged under integrations/drafton, not integrated or compiled with Drafton yet.
- P3: bounded deterministic analytic support-plane and coaxial-cylinder candidate search.
  No finite trimmed-face overlap, material-side, contact, or mating DOF claims yet.
- P4: user-confirmed axial graph, nominal dimension extraction along common world direction,
  explicit deviations and link confirmation, signed path closure and WC/RSS analysis.
- Real STEP/native adapter gate, precision/recall corpus, automatic functional/datum inference,
  trim-aware contact, feature recognition, AI training/inference, standards and 3D/GD&T remain open.

## Radial scenario increment
Confirmed cross-occurrence coaxial hole/shaft radial stackup, explicit diameter deviations and sigma conversion, closure and negative tests. No automatic fit classification or trimmed contact claim.

## Finite planar contact and nominal path increment
- Document-scoped trim sidecar: exact single convex straight-edge outer loop (no holes), world-mm vertices and explicit outward normals. Invalid polygons, stale references and unsupported trim evidence rejected or skipped.
- Convex support-plane projection, opposing exterior normals, finite overlap area and separation bound. Output remains an engineering contact hypothesis, not full solid interference or assembly DOF proof.
- Nominal-only axial path suggestion: same occurrence axial dimensions and finite contact candidates, bounded shortest-path search; no guessed tolerances or inferred yield. Target is explicitly selected. Radial analysis is available via CLI.
- Commands: `--contacts examples/assembly.trim.json`, `--propose examples/assembly.trim.json examples/assembly.target.json`, `--radial examples/assembly.radial.json` after `--brep examples/assembly.exchange.json`.
- The supplied sidecar is synthetic. Drafton extraction of exact trimmed boundaries, material side verification, cylindrical finite extent and collision checks still need native adapter integration and real assembly tests. AI semantic ranking is not yet implemented.

## Finite cylindrical fit increment
Exact full cylindrical bands with explicit material side and axis endpoint witnesses. 
Filter same occurrence/same material side, angular mismatch, finite axis offset, zero 
axial overlap and excessive nominal radial clearance. Output candidates require engineering
confirmation, not automatic hole/shaft design intent or collision claims. Synthetic 
`--fits examples/assembly.cylinders.json` exercises the positive and negative cases.
Native extraction, material side inference and calibrated AI remain open.

## Native planar extraction and ideal-mate mobility increment
- Drafton integration source optionally exports a planar trim sidecar using canonical
  loop/coedge identities, OCCT degree-one curve and endpoint checks, plane/area parity
  and point containment for material side. Initial scope native-mm rigid occurrences
  and one convex straight-edge outer loop. It is staged, not native-compiled.
- Mobility: engineer-confirmed bilateral ideal planar/cylindrical mates must have
  finite geometric evidence. Reference-origin rigid body twist Jacobian, numerical
  rank, remaining instantaneous DOF and redundant rows. Not a unilateral contact,
  interference, clearance or finite-motion solver. Current budget 64 occurrences.
- CLI `--dof examples/assembly.mobility.json examples/assembly.trim.json examples/assembly.cylinders.json`
  after `--brep examples/assembly.exchange.json`. Synthetic tests, actual Drafton
  runtime/native regression pending; no AI inference claim.

## Semantic feature and optional model inference increment
Versioned eight-channel dimensionless features from finite relation geometry; optional
external-model linear ranker in Rust with schema and normalization checks, raw scores
and explicit abstention threshold. Neither trained weights nor calibrated probabilities
are shipped; the example coefficients are synthetic test inputs only. Model output
cannot auto-confirm mates, set tolerances or alter deterministic stack-up results.
A production data corpus, feature/label curation, trained GNN, held-out evaluation and
calibration remain open. Use `--semantic-features` or `--semantic-rank` with the two
trim sidecars; reference length and model training-data identifier must be explicit.

## No-PMI rule suggestions, trainable baseline and native-export orchestration
- P5: revisioned user-supplied mm catalog, exact process/material/grade context,
  nonoverlapping (min,max] size ranges, asymmetric deviations with signed reversal,
  source trace and abstention. Contact deviations are never inferred. No ISO/GB/ASME
  table is shipped; synthetic examples are only regression inputs, no process sigma.
- P6: deterministic Rust logistic-linear training baseline using labeled feature
  batches and explicit document/family-disjoint holdout, per-split both-class gate,
  train-only scaling and held-out confusion/precision/recall/F1. Score is not a
  calibrated probability; candidate recall before the classifier is not measured.
  Export the returned model object for --semantic-rank. Real labels and GNN pending.
- P2/P3: --drafton-step invokes the staged headless adapter from an explicitly
  supplied executable, writes new exchange/trim/report directory and validates
  revision, exact-face contract, trim coverage and planar candidates. --inspect-export
  also checks existing files. The native Drafton build and real STEP run are still
  pending; cylindrical sidecar export is not implemented.

## Approved catalog scenario and first-order spatial propagation
- P4/P5: recompute the nominal path from verified exchange and finite planar trim,
  bind all directed edges to explicit review, catalog revision, source, nominal
  value and exact signed deviation, require manual source for contact allowance.
  --approved-stackup evaluates deterministic WC and acceptance; no process
  distribution or native PMI inferred. The revision key must identify exact input.
- P7: explicit scalar variables drive endpoint small-displacement twists,
  projected fixed-direction measurements produce multi-output Jacobian and
  interval bounds. Shared variables are combined before propagation.
  Explicit Gaussian means/sigmas/correlation factor, PSD validation, covariance,
  marginal acceptance and seeded joint Gaussian Monte Carlo with Wilson bounds.
  Small-angle limit checks interval and six-sigma envelope; unbounded Gaussian
  tails still lie outside any finite validity region. Measurements use confirmed
  face references and support-surface membership, not finite trim membership.
  The scenario supplies pivots and per-endpoint influence coefficients; no
  automatic mate-constrained SDT/assembly solution, evolving axes or collision.
  --sdt exercises synthetic 3D spatial geometry and two projected outputs.

## Datum/target candidates and constraint-driven SDT
- P3/P4: finite verified planar contact and full-band fit candidates provide
  datum face/axis hypotheses with matched face IDs. Bounded two-part axial
  span suggestions select opposing parallel supports behind mating surfaces;
  endpoint trim and functional intent not established. Candidate ordering uses
  contact overlap, not calibrated semantic confidence.
- P7: expose the same confirmed ideal bilateral mate Jacobian used by mobility,
  with stable row IDs tied to ordered mate list, reference direction, anchor
  and RHS unit. Explicit process error variables specify row perturbations;
  all unassigned rows require an explicit ideal-zero assumption. Solve A X=B
  with numerical rank parity and residual checks, reject inconsistent redundant
  errors, test output observability against constraint nullspace and refuse
  uncontrolled measurements. Auto-generate endpoint SDT coefficients and reuse
  the correlated statistical solver. Gauge-fixed sensitivities only; remaining
  free motion is not bounded. Native cylindrical extraction, non-linear contact
  and GD&T standard semantics are still pending.

## Full-cylinder adapter and explicit geometric-zone scenarios
- Native staged cylinder export: canonical full-band topology / native exact
  p-curve basis and seam checks, geometric parity, material-side probes. New
  optional cylinder sidecar and full inspection/fit/datum report, old planar
  command preserved. Native adapter is not built by standalone CI.
- P8 initial nominal orthogonal three-plane datum reference frame (explicit face
  references/signs); sampled fixed-normal form, fixed parallel/perpendicular
  oriented slabs, explicit observed axis segment cylindrical-position zone.
  User-provided material condition, internal/external role and size limits give
  bonus scenario calculation; out-of-size observations fail, trace inputs.
  These are explicit geometric zone checks, not a complete ASME/ISO GD&T
  implementation, minimum-zone flatness fitting, physical datum simulator,
  derived median line, virtual condition, or whole-surface conformance.

## Sampled form and multi-output allocation
- P8: 2D minimum strip from convex hull, section circularity and fixed-direction
  cylindrical radial form with finite center-box branch-and-bound, numerical
  interval, error budget and three-way evaluation. Explicit observation source;
  not full free-axis minimum-zone GD&T or native measurement acquisition.
- P9: convex multi-output worst-case SDT allocation for symmetric variables,
  explicit cost evidence and process width bounds; numerical primal/dual gap,
  conservative feasibility checks and independent final SDT re-evaluation.
  Not a calibrated manufacturing cost model. Gaussian predictions invalidated.
- Pending: GD&T/SDT geometric error mapping, free-axis form/flatness, a real
  native Drafton STEP regression corpus and original desktop workspace.

## Three-dimensional form and axis-position propagation
- P8: sampled minimum slab across all normal charts, bounded 4D center/slope
  search for inclined cylindrical axes, numerical error intervals, point-cell
  budget and inconclusive results. Full unrestricted free-axis search and
  whole-surface conformance remain outside scope.
- P8/P7 coupling: explicit confirmed exact nominal cylinder target/reference,
  explicit target stations, relative endpoint SDT, 2D shared-variable
  zonotope radial extrema and worst-case diameter. No automatic datum
  priority, finite trim verification, standard position interpretation or
  joint radial process probability.

## Prioritized point locators, affine material coupling, finite poses
- P8: ordered 3-2-1 explicit locator observations on nominal exact feature
  IDs, conditioning and residual checks. Physical datum simulators pending.
- P8/P7: material-condition affine size/position coupling over the common SDT
  variable box, angular support partition and separate size interval acceptance.
  No full GD&T standard semantics, automatic material side, or datum shift.
- P7: finite rigid axis-angle pose for both target and reference and exact
  axis segment radial extrema. Nonlinear contact/clearance solve and finite
  worst-case search pending.

## Joint contact translation constraints
- P7: convex projection for multi-occurrence bounded translations with fixed
  orientations, explicit anchored part, parallel planar gap and cylindrical
  fit constraints, explicit radius offsets, finite axial overlap constraints.
  Verify finite planar trim overlap after solving, report signed nominal
  clearances and residuals. No proof of infeasibility at iteration limit.
- Remaining: general SE(3) contact solving, full-solid interference via the
  native B-Rep kernel, real STEP regression, semantic auto-model generation,
  desktop workspace.

## Bounded finite six-variable rigid pose
- P7: local bounded damped least squares with numerical Jacobian and projected
  trial steps; finite rotation and translation per occurrence, explicit fixed
  pose, confirmed exact finite trim mates and final geometry verification.
  Covers opposed planar and parallel cylindrical final configurations only,
  no contact forces or general SE(3) collision solver.
- Pending: native full-solid interference, real STEP corpus, automatic
  semantic model construction and original desktop workspace.

## Native B-Rep integration and no-PMI draft workflow (development only)
- Drafton adapter is wired into [tolerance-native-integration](https://github.com/sohuevip-debug/Drafton/tree/tolerance-native-integration); Drafton main is untouched.
- Kernel solid common-volume analysis of eligible pairs, with explicit pose/threshold/budget, failures and coverage reported. No distance or generalized collision proof.
- Multi-target model drafting binds an explicit functional target, nominal axial path, finite contacts, supplied semantic-model score and traceable catalog suggestions. Low-score links are flagged; model scores do not select alternate paths or certify design intent.
- Draft approval templates keep all edges unconfirmed, unresolved deviations and functional limits absent, and reviewer blank. The existing approval and stack-up evaluator remains the downstream gate.
- Native compilation, tests, real STEP coverage and industrial model training are pending. No build or test executed for this batch.

## AI-weighted paths, functional gap hypotheses and shared axial variables

`--draft-model` now selects a positive-cost Dijkstra path: one cost unit
per same-occurrence dimension and `2 - tanh(raw_score)` per accepted
finite contact. Missing or abstained contact links are excluded. This is a
heuristic ranking, not calibrated probability or real design intent.
`--approved-stackup` revalidates any explicitly approved simple connected
path against the current exact geometry and catalog. Legacy shortest paths
are still accepted when valid. No AI-selected path is automatically approved.

```sh
tolerance --brep exchange.json --discover-targets planar-trim.json cylinder-trim.json model.json target-policy.json
tolerance --brep exchange.json --shared-stackup planar-trim.json catalog.json context.json shared-scenario.json
tolerance --brep exchange.json --optimize-shared planar-trim.json catalog.json context.json shared-scenario.json allocation-policy.json
```

Target policy fields: document_key, min_gap_mm, max_gap_mm, min_overlap_mm2,
max_pair_checks (1..200000), max_path_checks (1..128), max_targets (1..100
and no larger than max_path_checks). Output is opposed planar gap hypotheses
with finite overlap and a viable ranked contact/dimension path; the caller
can extract draft_request for --draft-model. No obstruction checks or
automatic functional limits. Truncated candidate and path search is reported.

Shared scenario fields: document_key, reviewer, sharing_source, targets.
Each target has id, target (existing Target schema), approval (existing
Approval schema), variable_ids (one explicit ID for each approved path edge).
Repeated physical IDs must match canonical occurrence-specific face endpoints,
exact normalized direction modulo sign, signed bounds, edge kind and origin.
The same canonical dimension cannot be given different independent IDs.
Different occurrences of the same definition are not silently merged.
Outputs include a shared signed Jacobian and worst-case intervals; no yield.
For optimization, reuse the existing multi_allocation policy, with variables
in report order and mm units. The policy supplies the cost and process
bounds. Proposed symmetric intervals are independently checked against all
functional limits and are not applied to reviewed approvals.

Development-only delivery: source was not compiled or tested.

## Radial size fits and spatial kinematic drafts (development only)
- `--draft-radial <trim.json> <cylinders.json> <request.json> <model.json> <diameter-catalogs.json> <context.json>`
  reuses exact full cylindrical bands, material side, finite overlap and the
  existing linear semantic ranker. The request contains document_key and
  max_targets (1..100). Diameter catalogs contain scope_source, hole_diameter,
  shaft_diameter (each the existing Catalog schema). A scope source is required;
  no axial catalog is automatically treated as a diameter standard, and no ISO
  fit class is inferred. Abstained and unsupported coaxial size pairs are counted.
  Each target supplies an unconfirmed approval_template and axis_position_template.
- `--approved-radial <cylinders.json> <diameter-catalogs.json> <context.json> <approval.json>`
  revalidates bands, role, dimensions and catalog/manual evidence, checks positive
  manufactured size intervals and delegates radial propagation to the existing
  solver. Diameter sensitivities are +0.5/-0.5. Report distinguishes signed
  size-clearance classes; not minimum physical clearance, form/position error,
  full collision or ISO fit certification. Probability is intentionally absent.
- `--draft-spatial <trim.json> <cylinders.json> <request.json>` takes mobility
  (existing explicitly confirmed MobilityScenario), targets (id, source, target
  using the existing Target schema, optional limits_mm), max_linear_rotation_rad.
  Finite planar trim clipping finds a common projected point, then maps it back
  to both nominal planes. The existing normalized mate Jacobian yields a
  compatible independent row-coordinate basis, with dependent RHS coefficients
  reconstructed and unit-adjusted. Its mate_sdt_template is deliberately
  unapproved: bounds and source must be supplied, measurements confirmed and
  unassigned ideal rows explicitly reviewed. Feed the completed template to
  --mate-sdt. These are mathematical coordinates, not discovered physical GD&T
  variables; free motions may prevent observability. Axis-position templates
  select the full shaft band stations and suggest the hole axis reference for
  review; provide explicit tolerance, effects, material policy if needed, then
  use --position-sdt. No tolerance, datum priority or process distribution is
  invented.
- No compilation or tests for this batch.

## Shared-variable mixed spatial / size / fit analysis (development source)

```sh
tolerance --brep exchange.json --joint-fit planar-trim.json cylinder-trim.json scenario.json
tolerance --brep exchange.json --optimize-joint-fit planar-trim.json cylinder-trim.json scenario.json allocation-policy.json
```

Scenario uses existing confirmed mobility, reviewer, source,
unassigned_rows_are_ideal, inputs (mate_sdt Input), max_linear_rotation_rad,
planar_measurements (existing confirmed mate_sdt Measurement with limits),
diameters (face, confirmed, source, diameter_limits_mm,
coefficients_mm_per_unit in input order), fits (id, hole, shaft, confirmed,
source, minimum_projected_radial_clearance_mm, optional
maximum_axis_position_diameter_mm), and optional process.

The same error variables enter one reviewed ideal-mate Jacobian and signed
diameter coefficient rows. Size-only variables have empty mate channels but
must bind a reviewed diameter. Planar points are checked against finite
convex trim. Hole/shaft roles and overlap are re-derived from exact full
cylindrical bands. The solver generates axis probes at both ends of the
nominal projected overlap, rejects observables dependent on uncontrolled
nullspace motion, and computes the worst margin over the common variable box.
Projected radial clearance = (hole diameter - shaft diameter)/2 minus
transverse relative axis offset norm. Position diameter is twice the norm.
Both are linearized circular-section models; the convex norm along the nominal
segment makes endpoints sufficient for lower clearance and upper offset in
this model. Fixed station ranges, projection of tilted sections, finite
engagement changes, form imperfections and complete solid collision are not
covered. This is not a full ISO/ASME GD&T interpretation or verified manufacturing
quality.

Process is optional:
- `{"kind":"gaussian","model":...}` uses existing sdt Gaussian schema with
  explicit means, sigmas, full correlation, source and monte_carlo seed/samples.
- `{"kind":"empirical","source":"...","samples":[[...],...]}` uses complete
  joint variable records in the reviewed input order, never independently
  resampling columns. Out-of-box records are unknown, not counted as accepted
  or rejected. Reports list per-constraint rejection counts, conditional
  pass fraction and all-record pass fraction bounds. Gaussian Wilson interval
  only if all records are in the reviewed domain. No real process-yield claim.

Allocation uses existing multi_allocation policy in input order, with matching
IDs/units and explicit positive cost/process bounds. Conservative symmetric
triangle-inequality envelopes of all mixed constraints are solved together.
The maximum policy box must respect the SDT small-angle bound. Final mixed
margins are recomputed for the proposed allocation. It does not change approved
inputs or infer new manufacturing distributions. An envelope that fails does
not establish global infeasibility of the original mixed problem.

No compilation, test or regression executed for this delivery.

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

## Placed display mesh and graphical engineering review (development)
- Drafton integration branch exports optional display-mesh.json in the same
  canonical STEP import: already placed world-mm viewport triangles, budgets,
  diagnostics and optional analytic TopologyId per triangle. Nonanalytic,
  hybrid-source or ambiguous triangle IDs remain unbound. Native branch commit
  8eb4d13aa7c39da7838be77337d2c69c0733a9fe. Drafton main unchanged.
- New CLI --drafton-step-display; existing --drafton-step-full remains
  compatible with previous Drafton executables. New desktop import uses the
  updated branch. Existing projects may attach optional mesh JSON; mesh is
  revision checked, validated against exact FaceKeys and excluded from solver
  inputs. Display mesh has separate digest during load.
- Desktop shaded preview uses bounded CPU depth-buffer rasterization in an egui
  texture, with orthographic/isometric projections, triangle shading, visible
  pixel picking and analytic face highlighting. It uses real Drafton triangles
  but is not Drafton's full GPU renderer, does not implement HLR, and may report
  incomplete raster/mesh coverage. Unbound faces can be displayed, not selected
  as verified analysis faces. Original trim schematic remains available.
- Ordered axial chain display and structured axial/radial approval editing,
  with nominal values read-only, explicit limits/deviations/evidence/reviewer,
  row confirmation cleared on deviation/evidence edits. Raw JSON remains
  available. Save submits nothing; existing backend approval gates apply.
- Worst-case interval / acceptance range visualization, interval-width share
  (not statistical variance), mixed functional margins and joint process
  record counts including unknown. No inferred probability curves.
- No compilation, test, CI or Windows binary produced in this batch.

## Unified AI recommendations, occurrence loops and interactive dimensions
- New --auto-model <planar-trim> <cylinder-trim> <request> <semantic-model>
  <axial-catalog> <diameter-catalogs> <context>. The request contains
  document_key, network (max_edges 1..20000, max_cycles 1..512,
  max_cycle_length 2..256), gap_policy (existing discover-targets policy),
  radial (existing draft-radial request), and optional explicit_targets
  (existing model_draft FunctionalTarget entries). One rank report supplies
  all semantic scores and abstentions for the graph, axial and radial drafts.
  Explicit targets take priority, duplicate inferred targets are omitted, and
  merge budget is 100. No new functional limits or process data are inferred.
- Ranked occurrence multigraph, components, maximum-score spanning forest
  and fundamental cycles including distinct parallel links. Abstained links
  are displayed but not included in the forest. Cycle lengths/counts bounded,
  output omissions marked. The graph is a relation hypothesis, NOT mechanical
  closure, constraint independence or a solvable dimensional cycle. A small
  network can emit an unconfirmed mobility template with no fixed occurrence.
- Desktop unified analysis job with network, axial, radial and functional gap
  sections, schematic graph, cycle filtering, relation selection and exact
  face association. User may create and edit a request JSON; initial min/max
  gap and overlap are only search settings, not acceptance limits.
- Select two exact planar faces via tree or visible triangle pick; enter
  functional source, choose start/end and direction, create a nominal
  dimension and shortest geometry-backed path. Uses common finite projected
  polygon witness where available, otherwise labeled support-only dimension.
  Nominal dimension is analytic B-Rep spacing, not projected screen length.
  The same annotation overlays both depth-buffer mesh view and trim schematic.
  No path still yields a nominal witness plus explicit error. Selected target
  or request can be exported and attached to AI axial workflow. The annotation
  is transient and is cleared on geometry reload; export persists the target.
- Still no full Drafton GPU renderer migration, complete GD&T annotation,
  automatic physical mate approval or process-aligned model training. No
  compilation, testing, runtime inspection or binary generation for this batch.

## Confirmed mate constraint audit and AI datum / GD&T draft
- New `--constraint-audit <trim.json> <cylinders.json> <mobility.json>` after `--brep <exchange.json>`. Reuses confirmed finite-evidence ideal-mate Jacobian; no automatic mate confirmation. Budget 192 columns / 256 rows. Reports independent row IDs, incremental mate rank, dependent-row RHS compatibility equations, and an orthonormal right-nullspace twist basis with residual checks. Translation coordinates are at the scenario reference origin, per arbitrary normalized mode amplitude. Physical RHS conversion is mm/reference_length or radians. Rank contributions depend on mate order; no conflict, finite travel, unilateral contact or actual manufacturing displacement is inferred.
- Unified automatic model adds `datum_drafts`. Uses non-abstained finite planar contact evidence from the same AI ranking. Separately considers occurrence-specific orthogonal plane triples, prioritizes best raw relation scores, makes a right-handed nominal frame (tertiary sign may reverse), and reuses the exact same nominal frame builder as the confirmed GD&T check. At most 16 contact faces / 3 frames per occurrence, 128 frames overall and 64 nominal zone hints per frame. Omitted search coverage is reported. No full cylinder datum simulator or inferred datum priority proof.
- Nominal zone hints include parallel slab / plane profile for compatible planes, axis position / axis parallelism for aligned cylinders. All tolerance values remain null, observations required; the exported GD&T template intentionally has empty reviewer/checks. User must enter sources, tolerances, observations and confirm each check.
- Explicit GD&T evaluation adds `plane_profile_fixed` (symmetric fixed nominal planar zone: twice maximum absolute signed point-to-plane distance) and `axis_parallelism` (floating, datum-parallel diameter zone enclosing the explicit observed segment: length of perpendicular projected segment). These are limited observation models, not full standardized inspection or whole-feature certification.
- Desktop exposes Constraint Audit and Confirmed GD&T jobs, structured mate/rank diagnostics, closure terms, free twist basis, datum frame priorities, nominal zone candidates and exact-face picking. Edit and export GD&T template via report UI. No motion animation or geometric interference result is implied.
- Source development only: no build, compiler check, unit/integration tests, CI execution or binary packaging.

## Finite hole-pattern hypotheses and reviewed common-translation position zones
- Reuse the finite full cylindrical band validation from the fit subsystem; no independent kernel or mesh inference. Unified model adds `hole_patterns`, grouping same-occurrence internal bands by parallel analytic axes, near-equal nominal radius and common axial span. Search threshold 1e-5 mm is a nominal grouping policy, not manufacturing tolerance. Classify equal-pitch linear, orthogonal rectangular grid, equal-angle circular (4+ members), or unclassified parallel group; omit ambiguous coaxial groups. Bounded greedy grouping, up to 128 internal bands per occurrence, 32 members per candidate and 128 candidates. Explicit omissions and unsupported trim counts. No claim of native CAD feature history or exhaustive subset detection.
- Reuse non-abstained hole/shaft relation scores as per-member evidence. A compatible automatically proposed datum may prefill the pattern template, but reviewer, engineering confirmation, allowed common translation, actual observations and tolerances remain required.
- New `--brep <exchange.json> --pattern-position <cylinders.json> <scenario.json>`: reviewed 2..32 distinct internal cylindrical bands on one datum occurrence, parallel to one nominal datum-frame axis. Explicit observed straight axis endpoints are projected relative to each nominal line at the corresponding datum-axis station. Fixed upper tier is evaluated without floating; lower tier uses one bounded common transverse translation for all observed endpoints (no per-hole freedom). Per-tier diameter limits; optional explicit internal-feature MMC/LMC bonus with independently enabled fixed/floating application; out-of-limit observed sizes fail the joint scenario.
- Core disk intersection/minimax search covers circle center and pair boundary witnesses, checks all constraints, then searches least maximum radial excess within the explicit translation cap. Report includes actual bounded shift, recomputed witness excess, numerical lower estimate, uncertainty band, per-hole residuals and tier status. Near-band cases require review. Numerical failure estimate is not certified interval arithmetic. No rotation, full composite position standard interpretation, datum simulator, feature-surface conformance or manufacturing distribution inference.
- Desktop: unified Hole Patterns section and Reviewed Hole Pattern Position job, selectable nominal transverse centers and diameter outlines, reviewed endpoint residual vectors with stated exaggeration, fixed/floating status, editable pattern template and exact face picking. Full JSON export includes coverage and provenance.
- Source development only; no compilation, testing, regression, CI run or packaging performed.

## Shared planar rotation, nonlinear assembly drafts and rigid-pose displacement view
- Backward-compatible optional `rotation` in reviewed `--pattern-position` scenario. Supply confirmed=true, source, pivot_mm in the transverse nominal datum frame, maximum_absolute_angle_rad (0..pi), requested_objective_gap_mm, maximum_angle_evaluations (1..129). Every member and endpoint shares one actual sine/cosine planar rotation and one translation disk; nominal centers evaluated at individual observation stations. Fixed tier remains fixed. Missing rotation retains translation-only workflow.
- Angular interval branch search uses the maximum distance from pivot as a Lipschitz constant for radial excess after translation minimization. Disk lower estimate strengthened using pair/cap constraints and convex supporting-plane dual combinations. Report includes actual common pose witness, objective lower estimate, angular budget, numerical band and estimated gap. A verified negative residual witness supports model pass; a positive guarded mathematical lower estimate is a fail estimate; unresolved/boundary remains review. No directed-rounding certificate, general 3D GD&T simulator, or per-hole independent float.
- Unified model adds `rigid_drafts`: per non-abstained relation graph component, preserve all links including chords, not just forest. Up to 16 parts / 128 links per component, 32 component drafts; report omitted oversized components. Template leaves pose bounds, pivot, clearances, engineering source, solver controls unset, and requires reviewer to select a fixed occurrence and remove invalid links. Reuses existing `--rigid-contact` bounded SE(3) solver; no automatic mate approval.
- Desktop adds nonlinear rigid assembly contact job, rigid component draft editor/export, solved mate verification and actual report pose browsing. Current revision-matched Drafton mesh can be displayed under the reported rigid pose at 1× scale, colored by interpolated sampled vertex displacement magnitude (mm); unmodeled parts stay gray, selected analytic faces orange. Unknown or unverified local result is explicitly labeled. Vertex displacement is display-only; not elastic deformation, FEA, certified whole-surface displacement or solver geometry. No nominal dimension annotation on solved-pose viewport.
- Source development only; no compilation, tests, runtime validation, CI run or packaging performed.

## Nonlinear joint process quality, functional measurements and sensitivity
- New `--brep <exchange.json> --rigid-quality <trim.json> <cylinders.json> <scenario.json>`. Scenario contains `assembly` (reviewed rigid contact scenario), `variables` (existing SDT id/unit/source/lower/upper descriptors), `bindings`, `measurements`, `process` (existing explicit joint Gaussian with seed/sample count or empirical complete joint rows), optional `sensitivity_steps`. Use no inferred process parameters.
- A binding is {variable_id, face, source, effect}; effect kinds: plane_normal_offset (mm_per_unit along finite outward normal), cylinder_radius (mm_per_unit), cylinder_axis_shift (unit direction_world perpendicular to exact analytic axis, mm_per_unit). All bindings for a physical face are aggregated and reused across each mate and measurement. Distinct occurrence keys remain independent unless shared input variables expressly couple them. These are local nominal analytic face perturbations, not full deformed watertight solids.
- Each reviewed functional measurement uses id, exact planar a/b FaceKeys, point_a_mm/point_b_mm in finite nominal convex trims, unit direction_world, direction_follows_a (rotate with A or fixed world), two-sided limits_mm, source, confirmed=true. Solve the same prepared SE(3) mate system per valid record, apply local offsets before rigid pose, and evaluate the projected point distance. Functional limits are evaluated at the returned pose, not constraints in a global assembly optimizer. Deterministic insufficient radial size budget is separately counted; nonphysical sizes, outside model box, unverified local solutions and evaluation errors are unknown. No retry selection or unknown-as-scrap. Bounded 512 records, 48 variables, 32 measurements, 512 bindings, 30M estimated mate residual evaluations including optional sensitivity runs.
- Reuse shared correlation PSD factor and deterministic RNG; linear mixed process and nonlinear process now share record visitation and Wilson count helper. Report all-record workflow pass/PPM intervals (unknowns bound both extremes), Gaussian Wilson 95% only if no unknowns, per-mate and per-measurement outcomes, trace and smallest-margin verified pose. Measurement moments and descriptive Cp/Cpk use sample sigma, with capability suppressed unless all records measured, n>=3, sigma>0. These are not validated process stability/normality or observed production rates.
- Pearson on measured subset is association, not variance contribution or causal sensitivity. Optional explicit +/- steps within reviewed variable bounds give central differences around zero nominal variables using two verified local poses, else unavailable. Derivative is of the selected local pose workflow, not globally unique sensitivity. Correlated variables are not ranked as independent contribution rates.
- Automatic rigid component drafts export incomplete quality templates: reviewer, variable evidence, actual process data, bounds, effects and functional measurements must be provided. Desktop adds Nonlinear Process Quality job, workflow counts, PPM/pass bounds, measurement histogram, conditional association/local sensitivity, descriptive Cp/Cpk and representative sample rigid displacement preview. Mesh preview applies only the rigid occurrence pose, not local face perturbations. No tests, compilation, CI execution, product binary or real model accuracy claim.

## Finite tolerance/process option optimization and signed covariance attribution
- New `--brep <exchange.json> --optimize-rigid <trim.json> <cylinders.json> <scenario.json>`. Scenario wraps prior reviewed nonlinear quality scenario in `quality` (omit sensitivity_steps for option search) plus `policy`. Policy must explicitly supply reviewer, cost_model_source, currency, confirmed_additive_costs=true, confirmed_affine_process_assumption=true, screen_outside_manufacturing_interval boolean, fixed_cost_per_attempt, reject_disposition_cost_per_attempt, minimum_verified_pass_fraction, maximum_combinations (1..64), and variables option groups (1..16).
- Each variable group supplies variable_id, unit, reference_center, baseline_option_id, options (1..8). Each option supplies id, process, grade, source, center, relative_scale (>0), manufacturing_interval=[low,high] inside reviewed model domain, cost_per_attempt. Baseline must have scale=1 and center=reference_center. No invented process grades, cost law, process spread or ISO tables. Unchanged variables reuse their original record values.
- Deterministic full Cartesian enumeration within explicit budget; if exceeded, reject rather than silently truncate. Same seed and original complete joint rows reused across all designs, transformed as center+relative_scale*(original-reference_center), identity preserves input exactly. Positive affine transformations retain joint dependency structure but transformed empirical records are hypothetical. Each design runs the prepared nonlinear model per in-domain record, with optional explicit manufacturing interval screen before assembly; record screen misses even if screen disabled. Numerical-domain breaches, nonphysical dimensions, unverified local solves and errors remain unknown. Total across designs limited to 512 common record rows and 30M estimated mate residual evaluations.
- Attempt cost is fixed cost plus explicitly additive option costs. Cost per accepted unit interval uses known rejects vs possible unknown rejects and a single disposition surcharge per rejected attempt; no rework loop. Undefined denominator reported null. Compare paired record outcomes against baseline, record codes -1 unknown, 0 workflow reject, 1 verified pass; pass-delta bounds preserve pairing, not confidence intervals. Pareto front uses minimum attempt cost / maximum verified-pass lower bound; possible-efficiency front excludes only certain interval-dominated alternatives. Recommendation minimizes upper scenario cost per accepted unit subject to user-specified lower pass target; null if none. Finite option optimality only, never automatically changes tolerances.
- Nonlinear process quality now accumulates sample covariance of input vectors on measured subset. Only with complete measurement coverage and all verified central-difference gradients, report local linearized variance beta^T Sigma beta and signed allocations beta_i*(Sigma beta)_i (half each covariance cross term), optional signed shares. Negative shares indicate compensation in the local approximation, not negative physical variance. Suppress near-zero variance shares; observed sample variance is separate, not asserted equal to propagated variance. Not exact nonlinear Sobol/Shapley or causal attribution.
- Desktop: Optimize Nonlinear Process Options job, selectable Pareto plot with interval bars (not statistical confidence), baseline/selected/recommended option detail, paired outcome counts, and export of reviewed-option proposal requiring engineering confirmation. Unified rigid draft adds incomplete optimization template with no default approval or cost assumptions. Quality view exposes signed covariance terms and shares.
- Source development only; no compilation, testing, CI execution, real-model accuracy validation or binary packaging performed.


### 原生实体干涉验证与工程证据闭环

- Drafton 原生集成分支 `tolerance-native-integration` 对应提交 `b7a97e20fb03f1eea6008560a5b63d20357620c3`；主分支未修改。需使用包含该版本原生接口的 Drafton 可执行文件，并通过工作台重新导入原 STEP，建立源文件、Drafton/CLI 可执行文件及交换数据 SHA-256 溯源链。
- 保持原生接口 schema v1，新增 contract_revision=2：请求标识、零件姿态与配对预算回显、有效实例及所属实体、预计跨实体配对数量。严格校验覆盖范围，禁止将遗漏、错误或超预算配对等价为无干涉；即使覆盖不完整也保留已发现的干涉。
- 支持名义姿态、已验证刚体姿态、仅供代表性诊断的刚体姿态三种范围。刚体姿态验证只针对明确覆盖的实例；不等同于完整形变 B-Rep 或全概率工况干涉验证。阈值需显式输入。
- 桌面工作台提供独立 Native check 入口、覆盖统计、干涉配对列表与整实例高亮（不是求交面的精确高亮）；可导出带输入溯源与当前分析结果的工程证据 JSON，过期结果不作为现行证据。
- 本次仅开发，不执行编译、测试或回归；尚未进行工程验收。所有自动推断及计算证据仍需工程人员批准。

## Reviewed bounded floating assembly and robust functional envelopes

- New CLI: `--brep <exchange.json> --floating-envelope <trim.json> <cylinders.json> <scenario.json>`. Reuse existing reviewed mobility Jacobian and finite planar/cylindrical mate recognition; no new mate detector. Every free occurrence requires explicit translation-at-common-reference-origin (mm) and small rotation (rad) component intervals with source; fixed occurrences are exactly zero. Max rotation is reviewed, at most 0.1 rad by implementation policy.
- Each actual mate row requires one reviewed residual interval in its original rhs_unit (mm or rad), source and optional shared scalar variable couplings. Equation in normalized coordinates: A*q - B*v in reviewed residual interval. Variables use explicit id/unit/source/lower/upper; shared variables are not duplicated per row. Measurements use reviewed exact planar FaceKeys, points within finite convex trims, unit fixed world direction, functional limits, and optional explicit direct shared-variable effects. This is an incremental nominal linear model, not an automatic assignment of physical clearance or geometric tolerances.
- Outward-expanded interval arithmetic, prefix/suffix interval contraction and bounded subdivision produce an outer enclosure of every feasible linear projection, even when search budget runs out. Nonempty retained boxes do not prove feasibility. Only disjoint interval constraints exclude boxes; individually enclosed feasible midpoints and signed projection corners of fully contained boxes give witnesses. Equality constraints may result in no witnessed point even for a feasible model. Outside-limit witness is distinct from an outer bound exceeding the limit. Numeric coefficients constructed from nominal geometry and unit conversion define the model; enclosure is not a guarantee against CAD error or nonlinear truncation.
- Explicit policy fields: max_nodes (1..8192), max_depth (1..64), contraction_passes (1..8), relative_box_width (0,1]; combined search arithmetic cap, 192 columns, 256 rows, 64 probes. No sample-based yield or asserted nonlinear global optimization. Report includes normalized domains, row and probe coefficients, input references and evidence, witness and search counts.
- Constraint audit exports incomplete floating_envelope_template populated from exact existing row IDs and free occurrence keys, with null engineering bounds and false confirmation. Desktop job displays bounds, feasible witness status, unresolved regions and export via current provenance report. Fill and review all missing parameters before running. No test, compile, CI or real-world acceptance performed.


## Constrained floating-axis position envelope

The existing floating assembly scenario accepts optional `axis_positions`; planar `measurements` may be empty when an axis check is present. Each axis check explicitly supplies id, target/reference exact cylindrical FaceKeys, source, confirmed=true, reference_axis_extension_confirmed=true, diameter_limit_mm, and optional direct_effects_mm_per_unit (two stations × two radial components; arrays of existing reviewed variable couplings). Both cylinders must have validated finite full-band B-Rep evidence. The target stations are its exact analytic axis at the physical trim endpoints, in native endpoint order. The reference infinite analytic axis is a model choice requiring review. The rotating reference radial basis is included in the twist derivative; direct effects are affine between endpoints.

The same interval contraction/subdivision evaluates both station radial coordinates jointly with the mate constraints and shared variables. A station diameter is twice the Euclidean norm; a straight affine axis segment reaches its maximum at an endpoint. Each retained box supplies outward-rounded diameter bounds; the global envelope retains unvisited regions. Midpoint and fully feasible box corner witnesses evaluate both coordinates on the same joint vector. No independent component extrema are presented as actual violations. A lower bound of a witnessed diameter above the limit is a witnessed violation; an outer upper bound beyond the limit alone is unresolved. The report includes geometry trace, radial basis, coefficients, geometry error sum (not included in the numerical bounds), and strongest joint witness vector.

Constraint audit supplies both unapproved datum assignments for each confirmed cylindrical mate. Desktop can create an incomplete floating scenario from a candidate, display axis bounds and witness status, and select the target or reference cylinder in the viewport. Exact datum intent, full measured GD&T, material bonus, finite nonlinear motion and production quality are not inferred. Shared budget: at most 16 axis checks, 64 scalar components total, 192 variables and 256 rows. Source development only; not compiled, tested or exercised on actual assemblies.


## Bounded planar orientation and fixed-normal form zones

The floating scenario accepts optional `planar_slabs` alongside scalar `measurements` and `axis_positions`. Each reviewed slab requires id, target/reference FaceKeys, source, confirmed=true, width_limit_mm and a nested zone:
- `{"kind":"parallelism"}`: zone normal follows the reference plane normal.
- `{"kind":"perpendicularity","zone_normal_world":[x,y,z]}`: explicit unit zone normal perpendicular to the reference normal.
- `{"kind":"angularity","zone_normal_world":[x,y,z],"acute_plane_angle_rad":a}`: explicit direction and reviewed acute included plane angle; mutually validated.
- `{"kind":"fixed_normal_form"}`: target and reference must be the same plane; an explicit vertex variation is required. This fixed-normal form width is not minimum-zone flatness and is not a measured surface profile.

The target must have an exact convex straight-edge finite planar trim with 3–64 vertices. Vertices are projected to the nominal analytic support plane; reconstruction error remains separate. Every ordered native vertex pair i<j is preserved. The floating oriented zone width equals the maximum absolute projected difference. Common translations cancel, and the relative rotation includes rotation of the reference zone normal. Optional `vertex_effects_mm_per_unit` lists existing shared-variable couplings in native vertex order, including empty lists for unchanged vertices. If supplied, `affine_height_field_confirmed=true` and a complete reviewed piecewise-affine height field across the polygon are required; the model cannot capture unmodeled interior deviations, arbitrary curved trim, elastic deformation or actual manufactured flatness.

The core evaluates all affine pair differences on each retained box with outward-expanded arithmetic. Outer width and witness width remain distinct. A wholly feasible box yields a joint witness at its governing signed corner; no independent extremes are combined into a fabricated pose. Report contains the governing zero-based vertex pair, complete shared vector, nominal width, zone normal, projected finite vertices and pair coefficients. No unvisited regions are dropped on budget exhaustion. At most 16 slabs, 4096 vertex pairs total, plus shared solver arithmetic cap; larger requests must reduce search budget or use smaller reviewed scenarios, never silently truncate trim vertices.

Constraint audit provides unapproved parallelism and fixed-normal form templates from confirmed planar mates, including native vertex slots for explicit form effects. Desktop allows editing those incomplete drafts, viewing bounds and witness status, and selecting either plane by exact FaceKey. The direction for perpendicularity/angularity and all tolerances require engineering confirmation. No compile, tests, runtime evaluation, CI or industrial acceptance performed.


## Joint floating-axis MMC / LMC allowance

Optional `material` in an existing axis_positions record adds feature_type (internal/external), condition (maximum/minimum), positive ordered size_limits_mm, source, confirmed=true, fixed_nominal_size_confirmed, and size_effects_mm_per_unit (shared-variable couplings in **diameter** mm per unit). The nominal diameter is twice the exact target cylinder radius. Native full-band material side must agree with internal/external type; no design condition is automatically selected. Either supply explicit size effects or explicitly confirm a fixed nominal size, never both. No new probability or process data is invented.

For internal MMC or external LMC the bonus is size minus lower limit; for external MMC or internal LMC it is upper limit minus size. The joint requirement is size inside limits AND required axis diameter not exceeding base plus bonus. The interval solver uses the same body and manufacturing variables for size and radial displacement. Size is never clamped for acceptance; only the numerical allowance formula is clamped to the allowed size endpoints, so the diagnostic remains bounded outside the design interval. A box is conditionally included only if both size and margin bounds meet their limits. Outside-limit or positive-margin witnesses use one feasible joint vector, not combined extremes. Unknown regions remain in outer bounds. A conservative upper margin greater than zero alone is not proof of a failing assembly.

Report preserves outer size/bonus/margin intervals, separate size and effective-zone violation witnesses, strongest verified linear margin witness with its size, diameter and bonus, and coefficients for the diameter size model. Original base-only fields remain available but are not the material verdict. Desktop switches to joint size/effective-zone display when material is supplied. Constraint audit emits incomplete MMC/LMC candidates for both datum choices of confirmed cylindrical mates, mapping only the native material side; all limits, process coupling, datum intent and condition require explicit review.

This extends the prior centered axis model; it does not implement virtual-condition gauge simulation, datum shift, composite tolerance frames, complete measured GD&T, elastic deformation, or nonlinear contact. Outward intervals enclose the numerical first-order model, not imported CAD reconstruction error. Source development only; no compile, tests, CI or real model acceptance.


## Composite paired-hole pattern in bounded assembly

Optional `composite_patterns` references existing reviewed axis_positions by id. Each pattern requires 2–8 distinct paired axes between the same target and reference occurrences; target cylinders must be internal, reference and target axes parallel, and both sets spatially distinct. Members supply lower_diameter_limit_mm (no larger than the upper limit) and apply_material_to_lower (explicit choice, requiring an existing material policy if true). Each pattern supplies source, confirmed=true, pivot_world_mm, shared_translation_uv_mm (two intervals in the deterministic common reference transverse basis), and shared_rotation_rad (one reviewed small-angle interval). There is no inferred design tolerance or automatic datum choice.

Three common lower-zone pose columns are appended per pattern after the body twist and manufacturing variables; they do not alter the physical assembly constraints. Every lower member is a clone of its upper affine radial model, with the same shared planar gauge shift and first-order rotation subtracted at its reference-axis station. Reference axes can have opposite parameter direction; projection transforms the common shift into each local radial basis. Upper constraints are unchanged. All upper/lower axis zones and applicable size limits are jointly evaluated on each retained box. The maximum signed excess includes size-limit excess for material members; only a strictly positive lower bound excludes a box, and a nonpositive upper bound conditionally includes it. The search subdivides mixed boxes even when all mate bands are satisfied. Unknown regions remain in outer bounds; a joint witness is one vector, never unrelated individual member extrema.

Report axis_groups counts excluded/included/unresolved boxes and retains common pass/fail witness vectors, outer maximum excess and pattern trace with the exact gauge columns and lower coefficients. No configuration in the reviewed domain is reported only when every retained box is excluded. A joint pass witness proves existence for the numerical linear model, NOT the universal-for-each-manufacturing-state existential gauge condition, full standards composite position, or finite nonlinear gauge fitting. At most 4 composite patterns and 16 total upper/lower axis zones, with the existing shared computation cap. Constraint audit offers unconfirmed mate-group templates (geometry and intent reviewed on evaluation), desktop exposes per-group status, shared witness and member selection.

Development only; no compile, test, CI, or industrial acceptance. The prior observed-pattern solver is unchanged.


## MMC virtual condition / ideal radial gauge

An optional `virtual_gauge` on an existing axis position requires a reviewed MMC material model, source, confirmed=true and confirmed_radial_full_segment_model=true. The theoretical virtual condition is minimum hole diameter minus base position diameter tolerance (pin gauge), or maximum shaft diameter plus base position diameter tolerance (ring gauge). The optional positive gauge_diameter_mm explicitly overrides that theoretical diameter for a reviewed ideal physical gauge dimension. An invalid/nonpositive virtual condition is rejected. The target material type is already validated against the native cylindrical side.

For the same joint affine size and finite-axis radial diameter, the ideal radial clearance is (hole diameter - pin diameter - required axis diameter)/2, or (ring diameter - shaft diameter - required axis diameter)/2. This is a transverse constant-circular-section containment model with affine station offsets, not exact tilted-cylinder intersection. It uses actual modeled size (not clamped to drawing limits), and tracks radial clearance independently of explicit drawing-size and MMC-position verdicts. Outward interval bounds use every retained box, including unknown regions. Nonnegative lower clearance plus positive modeled size conditionally encloses radial passing; a negative upper clearance with positive size at one joint witness is interference evidence. Positive/negative witness vectors and their clearance intervals remain distinct. Nonphysical size cannot produce a radial witness. A gauge attached to an upper axis does not silently propagate to a lower movable tolerance frame or become part of the composite group acceptance.

Report includes theoretical/used gauge diameter, ideal pin/ring type, clearance bounds, conditional inclusion and witnessed pass/interference. Desktop renders these separately and constraint audit supplies unapproved MMC-gauge templates. No physical axial insertion, approach path, end-face contact, obstructing neighboring solid, full tilted-section geometry, finite deformation or composite gauge-plate simulation is asserted. No compile, tests, CI, real-model acceptance or gauge certification performed.


## Ordered datum frames and explicit material boundaries

Optional `datum_frames` adds six simulator twist columns per explicitly reviewed datum occurrence after the pattern columns. Frame translation is at the existing common world reference origin, normalized by reference length. Supply id, datum_occurrence, source, confirmed, translation_at_reference_mm, rotation_rad and 1–3 ordered stages (priority 1..N, unique exact FaceKeys, source, confirmed). Planar locator stage uses model.kind=planar_locators with 1–3 locator points, signed residual_mm interval and optional shared effects_mm_per_unit. Each point is checked against exact support and finite convex trim. Cylinder stage uses model.kind=cylinder_boundary, maximum/minimum condition, explicit boundary_diameter_mm, size_limits_mm, fixed_nominal_size_confirmed and size_effects_mm_per_unit. A validated full cylinder band supplies actual diameter and finite station geometry. Maximum material boundary uses pin containment of internal features or ring containment of external features; minimum material boundary reverses containment as an ideal mathematical boundary, not a physical LMB gauge.

The same bounded solver retains only boxes not excluded by the radial boundary constraints. A feasible midpoint/corner requires full boundary inclusion as well as mate and locator bands; positive physical diameter is mandatory. Search exhaustion preserves unresolved boxes. The original axis_positions record may specify datum_frame_id, in which case its nominal reference cylinder belongs to the selected datum occurrence and moves with the simulator twist instead of the physical part twist. Other probes are unchanged. Stage trace includes row and boundary indices and cumulative potential locator rank, not locked degrees of freedom. All stages are simultaneously enforced; this is not sequential optimal datum seating, full GD&T DRF semantics, exact tilted-section geometry or actual contact/gauge simulation. Desktop displays stage rank, boundary coverage and exact face selection. No compile/test/CI.


## Joint ideal multi-pin functional gauge

Optional multi_pin_gauges groups 2–8 existing reviewed internal MMC virtual pin axis records by id, with matching target/reference occurrences and optional datum frame. Require source, confirmed, pivot_world_mm, shared_translation_uv_mm, shared_rotation_rad. All reference and target axes must be parallel and distinct; nominal pins must be non-overlapping/non-touching in the transverse plane. Three additional shared pose variables per gauge affect only cloned radial pin models. Pin diameters and shared manufacturing size/error channels are preserved.

The group maximum excess is the maximum negative twice-radial-clearance across members, together with a positive numerical size floor of 1e-12 mm. All members evaluate on the same vector. Outer box exclusion/inclusion and midpoint witnesses use the existing joint search; a mixed box is subdivided even if mate/locator bands are satisfied. Required datum boundaries constrain all witnesses. Unvisited regions are not discarded. A joint pass is existence of a common ideal radial pose, not each manufactured state's gauge feasibility. Drawing size acceptance and composite GD&T remain separate results. Upper fixed gauge checks are unchanged. No tilted-cylinder exact geometry, pin axial extent/insertion, plate collision, datum seating or physical certification. Existing total zone and arithmetic caps apply.

Constraint audit emits unapproved multi-pin candidates from reviewed internal MMC mate records grouped by occurrence pair. Desktop shows group counts, common witness coordinates, member pin clearance and exact hole selection. Source development only, no compile/test/CI or industrial acceptance.


## Cylindrical radial and derived-axis form fields

Optional cylindrical_fields in the existing floating scenario uses a reviewed periodic piecewise-bilinear radial deviation field on a validated exact full-band cylinder. Supply id, FaceKey, source, confirmed, confirmed_periodic_piecewise_bilinear_field, sorted angles_rad starting at zero (4–16, implicit periodic seam), sections with strictly increasing fractions from native axial endpoint 0 to 1 (2–8, max 64 nodes total). Each node supplies explicit nominal_mm offset from the analytic radius and optional existing shared effects_mm_per_unit; nonpositive radius anywhere in the entire input box is rejected. There is no inferred measured form. At least one explicit roundness_limit_mm, cylindricity_limit_mm or straightness_diameter_limit_mm is required.

Radial interpolation is between angle and axial nodes; extrema occur at nodes. Fixed-axis roundness range uses all pairs on each ring; the maximum of ring ranges bounds intermediate axial sections under the reviewed interpolation. Fixed-axis cylindricity range uses all node pairs. Optional derived-axis centerline_uv_mm at every section is a separate explicitly sourced piecewise-linear field in the deterministic transverse basis, requiring confirmed_derived_axis_field. Segment endpoints bound fixed-reference-line enclosing diameter via the existing axis-zone solver. These are fixed nominal-axis form envelopes, NOT minimum-zone circularity/cylindricity/straightness or proof of the actual manufactured median line. Radial and centerline fields are separately reviewed models; neither implicitly modifies native collision geometry.

All scalar differences share the original manufacturing variables and assembly/datum feasibility search, including unresolved boxes. The report retains native trim endpoints, basis, coefficients and zone indices; desktop displays individual ring/segment outcomes and exact face selection. Constraint audit provides incomplete numeric-grid candidates for full cylindrical mates; all offsets and tolerance limits remain unset. Global zone/pair/arithmetic budgets apply; no silent truncation. Existing measured-point minimum-zone form solver remains unchanged. No compile, tests, CI or engineering validation.


## Signed surface and line profile fields

Optional profile_fields introduces reviewed signed corresponding-normal offsets on exact nominal B-Rep. Each record requires id, face, source, confirmed=true, confirmed_corresponding_normal_field=true, explicit asymmetric limits_mm, reference kind world_fixed / occurrence / datum_frame and geometry kind planar_surface / planar_line / cylindrical_surface / cylindrical_circle / cylindrical_generator. Plane surface uses the complete convex straight-edge trim vertex order; plane line requires two distinct endpoints inside that finite convex trim. Cylinder surface uses periodic angle grid (4–16 nodes, starting at zero, no duplicate seam) and native axial fractions (2–8, endpoints 0 and 1). Circle uses one explicit fraction, generator one explicit angle and full axial fractions. Node order is axial station then angular index. Every node requires explicit nominal_mm signed normal offset and optional shared effects_mm_per_unit. The reviewed field is piecewise-affine on plane triangles/line or periodic piecewise-bilinear in cylinder coordinates. World, occurrence and datum frame references affect the relative first-order rigid normal displacement; nominal normals use native material side.

Plane and generator rigid normal displacement are affine; extrema are at field nodes. On a cylinder, the first-order rigid radial component at a fixed axial station is A cos(theta)+B sin(theta); the radius-dependent rotation term has zero radial projection. A conservative numerical angular interpolation remainder is h_max^2/8 times an outer bound on |A|+|B| over the explicit domain. Axial dependence is affine, direct offsets follow reviewed interpolation. The node-envelope union is expanded by this remainder; outside-limit node witnesses are separate from uncertain interior bounds. No sampling result is treated as an actual whole-face manufacturing certificate. Geometry error is reported separately. The model does not calculate exact closest points, arbitrary NURBS trim coverage, finite nonlinear displacement or actual inspection.

The same bounded solver, shared manufacturing variables, assembly and datum constraints apply. The report includes node coordinates, normals, coefficients, probe indices, remainder, continuous modeled bounds and node witness status. Constraint audit supplies incomplete plane/cylinder profile drafts, desktop displays bounds, remainder and exact face selection. All engineering offsets/limits remain unset in drafts. Global 64 scalar component and arithmetic limits apply. Source development only; no compile, test, regression, CI or acceptance.

### Complex parametric profile (development only)
- Consumer: exact rectangular cone/sphere/ring-torus UV patches, original identity and rigid instance placement; continuous normal-displacement bounds and finite-rotation remainder via `--brep exchange.json --parametric-profile scenario.json`.
- The patch trim evidence must originate in Drafton's native exact geometry; native export is not yet wired. No mesh substitution or arbitrary trimmed-domain claim. The scenario requires explicit reviewer, motion intervals and manufacturing form bounds. No build or tests run.

### NURBS profile (development only)
- Nonperiodic clamped C1 tensor-product rational surfaces with expanded knots, positive weights, bounded net and degree. Analytical rational first derivatives, transformed signed normals, conservative position derivative bound from the control hull; an explicit independently established uniform normal-derivative and regularity certificate is mandatory. Same conditional continuous profile enclosure; periodic, singular and arbitrary trim surfaces remain outside this scope.

### Native parametric candidate and reviewed trim cover (development only)
- Drafton source adapter exports exact mapped native cone, sphere, ring torus and nonperiodic NURBS support with native edge P-curve basis inventory. Unapproved records abstain in all solvers.
- Review CLI promotes selected identity-bound candidates into conservative rectangular UV covers from positive-weight clamped P-curve hulls and native bounds, with mandatory chart coverage, normal orientation and NURBS regularity evidence. Holes and nonrectangular boundaries are over-covered, not clipped; a non-enclosed cover cannot establish failure. Native build, branch integration validation and real models remain untested.

### Periodic support (development only)
- Native compact cyclic OCCT NURBS axes use CAD-IR exact knot/pole/weight expansion over the reviewed chart candidate; solver accepts general nonclamped active intervals with C1 internal joins. Compact periodic P-curve control hulls cover every period without sampling. Chart and regularity approval still mandatory; bounded expansion, no arbitrary seam reparameterization or exact trim clipping. No build/tests.

### Reviewed linear UV trim partition (development only)
- Ordered native edge/rank evidence, exact line-basis endpoint closure, complete native pcurve coverage and reviewer-confirmed even-odd topology. Conservative exclusion of exterior/hole cells, retain all boundary and ambiguous cells. Profile reports retained/excluded cells and trim evidence. Nonlinear trims remain rectangular covers; no exact Boolean intersection or floating-point certification. No compile/test.

### Adaptive curved UV trim (development only)
- Reviewed complete clamped nonperiodic positive-weight P-curves, exact ordered edge/rank coverage and exact endpoint closure. Rational evaluation, knot-interface splits, derivative-bound adaptive boundary boxes enclose the true curves and their chords. Cells touching any box are retained; parity away from all boxes may exclude outside and hole cells. Curved charts and topology remain reviewer assertions; no floating-point certification or exact Boolean clipping. Periodic P-curve trim partitions and partial basis intervals fall back to the rectangular cover. No build/tests.

### Adaptive UV cells and common-motion grouped profiles (development only)
- Optional quadtree refinement at ambiguous boundary cells or excessive local continuous-displacement remainder; bounded shared visit budget, union of per-cell conservative enclosures with finite rotation remainder.
- Group profile CLI applies one reviewed relative motion box, pivot and signed zone across multiple reviewed faces; reports union, controlling lower/upper face, enclosure margin and per-member evidence. Not simultaneous extreme witness, independent fit, datum establishment or physical conformance verdict. No compile/tests.

### Parametric free-surface near-contact discovery (development only)
- `--brep exchange.json --parametric-contact request.json`: explicit or automatic cross-occurrence reviewed face pairing, conservative UV cell distance and normal-opposition bounds, adaptive pair subdivision and trim exterior pruning; bounded visits/results and explicit incomplete reports. Candidate center may lie outside true trim; no physical mate, nearest-point or interference claim. No compile/tests.

### Reviewed parametric point-contact constraints (development only)
- `--brep exchange.json --parametric-constraints scenario.json`: reviewer-binded face UV and native ID witnesses, nominal distance/opposition checks, explicit fixed/free bodies, signed gap Jacobian with co-rotating normal. Bilateral band or unilateral lower gap constraint, idealized bilateral rank separated from active unilateral rank. Optional existing bounded linear envelope solver for explicit pose intervals and selected contact probes. No geometry-error propagation, sliding contact, finite rotation, physical mobility proof or native solid interference. No compile/tests.

### Finite parametric pose (development only)
- `--brep exchange.json --parametric-pose scenario.json`: bounded SE(3) rigid pose for reviewed fixed UV correspondences, shared part transforms, opposite normal, tangential offset, distance and bilateral/unilateral gap residuals. Existing bounded LM and finite-position transform; every modeled connected component requires a fixed reference. Conditional local numerical satisfaction only, not global solve, solid intersection or contact sliding. Geometry reconstruction error reported separately. No compile/tests.

### Bounded sliding UV contact (development only)
- Optional `a_sliding`/`b_sliding` per finite parametric mate: reviewed interior U/V window with explicit native trim evidence. Existing bounded LM jointly updates body poses and per-contact UV coordinates, recomputes exact positions and normals every residual evaluation. Scaling from patch derivative bounds, total parameter budget, full-window trim classifier when available, final UV and limit-hit diagnostics. No automatic cross-face transition, global nearest-point projection, contact dynamics or full solid interference. No compile/tests.

### Deterministic finite assembly propagation (development only)
- `--brep exchange.json --parametric-propagation scenario.json`: shared signed manufacturing variables and exact face/native ID bindings, explicit deterministic cases, nominal zero baseline and local pose/sliding re-solve, optional continuation seed with cold retry. Reviewed fixed UV functional measurement gap, projected distance or point distance; observed extrema and controlling cases, unresolved cases excluded from numerical observations. Constant feature translations only at this stage, not worst case, statistical yield or regenerated watertight B-Rep. No compile/tests.

### Joint analytic size and shape modes (development only)
- Shared case bindings add primary analytic radius, torus minor radius, reviewed feature tilt and quadratic directional UV form field alongside translations. Exact analytic and rational surface first derivatives with occurrence units, material-side normal reconstructed from perturbed tangents; deterministic order size → form → tilt → translation. Local singularity/fold and invalid size errors recorded as unresolved cases, not scrap. Form fields are reviewed parameterized displacement modes, not full GD&T zone envelopes or watertight regenerated CAD. No compile/tests.

### Parametric sensitivity and multi-path diagnostics (development only)
- `--brep exchange.json --parametric-sensitivity scenario.json`: reviewed shared-variable central differences at h and h/2, one-sided slope consistency, sliding-window state changes, frozen-pose versus reseated response, selected mixed finite-difference interactions and positive-corner nonadditivity. All perturbations share a nominal seed with cold retry. Body contact graph cycle rank, shortest paths and alternative path indicators are connectivity diagnostics only; unresolved or inconsistent derivatives are not certified. No compile/tests.

### Nonlinear parametric process quality (development only)
- `--brep exchange.json --parametric-quality scenario.json`: reuse shared correlated Gaussian RNG/PSD factor or complete joint empirical records. Re-solve each in-box sample from same nominal seed with optional cold retry, retain out-of-domain and unresolved cases as unknown. Per-measurement conditional moments, quantiles, input/output covariance, associations, bounded issue traces and finite-record pass fraction range; Wilson interval only for all-classified Gaussian model samples. Bounded work; no production-yield, global feasibility or physical collision claim. No compile/tests.

### Non-Gaussian joint process (development only)
- `parametric-quality` process kind `gaussian_copula`: ordered variable IDs, per-variable evidence, explicit normal/uniform/triangular/discrete marginals and latent Gaussian correlation. Reuse PSD factor, deterministic RNG and normal CDF; inverse marginal transforms, no inferred independence or correlation. Latent correlation is not transformed physical Pearson correlation; observed covariance reported separately. Same unknown-case accounting and simulated-record Wilson interval only if every record classifies. No compile/tests.

### Parametric B-Rep AI semantic hypotheses (development only)
- Native cone/sphere/torus/NURBS near-contact pairs produce versioned 16-feature records, retained witness UV/native identities and search completeness. `--parametric-semantic-features` exports features; `--parametric-semantic-train dataset.json` implements supervised multiclass softmax training on explicitly labeled face pairs with engineering evidence; `--parametric-semantic-rank request.json model.json` scores four engineering role hypotheses and abstains on low margin or incomplete/unverified geometry. Training report contains a model and training-only loss; no weights shipped, no training run, no calibrated probabilities, no automatic mate approval. No compile/tests.

### Parametric automatic no-PMI model draft (development only)
- `--brep exchange.json --parametric-auto-model request.json model.json`: rerun geometry and semantic ranking from native exchange; retain all labeled hypotheses and abstentions for review. Build provisional cross-occurrence graph from bounded non-abstained functional candidates, components/cycle rank, degree-based reference suggestions, independent bilateral normal-row hypotheses and global Jacobian rank only with explicit fixed occurrence (up to 32 free bodies). Emit witness identity/UV, functional signed gap targets and surface-specific tolerance category suggestions. Motion bounds, actual tolerance values, limits, datum system and review evidence remain unset; no automatic solver submission or PMI reconstruction. No compile/tests.

### Reviewed parametric draft to solver handoff (development only)
- `--brep exchange.json --parametric-review-model request.json model.json review.json`: regenerate the current ranked model and match reviewed native face pair, UV and nominal world snapshots. Require provenance, reviewer/scope evidence, explicit partial-search acknowledgement, and override evidence for abstained or changed role. Preserve selected/nonselected coverage and original scores; require contact-kind consistency. Export serializable pose scenario and optional reviewed propagation scenario with explicit variables, effects, functional limits and cases. Share existing finite pose input preparation without solving and propagation validation without evaluating. No automatic approval, no compile/tests.

### Multi-functional parametric process allocation (development only)
- `--brep exchange.json --parametric-allocate scenario.json`: explicit per-variable costed process-offset scale catalogs (one baseline scale=1), complete bounded Cartesian enumeration, common joint Gaussian/copula/empirical records, same nominal warm start and cold retry, unchanged reviewed manufacturing domain. Evaluate all functional limits jointly and individually; outside-domain/unresolved records are unknown with conservative finite-record pass bounds. Enforce nominal and sample-pass requirements, minimize additive supplied cost, expose baseline delta and Pareto alternatives. No invented cost curves, no continuous or physical yield guarantee, no compile/tests.

### Explainable allocation adjustment recommendations (development only)
- `--brep exchange.json --parametric-allocation-advice scenario.json`: use complete joint allocation results once; compare qualifying recommendation to baseline and recover already evaluated single-variable catalog alternatives both from baseline and in recommended context. Report per-target and joint conservative pass changes, unknown and cost deltas, policy shortfalls, context-dependent contrasts and highest-joint-pass diagnostic even if no candidate satisfies policy. No inferred causal/additive effect or recommendation for infeasible sample policy. No compile/tests.

### Parametric manufacturing risk and measured capability (development only)
- `--brep exchange.json --parametric-risk scenario.json`: separate simulated target risk from actual measured production subgroups. Quality evaluator aggregates exact below/above-limit counts, exclusive failures, failure multiplicity and cofailure matrix across all resolved records (independent of truncated trace list). Report unknown-inclusive pass bounds and cofailure overlaps. Compute descriptive model spread indices separately; actual subgroup Pp/Ppk and pooled within-subgroup Cp/Cpk with explicit target mapping and stability/distribution evidence. Zero variance/width is undefined, missing Cpk evidence cannot pass a required Cpk threshold. No inferred normality, capability certification or testing.

### Multi-route manufacturing allocation (development only)
- `--brep exchange.json --parametric-route-allocation scenario.json`: compare explicit manufacturing routes with shared reviewed functional model, independent route-specific joint process distributions and costed variable catalogs, equal record counts and aggregate solver budget. Add fixed processing and lot-size amortized setup costs; select minimum cost per started unit or conservative cost per accepted sample record from candidates satisfying common sample risk policy. Expose baseline route/level comparison and cross-route Pareto options. Requires supplied comparability, route and cost evidence; no inferred costs or certified yield, no compile/tests.

### Continuous reviewed process-offset allocation (development only)
- `--brep exchange.json --parametric-continuous-allocation scenario.json`: bounded local derivative-free coordinate polling, explicit reviewed positive-scale ranges and piecewise-linear additive process cost curves with baseline knots. Reuse discrete evaluator, fixed reviewed manufacturing domain, common joint records and nominal/cold-retry policy. Cache unique configurations, record iteration decisions, enforce evaluation and nonlinear work budgets. Sample-policy-qualified recommendation only, no continuous global guarantee, actual GD&T zone conversion or production yield certification. No compile/tests.

### Native semantic feedback and family-separated dataset preparation (development only)
- `--brep exchange.json --parametric-semantic-feedback request.json feedback.json`: regenerate candidate features and verify native face identity, UV, geometry and feature snapshots; explicit reviewed labels only, deferred/unreviewed candidates never become negatives. Incomplete geometry requires independent review evidence. `--parametric-semantic-dataset merge.json`: merge compatible archives with a shared search policy and unique native decisions, reject conflicting document-family assignment, preserve explicit whole-family holdout and provide serializable trainer dataset and holdout label list. Requires supplied reviewer/family provenance; no authentication, no training or evaluation run, no compile/tests.

### Parametric desktop workflow integration (development only)
- Expose 18 parameter-surface CLI jobs in existing workbench project/job registry with the same stamped inputs/executable and revision-checked reports: near-contact, semantic features/ranking/feedback, model draft/review, constraints, pose, propagation, sensitivity, process quality/risk, allocations and profiles. Load reviewed parametric patches alongside legacy analytic faces, permit parametric-only verified geometry with empty legacy trim sidecars, expose native identity/UV in desktop tree and selected-face inspector. Display-only UV grid only for classifier-inside cells; no fabricated display-mesh face mapping. Allow reviewed parametric rigid-pose displacement on available display mesh, and edit/export reviewed solver scenario payloads. No compile/tests.

### Revision-bound multi-stage project reporting (development only)
- Backward-compatible defaulted project history retains up to four previous distinct-job envelopes and active report for the same geometry revision. Restoring requires current exact file/executable stamps; geometry change clears history. Evidence bundle includes current historical envelopes and their hashes, explicitly counts omitted stale history. Desktop exports Markdown summaries across current stages, functional target rows, selected allocation statistics, source stamps and separately scoped native interference evidence. Stages sharing revision are not presumed compatible; raw JSON remains authoritative. No compile/tests.

### Parametric standard and process knowledge catalog (development only)
- `--brep exchange.json --parametric-knowledge request.json`: explicit edition/clause and process-observation source tables, typed cone section diameter/semi-angle, sphere diameter, torus major/minor diameter and surface-profile reference size. Match reviewed native ID and occurrence units, process/material/grade and nonoverlapping (min,max] ranges. Preserve signed deviation vs total profile-zone width semantics; compute nominal size limits and optional observed range comparison; radius effect hints only (no automatic bindings). No built-in or invented standard values, no inferred Cpk/distribution/design intent. No compile/tests.

### Parametric datum-target and GD&T hypotheses (development only)
- `--brep exchange.json --parametric-datum-targets request.json model.json`: regenerate semantic model draft; gather nominal support/locator witness points on each occurrence (exclude sliding), bounded 3/2/1 target group search with minimum spacing, normal alignment/orthogonality and cumulative point-normal row ranks 3/5/6. Preserve native face/UV and role evidence, coverage/budget status and links to characteristic hypotheses. Datum-frame ID, standard clause, material modifier and magnitude stay unset. This is not a datum simulator, force closure or full GD&T inference; no compile/tests.

### Parametric signed covariance contribution (development only)
- `--brep exchange.json --parametric-contribution scenario.json`: recompute existing two-scale nonlinear sensitivities and in-domain covariance from explicit joint process samples. Require all variables' stable slopes and a reviewed sample coverage policy; reuse shared signed covariance attribution allowing negative compensating-correlation terms. Report variance, sigma, signed shares, native face bindings and per-face maximum linked-variable indicator (not additive face or displacement attribution). Unknown or near-zero variance suppresses normalized shares. No compile/tests.

### Parametric knowledge, datum and contribution visual review (development only)
- Add three workbench jobs (42 total), dedicated standard/process provenance and 3-2-1 target review panels, target-specific signed contribution bars and native-face selection. Schematic UV/analytic segments can be colored by the dominant linked variable's signed share only where exact face/native identity is available; unavailable geometry stays gray. Explicit legend and no invented interpolation/displacement. No compile/tests.

### Native parametric functional targets and annotation geometry (development only)
- `--brep exchange.json --parametric-targets request.json`: explicit native face IDs and UV witnesses, exact nominal signed normal gap, projected distance or point distance, projection endpoint distinct from actual witness. Reuse identical measurement kernel in nonlinear propagation. Missing reviewer, source, limits or native evidence yields nominal-only candidate; no inferred manufacturing limits. Optional existing reviewed pose scenario provides bounded simple contact graph paths with distinct parallel contact IDs, strictly connectivity only. Reviewed target exports a measurement input, not a solved scenario. No compile/tests.

### Revisioned joint parametric scenario edits (development only)
- `--brep exchange.json --parametric-edit-scenario request.json`: reviewed expected-old/new changes for shared variable bounds, functional limits and same-kind contact gaps; explicitly add a regenerated reviewed native functional target or remove by matching expected limits; optional explicit manufacturing case replacement. Preserve geometry, body poses, effects/bindings and contact semantics; reject duplicates and stale expectations; run existing input validation only, not solver. Return before/after audit, process-review flags and serializable revised propagation scenario; old results invalid. No compile/tests.

### Functional target and scenario revision workbench (development only)
- Two workbench jobs (44 total); view nominal native witness annotations and graph path inventory, with projected endpoints visibly separate from actual witnesses. Require current report and loaded native face/UV agreement. Reviewed numerical revision panel displays before/after evidence, provides explicit bounds/limits edit templates and exports revised scenario for a separate propagation job. No automatic solve, new geometry inference or PMI writeback. No compile/tests.

### Reviewed multi-loop structural contact and variable graph (development only)
- `--parametric-chain-graph scenario.json` validates the existing reviewed joint model, constructs a contact multigraph and deterministic spanning forest, identifies fundamental closed loops including parallel contacts, and maps every functional target to exact direct bindings and conservative contact-mediated candidate links. Emit shared-variable target coupling and reviewed native face inventory; unbound does not mean missing tolerance. Reachability is not numerical influence, independence, or additive stack-up. Reuse solver validation only. No compile/tests.

### Paired allocation comparison (development only)
- `--parametric-allocation-compare request.json`: compare two explicitly evidenced cost/offset-scale allocations across identical joint process records and the same reviewed model. Reuse existing local nonlinear solver and sample-start policy; keep pass/fail/unknown 3x3 transitions for joint and each target, paired pass-change bounds, jointly resolved value/margin changes, cost contrast and bounded trace examples. Unknown outcomes remain unknown; no changed CAD, tolerance approval, or production-yield claim. No compile/tests.

### Multi-loop and paired allocation workbench / engineering summary (development only)
- Two additional workbench jobs (46 total). Native face selection for direct and contact-mediated variable candidates, fundamental loop orientation/IDs, shared-target dependencies. Paired joint and per-target transition grids, explicit pass bounds, signed margin/cost changes and record examples. Engineering summary reports structural cycles and paired comparison bounds separately. Existing stamped reports, raw JSON, geometry selection and CLI routing retained. No compile/tests.

### Local finite-pose constraint rank diagnosis (development only)
- `--parametric-pose-diagnostic request.json` differentiates signed geometric quantities at a locally satisfied nominal pose using two finite-difference scales inside the review bounds. Gap equality, zero-limit tangent/opposition vector equalities and near-active inequality margins are separate. Fixed chart parameters excluded; boundary flags retained; unreliable rows omitted from ranks. Per-contact row-removal rank loss is a local diagnostic only, not removable-mate proof or physical DOF. Reuse existing contact solver and rank routine. No compile/tests.

### Multi-target local sensitivity matrix and screening (development only)
- `--parametric-joint-sensitivity request.json` reuses the existing nonlinear sensitivity run. Additional near-active contact inequality state changes invalidate smooth local slopes. Report fixed/unknown/unstable variables separately, signed interval-weighted excursions, complete-only local linear box projections and scaled matrix rank, shared same/opposing-sign screening candidates. Never treat local projection as a nonlinear bound or automatically remove a variable. No new solver or compile/tests.

### Reviewed optimization-to-engineering handoff (development only)
- `--parametric-allocation-review request.json` re-evaluates the original paired comparison, validates exact level IDs, scales, costs and per-variable evidence, then applies explicit sample-policy/cost/paired-change/regression gates. Failed gate yields no revision. An independently specified manufacturing domain edit (not auto-scaled) may pass through the existing revision API with expected-old checks. Retain old-domain comparison provenance, require fresh process evidence and reanalysis; no CAD/PMI writeback or manufacturing release. No compile/tests.

### Local constraint, sensitivity and allocation review workbench (development only)
- Three new jobs (49 total). Show contact row rank diagnostics and exact native face selection; per-target sensitivity candidates, reviewed bound face links and unknown status; explicit allocation review gates and current-report export of independent revised propagation scenario only if generated. Extend engineering summary with diagnostic/qualification limits. No compile/tests.

### Deterministic nonlinear observed-extreme search (development only)
- `--parametric-extremes request.json` explores reviewed signed variable boxes using nominal, opposite corners, axis endpoints, deterministic low-discrepancy interior seeds and bounded rotating target-coordinate polls. Reuse exact existing finite contact/measurement solve; deduplicate samples and retain controlling cases, observed violations and unknown classifications. Observed extrema are not certified worst-case bounds, physical infeasibility or production yield. No compile/tests.

### Multi-policy allocation trade-offs (development only)
- `--parametric-tradeoffs request.json` evaluates one existing finite-catalog or continuous allocation run, then generates multidimensional non-dominated cost/joint pass/individual target pass/unknown frontier and explicit engineering epsilon-constraint selections. Report cheapest and highest conservative pass candidates, baseline and closest nonqualifying diagnostics. Continuous frontier covers only evaluated points under the original search policy; no invented costs, process data, or approved tolerance. No compile/tests.

### Scenario-wise process uncertainty (development only)
- `--parametric-process-uncertainty request.json` evaluates multiple separately evidenced process models through the existing quality kernel on the identical reviewed assembly and limits. Retains scenario-specific covariance and diagnostics, joint and per-target pass-bound envelope/controller IDs, maximum unknown fraction, all-model sample-policy qualification. Enforce combined nonlinear/record budget. No pooled probability, automatic correlation fitting, CAD change or production yield certificate. No compile/tests.

### Extreme, multi-policy trade-off and process uncertainty workbench (development only)
- Three new workbench jobs (52 total), controlling manufacturing case export, native functional witness selection, non-dominated candidate and qualification tables, separate process-model pass-bound panels, and engineering summary sections. Current-report input digests remain required for exports. Distinguish observations, sampled candidate results and process scenarios from certified global tolerance bounds and real yield. No compile/tests.

### No-PMI semantic human review rounds (development only)
- Prepare review packet from existing draft ranking, prioritizing incomplete geometry, abstentions and low margins; emit blank evidence/role templates with current native snapshots. Capture reviewed feedback and compare with exact model revision from one regenerated feature batch; archive labels only from explicit engineer decisions. Selected confusion counts are not holdout accuracy/calibration; no automatic mate approval or training. No compile/tests.

### Explicit staged no-PMI analysis workflow (development only)
- `--parametric-workflow request.json model.json` regenerates draft and validates reviewed native correspondence roles, adds independently reviewed exact functional targets to the explicit manufacturing model, optionally emits the existing structural chain graph, then dispatches exactly one of prepare-only, nominal, explicit case or joint-process quality. No missing specification inferred; preserve original geometry and reviewer evidence, no automatic manufacturing release. No compile/tests.

### Explicit controlling-case replay and manufactured witness geometry (development only)
- `--parametric-replay request.json` re-solves explicit signed offsets using existing propagation and measurement geometry, optional expected target values, reproduction diagnostics, witness identity, nominal and perturbed poses. No manufactured-solid reconstruction, global collision proof or compile/tests.

### Reviewed workflow and replay workbench (development only)
- Four new jobs (56 total): AI review packet and feedback archive, staged reviewed workflow, controlling-case replay. Exports from current reports; nominal/case rigid display with exact perturbed witness annotations, native face/UV identity checks and distinct local deformation caveat. No geometry writeback, automatic label approval or tests.

### Revision-stamped cross-stage handoff (development only)
- Workbench can generate a complete semantic review-round input from the original stamped semantic policy/model and blank feedback template. Extreme-to-replay input uses original stamped manufacturing model, exact variable order, controlling probe, all observed target values and original nominal start policy; explicit user-supplied numerical reproduction tolerance remains required. Input digests checked before and after reading; no auto-approval or solving. No compile/tests.

### Case-linked GD&T and multi-datum frame transfer (development only)
- `--parametric-joint-gdt request.json`: reuse existing finite propagation for explicit cases; associate separately evidenced world observations by exact case ID and signed variable vector. Transfer observations from fixed nominal, rigid occurrence or ordered 3-2-1 frames into nominal coordinates and reuse existing GD&T checks. Fixed specifications across cases; explicit material-condition size observations; joint dimensional/zone outcome and unknown handling. No inferred manufactured whole-feature geometry, datum simulator, or standard compliance. No compile/tests.

### Common-frame finite case qualification (development only)
- `--parametric-joint-gdt-policy request.json`: reuse joint analysis, explicit common-datum groups and optional dimensional limits, finite case pass bounds, unknown coverage policy, observed pair co-failures, material size/bonus and controlling zone margin audit. No new geometry or simultaneous datum mobility solver; counts are not yield or standards compliance. No compile/tests.

### Case-linked GD&T workbench (development only)
- Add two jobs (58 total), per-case datum and zone evidence, group results and material audit, nearest controlling zone margin and co-failure counts; native nominal face selection and revision-pinned markdown summary. No manufactured shape display or release implications. No compile/tests.

### Datum evidence and local deformation boundary (development only)
- Reject rigid occurrence datum mode if any of the defining faces has a local manufacturing binding. Require explicit observed locators or explicitly fixed nominal reference instead. Validate 3-2-1 policy bounds even when observations are unavailable; preserve datum mode, definition evidence and locator observation source in the report/workbench. No compile/tests.

### Same-case composite pattern handoff (development only)
- `--parametric-joint-pattern cylinders.json request.json`: bind reviewed existing axis-position checks to common lower-zone groups; reuse identical case offsets, datum frame, axis segments and material size evidence. Require aligned internal exact finite cylinder bands, one bounded common planar pose within each group, preserve numerical fail estimates and unknown cases. Independent group poses are not a physical simultaneous fixture. Reuse existing pattern solver; no compile/tests.

### Observed-case GD&T specification options (development only)
- `--parametric-gdt-spec-options request.json`: compare reviewed complete candidate base-zone limit sets inside explicit per-check bounds on unchanged observed cases; reuse measured deviations, fixed size bonuses, datum frames and dimensional outcomes. Preserve immutable out-of-size failures and unknowns; report controlling valid-size case, paired recoveries/regressions, conservative finite pass bounds and minimum explicit weighted specification change among finite-policy-qualified options. Weights are preferences, not manufacturing costs; no composite pattern reoptimization, CAD/PMI release, process improvement claim or compile/tests.

### Same-case pattern and specification option workbench (development only)
- Two jobs (60 total) with stamped source files including native cylinder-trim input for pattern cases, nominal face selection, shared shift and bounded rotation evidence, fixed/lower tier limits, per-case unknowns, and counterfactual limits/paired policy outcomes in the desktop and engineering report. No geometry writeback or compile/tests.

### Pattern evidence qualification boundary (development only)
- Separate observed fixed/size failure from numerical floating-failure estimate, preserve the combined legacy tally and report conservative finite-case pass fraction bounds treating estimates as uncertain. Display distinctions in desktop and engineering summary; no directed-rounding proof or compile/tests.

### Fixed-specification GD&T process route options (development only)
- `--parametric-gdt-process-options cylinders.json request.json`: compare disjoint route-specific explicit cases under one reviewed manufacturing-effect model, with independent starts, fixed dimensions/GD&T and optional existing pattern evaluation. Account for unrepresented records as unknown, numerical floating failure as uncertain, per-target and joint bounds, reviewed costs/lot setup, Pareto options and qualified objective candidate. No assumed geometric rescaling, route causality or physical yield; no DFM duplication, no compile/tests.

### Process-level GD&T observation acquisition plan (development only)
- `--parametric-gdt-process-plan request.json`: reuse existing catalog validation, joint process record generator and signed offset scaling for explicit selected configurations; retain source record indices and outside-domain unknowns; produce exact case vectors, locator/zone acquisition requirements and blank-reviewer evaluation template. No automatic geometry/size observation, allocation claim, nonlinear solve, approval or compile/tests.

### GD&T process route workbench (development only)
- Two jobs (62 total), catalog selection and observation planning display, stamped export of blank evaluation request and acquisition manifest, route Pareto/cost and count-bound evidence, per-target native nominal face selection, engineering summary. Exports are not engineering authorization or observation data. No compile/tests.

### Route observation intake (development only)
- `--parametric-gdt-observation-intake request.json`: accept separately supplied route batches into the blank planned template, exact signed offsets and case IDs, validate zone/observation shape and material size evidence independently of local solver resolution. Track missing checks/locators and acquisition sources; prepare evaluation input without adding fabricated observations. No physical verification, qualification or compile/tests.

### Stamped observation intake handoff (development only)
- Add the 63rd workbench job, per-case coverage and provenance, blank intake request export from planning, and prepared route evaluation export after intake. All handoffs check report input digests; no automatic evaluation or release. No compile/tests.

### Common-vector bounded acceptance filter (development only)
- Extend the existing outward interval search (not a second solver) to accept explicitly selected probe limits, material-aware axis zones, slabs, axis groups and ideal gauges on the same numerical vector. Preserve physical datum boundary filters; separately record acceptance-excluded and unresolved retained boxes. Empty selection keeps the previous envelope mode. No nonlinear solid/fixture proof, compile or tests.

### Fixed-manufacturing-state common floating qualification (development only)
- `--floating-case-qualification trim.json cylinders.json request.json`: reuse the compiled bounded first-order model, freeze the manufacturing columns in reviewed variable order, and search a shared adjustable configuration for selected dimensions, material-aware axis zones, gauges, slabs, patterns, cylindrical fields or explicitly node-only profile limits. Report witness / proven model-infeasible / unresolved / outside-domain separately, optional base feasibility diagnosis and normalized/decoded motion vectors. No manufactured solid, nonlinear seating or statistical yield claim. No compile/tests.

### Floating fixed-state route comparison (development only)
- `--floating-case-process-options trim.json cylinders.json request.json`: reuse route partition/cost rules and one compiled conditional floating case analysis; compare explicit disjoint case sets by numerical common-configuration existence bounds, uncertainty and externally supplied cost. Distinguish modeled cost per witnessed record from physical accepted-unit cost; report Pareto options and reviewed finite-policy candidate only. No fabrication yield, route causality or compile/tests.

### Conditional floating workbench (development only)
- Add two jobs (65 total), selected scope and native nominal face highlights, per-case search/pruning and base diagnosis, decoded first-order body/datum/common-pattern motion vectors, route cost and existence-bound report. Never feed the numerical linear witness to rigid pose preview or native interference. No compile/tests.

### Conservative modeled whole-profile acceptance (development only)
- Add explicit ProfileField selection and opt-in interpolation evidence. Contract signed profile node limits inward by the existing outward interpolation remainder; reuse common-vector interval search. If no sufficient witness, search original necessary node limits: only complete exclusion there proves model infeasibility. Empty contracted interval or node-only witness remains unknown. Preserve raw nominal geometry error separately, not a physical whole-surface certificate or arbitrary NURBS implementation. No compile/tests.

### Fixed-state adjustable challenge sensitivity (development only)
- `--floating-case-sensitivity trim.json cylinders.json request.json`: generate bounded explicit one-variable positive/negative challenge cases from one in-domain anchor; preserve variable unit, signed actual offset and evidence. Reuse common floating qualification (including selected profile field), compare witnessed/proven-infeasible/unknown transitions and existence-change bounds without treating nonunique adjustable poses as derivatives. No clipping, global sensitivity, probability or compile/tests.

### Explicit datum stage constraint conflict diagnosis (development only)
- `--floating-datum-diagnostics trim.json cylinders.json request.json`: re-use the compiled floating model and fixed-case acceptance, counterfactually omit only the selected stage locator rows / required ideal boundary. Preserve all other bands, target scope, fixed vectors and column bounds. Compare to original case, report potential-rank evidence and recovered numerical witness or contradictory monotonicity requiring review. Never change original model, assume ordered seating or approve a physical datum release. No compile/tests.

### Modeled profile and floating diagnostics workbench (development only)
- Add two jobs (67 total), show necessary/sufficient profile search evidence and inward limits, per-variable challenge transition bounds and selected datum stage release comparison, nominal face links and stamped engineering report. No finite pose preview, physical datum change, yield or compile/tests.

### Legacy profile report evidence boundary (development only)
- Preserve node outer bounds and node inclusion separately. Only explicitly confirmed interpolation exposes modeled whole-field outer bounds/inclusion in the original floating report and desktop. Older requests without confirmation default to node-only evidence; no manufactured geometry certificate or compile/tests.

### Fixed-state structural influence screening (development only)
- Compile signed nonzero coefficient support from existing mate, datum, probe, zone and slab rows for the reviewed fixed-state acceptance scope. Separate direct coefficients from conservative adjustable-column connectivity; cap ranked shared-support candidate pairs at 64. Never infer perturbation steps, physical sensitivity, covariance or approval. No new geometry engine or tests.

### Explicit two-variable coupled qualification (development only)
- `--floating-case-interactions trim.json cylinders.json request.json`: same reviewed floating model, one anchor and 1–10 documented variable pairs with signed steps in their original units. Generate A, B, A+B cases without clipping; reuse aggregate case search limits and compare binary existence contrast with unresolved intervals. Structural shared factors are included for investigation, never proof of causal interaction. No probability, derivative, physical seating or tests.

### Structural and coupled challenge workbench (development only)
- Add 68th job, expose compiled factor index, variable links and structural candidate pairs, reviewed four-state challenge offsets, status/contrast and underlying case witnesses. Engineering summary preserves index mapping and challenge state distinctions. Existing revision-pinned nominal face highlighting remains unchanged. No tests or physical pose preview.

### Target-to-influence provenance (development only)
- Preserve per-target compiled acceptance before deduplication; map actual probe, planar/slab and expanded pattern/gauge member zone indices to structural factors. Label original dimensions, profile nodes, cylindrical field slabs and datum stage rows where source trace identity is available. Fixed variables remain visible but are excluded from pair suggestions; display reviewed domain and target factor mapping. No synthesized steps, no target approval, no tests.

### Finite manufacturing coalition challenge (development only)
- `--floating-case-coalitions trim.json cylinders.json request.json`: 2–5 reviewed signed steps, distinct manufacturing variables and one fixed anchor. Enumerate every subset (up to 32 fixed states), no clipping, no inferred step size. Certify finite-lattice minimal loss/recovery only when all proper subsets have opposite proven numerical status, never by assuming monotonicity. Alternating existence contrast is interval-valued or unavailable outside domain; not a mixed derivative or yield. Existing aggregate search budget applies. No tests.

### Selected-target conflict localization (development only)
- `--floating-target-conflicts trim.json cylinders.json request.json`: explicit fixed anchor, 1–12 reviewed targets and bounded 1–24 deletion queries. Compile once; greedily delete a selected target only when remaining constraints are proven infeasible, preserve required assembly and datum boundaries. Witness on deletion proves necessity in subsequent reduced scopes; unknowns never prove minimality. Report an order-dependent inclusion-minimal conflict, unresolved minimality or proven empty selected conflict. Empty selected scope is internal only; no engineering release. No tests.

### Conditional manufacturing-domain projection (development only)
- `--floating-manufacturing-projection trim.json cylinders.json request.json`: one reviewed fixed anchor, one selected manufacturing column, original unit and explicit strict partition of its entire domain (2–25 edges). Release only that manufacturing column within each closed bin while holding other offsets fixed; reuse selected acceptance, sufficient/necessary profile semantics and aggregate work guard. Return proven-empty bins, merged non-excluded necessary outer set and exact numerical witness points; never claim all values in a non-excluded interval are allowable. No auto allocation, distribution or tests.

### Coalition, conflict and projection workbench (development only)
- Three new jobs (71 total). Show subset mask/step provenance, conflict target indices/attempts and conditional projection bins/witness points with existing nominal-face identity and case evidence. Export corresponding engineering summary tables; no physical release, pose preview, optimization approval or tests.

### Reviewed interval-option screening (development only)
- Conditional projection accepts up to eight explicit candidate manufacturing intervals with distinct IDs and evidence within the original domain. Solve candidates independently alongside the 24 partition bins using the same compiled model and shared bounded search budget (32 total). Report existential witnesses, proven exclusions, unresolved results and intersections with known-empty bins. Detect inconsistent overlapping witness/exclusion evidence. No inferred interval, cost, process capability, all-values guarantee or approval. No tests.

### Joint manufacturing-domain projection (development only)
- `--floating-joint-projection trim.json cylinders.json request.json`: 2–4 distinct reviewed axes, explicit full-domain partition edges, at most 24 Cartesian closed cells. Existing shared model runs with only selected manufacturing columns variable, other anchor values fixed. Report joint witness vectors, proven-empty cells and remaining necessary outer cells, with contradiction checks at overlapping boundaries. No independently recombined marginal values, physical seating, probability or tests.

### Uncontracted fixed-adjustable robust box certificate (development only)
- Extract shared bounded-model input validation and add an outward-interval enclosure of the original uncontracted box. Freeze all adjustable coordinates at an actual common numerical witness; keep manufacturing box intact, use existing mate/datum/acceptance checks and inward profile limits. Only full containment is sufficient for every point under that fixed configuration; failure to enclose remains unknown. Report row indices lacking enclosure and required/selected enclosure separately. No inferred physical robust seating, no new solver or tests.

### Conditional joint tolerance allocation Pareto screen (development only)
- `--floating-joint-allocation trim.json cylinders.json request.json`: 2–4 manufacturing axes, 1–12 reviewed option boxes, named baseline, documented route-specific manufacturing envelopes and comparable recurring started-unit costs, optional cost ceiling. Eligibility requires a sufficient fixed-adjustable uncontracted whole-box proof, containment of the supplied process envelope and cost gate. Pareto minimizes supplied cost and prefers coordinatewise interval inclusion (no sum of mixed units). Unknown alternatives are listed, not dominated. No inferred process capability, yield, unique optimum or automated release. No tests.

### Joint projection and allocation workbench (development only)
- Add 72nd and 73rd jobs, render joint-axis ordering, per-cell existence and uncontracted sufficient fixed-adjustable proof, and per-option route/cost/process evidence, containment, proof and Pareto status. Existing nominal face highlighting and stamped engineering summary retained. No physical pose preview or release. No tests.

### Versioned joint allocation engineering proposal (development only)
- `--floating-joint-allocation-review trim.json cylinders.json request.json`: explicit snapshot of document, anchor, variable order, target scope, candidate, cost policy and original Pareto IDs. Recalculate current allocation; proposal only when selected option remains on unchanged Pareto front with whole-box proof, contained process envelope and cost gate. Independent engineering evidence and expected original/proposed bound for every changed axis; parent and proposed revision IDs required. Output a proposal record only; no scenario/geometry/PMI edit, no release, reanalysis mandatory. No tests.

### Allocation proposal review workbench (development only)
- Add 74th job, create an intentionally incomplete review template only from the current stamped original allocation input and eligible Pareto selection. Leave reviewer, revision IDs, independent evidence and acknowledgement unset. Show recalculated gates, revision changes and export proposal only while the review report is current. No automatic scenario application, release, or tests.

### Adaptive manufacturing-domain partition (development only)
- `--floating-adaptive-projection trim.json cylinders.json request.json`: reviewed 2–4 variable axes, max 63 queries, bounded depth and relative width. Split unresolved cells on largest relative coordinate width; preserve actual parent/child records, closed full-domain cover and unresolved leaves on budget/depth/numeric limit. Existing uncontracted fixed-adjustable proof and infeasibility exclusion only; check contradictions across witness and excluded cells. No probability from volumes or inferred physical robustness. No tests.

### Continuous conditional tolerance-box expansion (development only)
- `--floating-box-expansion trim.json cylinders.json request.json`: reviewed seed containing supplied process envelope within original model domain, 2–4 axes and explicit face order, max 33 queries. Greedy outward trial then midpoint refinement, accept only fresh uncontracted fixed-adjustable proof. Unknown shrinks trial bracket, never establishes maximality. Return candidate bound draft with supporting query, process provenance and mandatory new comparable cost review. No carried-forward cost, global optimization, automatic approval or tests.

### Independent revised allocation-model reconstruction (development only)
- `--floating-joint-allocation-rebuild trim.json cylinders.json request.json`: re-run original allocation review, require valid versioned proposal and explicit fresh anchor in revised bounds (all unselected offsets unchanged). Create typed independent scenario with only reviewed manufacturing bounds narrowed, recompile same B-Rep and selected target scope and independently evaluate the selected option with preserved route/cost evidence. Emit separate model draft only after fresh sufficient whole-box proof and gates. Preserve original, no CAD/PMI edits, no global Pareto claim from single-option replay, no release or tests.

### Adaptive, expansion and independent reconstruction workbench (development only)
- Add 75th–77th jobs. Show adaptive parent/child records and unresolved leaves, continuous expansion attempts and candidate draft with cost review warning, original review and independently recalculated rebuilt model evidence. Prepare incomplete rebuild request only from stamped successful review; no inferred anchor. Export candidate/rebuilt draft only from current report. No automatic scenario replacement or tests.

### Piecewise sufficient candidate-box feasibility (development only)
- Optional reviewed nondegenerate adaptive candidate sub-box inside original manufacturing limits. Every closed split retains both children; all leaf uncontracted fixed-adjustable proofs together establish conditional for-every-manufacturing-point existence of some numerical adjustment, possibly different per leaf. A proven-empty leaf disproves universal model feasibility for that root, remaining unresolved leaves imply unknown. Report root bounds and coverage status in workbench and engineering summary. No continuous pose path, single fixed configuration, probability, physical guarantee, or automatic optimization eligibility change. No tests.

### Explicit piecewise-adjustable allocation eligibility (development only)
- Joint allocation optionally accepts a reviewed piecewise policy on 1–4 named nondegenerate candidates and bounded per-option refinement. Requires explicit acknowledgement that numerical adjustments may differ between cells. Adaptive fallback only when fixed-adjustable proof is absent and cost/envelope gates pass; eligible only with complete sufficient leaf cover. Proven-empty leaf defeats whole-box eligibility, unresolved remains unknown. Cross-check intersecting closed sufficient/excluded regions and actual joint witnesses. Review snapshots the policy and proof kind; rebuilt model repeats same conditional proof or stronger fixed proof. Old requests default to fixed proof. No physical adjustment path, release or tests.

### High-dimensional structural grouping and joint screen (development only)
- `--floating-highdimensional trim.json cylinders.json request.json`: explicit 5–16 variable candidate box including anchor. Full joint search uses same compiled model and uncontracted proof; structural factor/target/adjustable connectivity forms components and 2–4-axis local blocks, retaining cross-block edges. Independently solve each block with all other values fixed at original anchor. Never combine block witnesses or infer independence/automatically eliminate variables. A proven-empty contained slice disproves universal feasibility; check contradictory full/slice classifications. No tests.

### External weighted joint-record cover assessment (development only)
- `--floating-observed-cover trim.json cylinders.json request.json`: 1–8 explicitly sourced measured or externally simulated routes, up to 4096 joint records with integer frequency weights, exact variable order/native units and explicit unrepresented counts. Fresh adaptive cover applies only to complete in-model records with all unselected coordinates equal to anchor and selected coordinates inside root. Match sufficient/excluded cells or exact joint witness; uncertain rows remain unknown, no imputation. Weighted finite existence bounds, coverage reasons and descriptive weighted Pearson on complete rows, not a population distribution, production quality or causal correlation. No DFM inference or tests.

### High-dimensional and external-record workbench (development only)
- Add 78th and 79th jobs. Present complete high-dimensional joint search separately from block slices, structural cross-block neighbors and universal counterexamples; present external record finite weighted bounds, route source types, exact cover-node/anchor evidence and descriptive associations. Existing native face links and stamped raw/engineering report retained. No inferred process data or tests.

### Weighted observed-route cost tradeoffs (development only)
- `--floating-observed-route-options trim.json cylinders.json request.json`: rerun external joint-record cover assessment, one documented external cost row per route, comparable cost scope, lot size and explicit witness/unknown/cost gates. Mixed measured/simulated routes require independent comparability evidence. Pareto compares started-unit cost, lower numerical finite-record existence fraction and unknown fraction only among eligible routes; modeled ratio bounds use existing cost module and unavailable zero denominator. No physical pass cost, inference, population yield or selection approval. No tests.

### Observed-route tradeoff workbench (development only)
- Add 80th job and prepare incomplete cost comparison from stamped current observed cover assessment. All cost amounts, thresholds, evidence and acknowledgement unset; no fabricated defaults. Display eligible Pareto, route cost, finite numerical fraction and unknown gates with engineering summary and nominal target links. No tests or automatic route selection.

### Goal-oriented workbench and engineering handoff (development only)
- Keep 80 CLI jobs and their existing engines. Default desktop ribbon: Open model, Analysis target, Automatic analysis, Tolerance optimization, Engineering report. Nine expert families are opt-in; no flat 80-task list.
- Six goals (unified discovery, axial, radial, spatial, parametric, floating) select bounded discovery, draft, reviewed calculation or optimization routes. Require the original job inputs; never substitute an unreviewed draft for an approved scenario. Unified discovery does not auto-approve or calculate an unspecified target. No route executes all jobs.
- Reuse the existing stamped CLI service; verify input and executable identity across each stage and at route completion. Acknowledgement authorizes calculation, not engineering approval.
- Maintain existing report history, precise face links and export. Explicit route evidence refresh distinguishes retained current, stale, unreadable and absent reports; current means input provenance, not manufacturing compliance. History is bounded.
- Known reviewed-template source/destination pairs can save and attach a draft to the appropriate expert task; user retains explicit execution and review. Other JSON templates stay manual. No invented PMI, measurements, limits, manufacturing observations, or Drafton geometry engine changes. No build, testing or accuracy claims.

### Candidate review and independently archived target cases (development only)
- Typed axial and radial candidates reuse existing AI draft outputs, exact occurrence/face IDs, source catalog/context and original nominal paths. Functional-target discovery consumes the shared rank instead of redundantly referencing an unavailable model. Review edits explicit limits, origins and confirmations only; no default zero for missing values.
- Existing five workbench entrances remain; reviewed candidates save a separate source/approval/target directory. The project case book stores up to 128 independent reviewed cases, original input and executable stamps and links to result files. Activating a case restores its own inputs, not another case's latest result. Each calculation is explicitly acknowledged and archived under a new directory; older result files remain on disk, project metadata points to the latest result per case.
- Summarize each current reviewed result with original worst interval, acceptance limits, reported individual decision and signed lower/upper margins. Missing or unverifiable results remain unavailable. Summary refresh/export verifies source, case inputs and archived result; no aggregate yield, cross-case correlation, joint tolerance allocation or physical minimum clearance is implied.
- Only the existing axial and radial approved routes participate in the case book in this stage. No new solver, Drafton parsing, PMI invention, process observations, build or tests.

### Shared axial case review and allocation (development only)
- Select 2–64 calculated axial cases with identical bound B-Rep revision, catalog and process context stamps. Reuse existing shared-stackup canonical occurrence-face and normalized-axis identity, including signed reversal. Show source contributors and block differing canonical deviation/nominal/evidence/kind; never silently split one exact identity or merge radial/axial variables.
- Explicit reviewer and sharing-source confirmation creates a shared-stackup request with separate lineage manifest; recheck source cases before and after export. Existing Shared job evaluates reviewed paths; no additional CLI job.
- Existing OptimizeShared job receives a policy built from the actual shared result variable order. Width bounds, sources, and reciprocal cost coefficients start blank; no inferred manufacturing capability or automatic application of symmetric proposals.
- Display solver outputs and signed Jacobian with exact face links, allocation half-widths and numerical surrogate-cost diagnostics. Keep independent cases distinct from shared axial interval results; no shared process distribution or joint yield, no radial/axial joint model without explicit reviewed mobility/process input. No build or tests.

### Reviewed mixed axial/radial ideal-mate workflow (development only)
- Use an existing current ConstraintAudit mobility result and calculated axial cases to prepare DraftSpatial requests with explicit small-rotation domain. Existing spatial engine establishes finite planar witnesses and coherent channel basis; no automatic fixation, contact approval or geometry reconstruction.
- Review existing spatial draft and calculated radial cases. Reuse exact cylinder-face identities; reject conflicting reviewed diameter deviations/origins. Candidate size-only coordinates are bounded variables, not statistical independence. Keep geometry, mobility, channel IDs, variable units and reviewed diameter limits locked. Explicitly review kinematic bounds, diameter coefficients and projected clearance/axis-position requirements. Never transfer the size-only clearance threshold into a projected requirement without new evidence.
- Feed JointFit and OptimizeJointFit existing CLI jobs; policy template preserves actual variable IDs and mm/rad units. Cost/width fields start blank. No auto application of proposal.
- External joint observation contract binds exact document revision, full ordered variable vector and units, measured/external simulation source and complete finite records. No resampling, manufacturing-data invention or DFM-rs replacement. Explicit confirmation and stamped input lineage; conditional process results only, out-of-domain records unknown.
- Display actual mixed constraint margins, finite station/face links, process record counts, conditional bounds, mixed-unit allocation and re-evaluated constraints. Include engineering report. No new solver task, build, test, or accuracy claim.

### Core convergence: shared exact contact evidence and bounded curved search (development only)
- The automatic axial workflow, gap hypotheses, semantic features and multi-target drafts borrow one validated planar contact report for the current scene and trim input. The report is internal and cannot be injected from a user JSON file. Existing path weights, eligibility and engineering confirmation rules are retained.
- For automatic curved parametric contact discovery, cache root trim/cell enclosures, exclude only pairs outside the existing conditional distance/opposition bounds, order remaining pairs by lower distance bound and center distance with stable face-ID tie breaks, and allocate remaining visit budget across scheduled pairs. Reviewed explicit pair order is unchanged. Distinguish root exclusions, eligible pairs, omitted pairs, and incomplete leaf search in contact, semantic and draft reports. Incomplete candidates still abstain; no proof of full-solid clearance or assembly mate intent.
- Development only: no new analysis job, dependency or button; no compilation, test, real STEP, trained-model or performance validation.

### Core convergence: axial graph compression and candidate screening (development only)
- Represent the unit-cost complete graph of same-occurrence axial dimensions implicitly; preserve direct real source-face paths, explicit path checking and existing contact ranking. Pair count is conceptual rather than allocated edge count; analytical plane and external contact budget remain bounded.
- Inferred gap targets exclude already-retained finite contacts, require a dimension/contact route, compare the signed support-path nominal against the finite trimmed separation interval plus geometric/numerical comparison margin, and report bounded rejection details. Explicit reviewed target workflows are unchanged. A positive gap does not prove unobstructed clearance.
- Use the existing shared-stackup exact canonical endpoint/normalized-axis identity and sign to suppress inferred duplicates; retain every explicitly identified target and report equivalent explicit identities without merging limits or tolerance decisions.
- Planar contact and gap discovery spend pair-check budget on cross-occurrence pairs only. Cylindrical fit discovery considers cross-occurrence opposite material-side pairs only. Stable IDs and geometric criteria remain unchanged; fit enumeration is hole-first. Truncation remains explicit, no unsupported topology promoted.
- No new worker task, button, solver, test or compilation.

### Shared axial variable drafting (development only)
- Index repeated source-face dimensions already produced by the multi-target nominal path draft using the existing shared-stackup exact identity and coefficient sign. Preserve each target/edge use, canonical signed nominal and asymmetric deviation, source, link kind and semantic blocking status. Report contradictions and missing bounds before review, with an explicit 4096-identity index limit; do not assign physical variable IDs or approve any shared variable.
- The approved shared-stackup evaluator additionally compares the signed canonical nominal for every reuse, and still requires exact reviewed bounds, origin and identity. No statistical independence or correlation is inferred. No new job or build/test.

### Analytic semantic corpus intake and diagnostics (development only)
- One shared analytic feature schema validator covers export, training and inference; reject invalid family encoding, nonfinite/out-of-contract feature values, same-occurrence or duplicate unordered pairs and invalid batch metadata. Existing model schema and score cutoff are unchanged.
- Existing `--semantic-train` accepts either the original positional-feature dataset or a native-reviewed dataset with schema `tolerance.analytic_reviewed_training.v1`. Both call the original supervised trainer. Reviewed dataset top-level fields: schema, dataset_id, model_id, reference_length_mm, train, test. Each assembly supplies document_key, family_id, family_assignment_evidence, reviewer, source, exchange (Drafton exchange v1), planar_trim, cylinder_trim and decisions. Each decision supplies a/b FaceKey, a/b_occt_tshape_id, relation_kind, expected_features (eight original feature values), confirmed_relation (boolean or null), and engineering_evidence. Face orientation is the exact feature-row order (hole then shaft for fits). The intake recomputes candidates from the supplied exchange and sidecars, matches native IDs and feature snapshots, rejects stale decisions and split leakage. Deferred and unreviewed rows never become negatives. Evidence is a caller assertion, not independently authenticated PMI.
- Training report retains aggregate held-out metrics and additionally shows per-relation and per-family confusion/precision/recall/F1 and positive/negative label coverage. No held-out scores affect model fitting. These are label/candidate-ranker metrics, not full geometric recall, real industrial accuracy, calibrated confidence or production quality.
- No dataset or trained weights invented; no training, test, compilation or CI performed during development.

### Datum direction diversity and nominal frame intersection (development only)
- Within the existing 16-face per-occurrence datum search, preserve representatives of distinct unoriented support-normal families before filling slots by AI evidence score. Expose retained faces, direction-budget coverage and numerical normal-span rank (not physical constraint rank). Orthogonal triples remain hypotheses, not datum intent. Individual frame failures and output omissions are reported rather than aborting all valid occurrences. Zone applicability uses the strict normal/axis direction criterion; no tolerance or observations invented.
- Compute nominal datum origin from the intersection of the three original support planes relative to the primary anchor, separately from the right-handed orthonormal frame orientation. Verify finite residuals against a roundoff-only coordinate-scaled margin, not manufacturing tolerance. The existing confirmed GD&T and draft workflows reuse this implementation. No generalized datum simulator or composite GD&T standards conformance is claimed.

### Ordered datum conditioning and joint observed-zone diagnostics (development only)
- The existing ordered 3-2-1 locator evaluator reuses the exact nominal three-plane intersection, solves observed origin relative to the primary point, checks the smallest primary triangle altitude and projected secondary span and verifies cumulative point-normal row ranks 3/5/6 with relative, normalized lever arms. Numeric rank is not generalized datum seating, trim validation or physical contact force evidence.
- Existing GD&T evaluator separates static nominal-zone compatibility from observed checks. Joint dimensional/GD&T analysis validates all static zones before propagation, caches nominal datum frames and uses the same single-check kernel. Locator residual and rank diagnostics are retained for each observed datum frame. A case-specific transfer or zone evaluation failure remains unknown with a diagnostic, not a fabricated fail/pass or loss of every other result; malformed input identity, observation shape and static definitions are rejected.
- Common-datum joint policy reports decision-unknown separately from incomplete evidence (known failures can coexist with missing checks), per-check unknown reasons, signed size-limit margin separately from zone margin, and pairwise observed pass/fail contingency plus the finite co-failure fraction lower/upper bounds. A known passing member rules out co-failure even when the other is unresolved. Existing policy thresholds still use decision-unknown fraction; no inferred process probability/correlation, simultaneous datum simulator or new analysis task. No build or tests.

### Directional nonlinear extremes and joint violation evidence (development only)
- Reuse resolved nominal and individual axis endpoint probes to propose target-specific mixed-sign nonlinear search seeds. Re-solve every distinct candidate with the existing local assembly solver within the original evaluation budget; cached probes are reused. Missing axis evidence is explicit and suppresses the additive prediction, not the observed measurement. Seeds precede interior points and coordinate polls, so a tight budget can reduce latter coverage. Neither an affine prediction nor a resolved extreme certifies a global bound.
- Report lower/upper observed margins, separate violation counts, and the controlling observed limit (ties are unspecified). For every target pair, count same-probe joint pass, each single failure, joint failure and unresolved probes; retain a joint counterexample input vector where available. Report the largest observed simultaneous failure count and its witness. Counts describe deterministic search coverage, not likelihood or production yield. No new analysis command, workbench task or solver.
- Scope is restricted to standalone tolerance analysis. No DFM or other manufacturing evaluation integration. No compilation, tests or CI execution in these changes.

- For multiple targets the existing rotating coordinate poll now includes one joint failure-count objective. The center is a resolved probe maximizing simultaneous failures; ties prefer the nearest still-passing acceptance boundary, then original probe order. Track joint poll attempts and newly evaluated joint probes separately. This heuristic shares the same total evaluation budget and may trade individual-extreme coverage for joint counterexamples. It does not certify that the largest observed count is globally maximal, infer correlation, or add a task/button. No tests or compilation.

### Coupled continuous allocation and paired deviation evidence (development only)
- Existing continuous allocation rotates coordinate priority. On a stall it checks adjacent reviewed cost knots and, if still stalled, rotating two-variable combinations with same/opposite scale changes. Every new configuration uses the existing common-record nonlinear evaluation and the original unique-evaluation budget. Report per-round new evaluations by search stage and the sampled Pareto indices using the existing dominance rule. Tight budgets can limit pair coverage; no global optimum or drawing-tolerance change.
- Existing paired allocation comparison now records a 4x4 lower/within/upper/unknown transition table per target, signed margin change extent and worst paired before/after margins. Histogram index k corresponds to the jointly resolved after-minus-before count of violated targets equal to k minus the target count; unknown pairs are separate. Bounded transition examples carry raw offsets in reviewed variable order and before/after violation counts. No additional solves or external process service. Results are conditional finite-record evidence, not manufacturing release.
- No new task, button, DFM integration, CAD/PMI writeback, compile or test.

- The existing allocation review now carries per-target trade-off advisories from the fresh paired solve: observed pass regressions, lower-to-upper and upper-to-lower violations, conservative paired change, worst paired margins, after-policy slack evidence, and counts of records with more/fewer/unchanged simultaneous violations. Unknowns trigger an advisory. These findings remain separate from the expressly configured review gates; no automatic PMI or tolerance change, no new analysis task, no DFM integration and no build/test.

### Shared-variable screening, mixed sensitivity and covariance evidence (development only)
- Existing joint sensitivity report adds variable-level review priorities across all functional dimensions: stable or fixed coverage, unresolved targets, relative local excursion, exact bound faces and single affine term consuming a nonnegative nominal acceptance margin. Priorities separate missing evidence from small effects, retain original model vector order, and never exclude a variable or treat a local derivative as a nonlinear bound.
- Existing mixed sensitivity retains four observed additivity residuals in --, -+, +-, ++ order, maximum observed absolute residual, solved-corner count and branch-state evidence across the associated axis and corner probes. Raw mixed estimates remain observations; a separately qualified same-observed-branch value requires both consistent axis slopes and all residuals. Single-scale mixed differences do not certify a Hessian or nonlinear interaction bound. Nonfinite or zero denominators are unavailable.
- Existing covariance contribution distinguishes fixed zero intervals (zero effective coefficient, no measured derivative required) from missing or unstable nonfixed sensitivities, and explicitly guards contact-active changes. For attributable target rows, expose diagonal variance, positive/negative signed pair-term sums, reconstruction discrepancy and the top 16 absolute nonzero cross terms with omission count. Uses the same reviewed in-box record covariance and existing signed-attribution kernel, not an inferred process law. All-fixed models still follow the existing sensitivity-request step contract.
- Standalone tolerance scope; no new analysis command, button, DFM integration, compile, training or tests.

### Admissible one-sided and two-scale mixed sensitivity (development only)
- Existing sensitivity step chooses symmetric probes when both sides of the reviewed interval admit the requested step. Positive-only or negative-only intervals anchored at zero use four admissible offsets h, h/2, h/4 and 3h/4 with the corresponding sign. Check coarse, fine, inner and outer secants and unchanged observed contact state; do not invent a derivative on the prohibited side. The two-sided consistency field stays absent for one-sided cases. Joint sensitivity and covariance contribution use a common qualified local slope helper and retain the one-sided evidence status. Fixed-only scenarios may request no steps while existing model preconditions still apply.
- Mixed interactions now use signed low/high rectangles with exactly matched axis sample indices and explicit corner coordinates. Symmetric rectangles retain their old order; any one-sided coordinate uses the same-domain nonzero offsets h/2 and h. A positive-positive residual is only available for an actual positive-positive corner. No off-domain probes.
- Existing nonlinear work limit is factored into a shared guard. Preserve existing coarse rectangles; allocate complete half-scale rectangles to interaction requests in input order if the original work limit permits, including retry allowance. Compare coarse and fine mixed estimates with relative tolerance only (first-derivative absolute tolerance has different units). Explicitly distinguish missing budget, branch change/unresolved, incomplete evidence and relative disagreement. Two-scale agreement is not a Hessian convergence or global bound certificate. Additional runtime is possible within the unchanged work cap.
- No new analysis task, workbench button, external DFM integration, tests, compilation or CI.

### Exact scalar limit and reviewed assembly conflict diagnostics (development only)
- Existing chain-graph audit groups exact equivalent functional expressions by occurrence, face, native shape ID and exact UV. Point distance is symmetric and nonnegative; fixed-world projected distance may reverse witness order and/or direction with signed limit conversion. Following-A projections are matched only in the same witness order, and signed-normal gap is never inferred from reversed witnesses. Intersect all canonical limits, report controlling target IDs and disjoint gap. Nominal distance coincidence and approximate normal/direction match are not expression equivalence.
- Fixed ordered contact correspondences are grouped separately; ideal gap bounds and bounds relaxed by the existing solver residual are intersected with pair-distance constraints. Compare necessary ranges against identical signed-normal or direct/reversed point-distance targets. Sliding contacts and reversed normal expressions are excluded from this scalar check. Arithmetic contradictions and relaxed diagnostics do not certify full nonlinear feasibility/infeasibility or physical assembly contact.
- Existing AI review retains native witness and geometry snapshot traces, ranked candidate indices, omitted contact/coverage counts and flags. When a propagation model is present, reuse the chain-graph audit and its validation, attaching the findings and a conflict-resolution status without solving or changing reviewed limits. The scenario remains available for correction/diagnosis; downstream solvers are not globally blocked. Pose-only review does not run the propagation structural audit. No asserted full coverage even when no known coverage gap is reported.
- No new analysis task, workbench button, DFM integration, CAD/PMI writeback, compilation or tests.

### Reference connectivity, shared effect inventory and review coverage (development only)
- Existing structural chain-graph report records fixed occurrences (nominal or nonzero fixed bounds), free pose-coordinate count per contact component, deterministic shortest endpoint path to a fixed occurrence and ties for equally near references. Expose cross-component functional targets, nonfixed variables linked only structurally, unbound endpoint faces, and nonfixed variables without any structural target link. Direct endpoint links also record their component. These are connectivity and input-coverage diagnostics, not datum establishment, physical mobility, zero sensitivity or proof of missing tolerances.
- Audit exact face/native-ID effect channels with more than one variable and distinguish nonfixed variables. Compare complete per-variable effect inventories using exact matching face, native ID and kind, same/opposite translation/radius/tilt coefficients (with exact tilt pivot) or UV form direction/coefficient signs. Report matching action orientation, bounds, units and affected faces. These signatures indicate potential redundant numerical parameterization, not identical physical tolerances, inferred statistical dependence, or proof of double counting. No merge, exclusion, inferred process or changed variable order.
- Existing AI review exposes compact structural advisories for reference ties, disconnected target components, endpoint bindings, nonfixed-variable coverage and potentially duplicate actions. Contact-only review reuses fixed-witness scalar gap conflict checks without creating a propagation scenario. Sliding checks remain excluded and reported. Advisory fields and existing conflict-resolution status do not automatically approve, modify or block all downstream calculations. No new task, button, DFM integration, compile or tests.

### Reviewed correction impact, allocation gate coverage and AI review diversity (development only)
- Existing scenario revision reuses the validated structural graph before and after explicit edits. Report conflict finding keys (category and exact member IDs) added, removed or retained, and per-edit structurally related before/after target IDs, variable/contact IDs and exact faces. Changed membership can change a key without resolving underlying conflict. No numerical re-solve, automatic correction, changed CAD/PMI or old-result reuse; invalidation stays global. A conflicting revised scenario is retained for diagnosis with an explicit status.
- Discrete allocation advice reuses the same evaluated catalog results: best value, threshold and count of satisfying alternatives per joint-pass, unknown and target-pass gate, distinction between individual numeric reachability and simultaneous numeric reachability, nominal gate separately. Attach structural scalar findings, unlinked nonfixed variables, equivalent action warnings and exact face/target links for changed variables. Preserve the existing finite-sample recommendation and do not imply engineering approval, global feasible allocation or external process capability.
- Existing AI review preparation keeps geometry-incomplete, abstained and ranked priority tiers. Within each tier, diversify across occurrence pairs before repeated rows, using original score margin and exact-face order for ties. Report per-pair eligible/selected/excluded counts, eligible pairs with no selected review, and eligible/selected abstention reason counts. Capture retains geometry review and abstention reasons with reviewed decisions. This selection heuristic trades some low-margin repeat rows for pair coverage; not calibrated uncertainty, full geometry coverage, labels for omitted rows or training.
- No additional analysis task, workbench button, Drafton modification, DFM integration, compilation, training or tests.


### Engineering report evidence convergence (development only)
- Existing project Markdown summary now renders requested/executed workflow stage, blocked reason, review scope, graph location and local stage evidence independently; a missing stage is not a pass.
- Case replay includes reviewed variable IDs, units, bounds, offsets and source in the original model order, requested/actual warm start, expectation counts, engineering limits and reproduction differences. Reproduction and limit conformance remain separate.
- Reviewed scenario revision includes conflict-finding key changes, edited-object evidence and structural before/after target links. Original report input-stamp freshness does not establish compatibility with the revised numerical scenario; old solver results cannot be reused as revised-model conclusions.
- Existing AI review, review packet and correction archive summaries retain selected/omitted coverage, per-pair priority counts, raw role scores and correction/abstention evidence. Allocation advice displays separate numeric gates, simultaneous reachability, structural conflicts and observed isolated/conditional option differences. No recommendation is applied.
- Uses the current stamped report envelopes and JSON as full evidence. Markdown is a bounded summary; no new worker job, solver, UI entry, Drafton/CAD-IR change, DFM integration, CAD/PMI writeback, training, compilation or tests.
