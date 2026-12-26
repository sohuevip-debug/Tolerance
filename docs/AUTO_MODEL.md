# Unified no-PMI model recommendation and selected targets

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
