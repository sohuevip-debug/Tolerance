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
