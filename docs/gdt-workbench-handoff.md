# Observed GD&T workbench handoff

The existing five workbench entrances and 80 expert tasks are unchanged. On the Engineering Report page, the **Observed GD&T workflow** menu derives transitions from the current or retained source calculation. A stale source must be rerun.

| Source task | Next handoff |
| --- | --- |
| Parametric propagation | Case-linked GD&T |
| Case-linked GD&T | Common datum group, movable pattern, specification comparison, independent process planning |
| Case-linked pattern | Independent process planning including the reviewed pattern |
| Process plan | External acquisition instructions and observation intake |
| Observation intake | Observed route comparison |

1. Export a handoff. The `source` evidence and `locked` payload identify the original geometry, CLI, case ordering, model and report. Do not edit these fields.
2. Complete only `editable`. Null numeric settings and blank evidence are intentionally not approved defaults. Supply explicit datum/zone definitions, thresholds, policy and/or externally acquired observations as appropriate. Case vectors must match the exact source order and units.
3. For process planning, the transition deliberately starts new independent records, removing old cases and observations from the new locked plan and disabling continuation. This does not modify the source calculation. Catalog choices, process records, cost and policy are supplied explicitly.
4. Export the acquisition instructions from the process plan. The receiving metrology or external simulation adapter returns records in `editable.batches` in the intake handoff, keyed by route and case. Do not return the instruction-only fields inside observation records. No measured points or sizes are synthesized. Unrepresented records remain unknown.
5. Select **Run completed handoff (confirm reviewed inputs)** and choose a new evidence archive parent. The workbench reconstructs the source from stamped inputs, rejects edits to locked fields, checks the request schema, and calls the existing CLI job. The original solver is authoritative for semantic/numerical validation. No calculation is started by an export alone.
6. The unique evidence directory contains the reviewed handoff, solver request, source request bytes, source report, output report and provenance manifest. Engineering bundle export includes the archive content identity status where available. The manifest is not a cryptographic signature.

No PMI is created or automatically released. B-Rep identity is provided by Drafton; the workflow does not add another CAD reader, solver, DFM engine or metrology engine. Finite-case results are not a production yield estimate. Specification comparison and process selection are engineering review aids, not approvals. The workflow requires explicit reviewed input; it does not replace the existing expert task inputs.
