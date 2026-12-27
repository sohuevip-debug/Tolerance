# Source-locked dimensional sensitivity and target conflict review

The existing five entrances and 80 calculation tasks are unchanged. This
workflow reuses parametric propagation, joint sensitivity and signed covariance
contribution. It does not estimate gradients of supplied GD&T point/axis
observations, or introduce a second nonlinear solver.

1. On Engineering Report use **Screen dimensional sensitivity** from a current
   propagation, joint GD&T or observed route calculation. The exact source
   dimensional model is locked. Pattern-route dimensional witnesses can be
   screened; pattern/zone derivatives are not available.
2. Provide explicit symmetric probe steps within each signed variable domain,
   optional interaction pairs and slope/screening tolerances. The template
   lists only potentially symmetric nonzero domains, with null steps. Remove
   unselected rows; the existing sensitivity job accepts at most 32 probes.
   Fixed and unprobed variables remain visible, rather than being excluded.
3. Run the handoff and refresh **Dimensional sensitivity and target conflicts**.
   For each variable, the review intersects each target's local linear
   admissible offset interval with the original symmetric probe. Other offsets
   remain nominal. Empty individual intervals, disjoint pairs, partial known
   intersections, and unprobed or unstable cells are reported separately.
   This is a local diagnostic; even a nonempty interval does not certify a
   nonlinear assembly or an acceptable manufacturing process.
4. Inspect variable bindings, original source and exact FaceKey/TShape
   identities. Select a linked face in the existing viewer. Export the
   evidence report to preserve the source report hash and input stamps.
5. Optional **Compare dimensional contribution with external process records**
   handoff locks the identical sensitivity request and requires independently
   supplied empirical process data and validity policy. Context is shown
   only when geometry, executable and probe-model identity match. A current
   observed route report is joined only when its dimensional model is exactly
   equal. Route records and external covariance records are not assumed to
   be the same population. No per-case gradient or causal cost is inferred.
6. **Re-solve explicitly reviewed dimensional offset cases** exports a locked
   model plus editable case IDs and signed vectors in the existing variable
   order. Use 1–128 fresh case IDs and explicitly reviewed values in the original
   bounds. The new propagation request disables continuation. It replaces
   the propagation job attachment when the operator runs that handoff; the
   source sensitivity and original request/report are archived. The results
   are numerical dimensional calculations, not newly measured GD&T data.

No automatic widening or tightening of specifications, PMI release, route
approval, process capability or production yield inference is performed.

The review view displays the selected variable's signed contribution terms separately from each route's dimensional target pass bounds, failures, unknowns and numerical estimates. Missing variance terms remain blank; there is no inferred causal link between the nominal sensitivity, external covariance data and route-specific observed outcomes.
