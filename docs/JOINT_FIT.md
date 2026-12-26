# Joint fit and mixed tolerance analysis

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
