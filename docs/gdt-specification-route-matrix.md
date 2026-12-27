# Specification × route decision matrix

This workbench layer does not add any calculation job or main toolbar entrance.
It uses the existing case-linked GD&T specification comparison and route
comparison tasks. Only individual-zone models are supported; pattern groups and
simultaneous fixture assumptions are not silently reduced to individual zones.

1. Complete the observed process route calculation.
2. In Engineering Report, export **Compare specifications on observed route
   records**, fill explicit reviewed bounds, weights and candidates; run the
   existing specification comparison. Its locked analysis is taken directly
   from the observed route request.
3. Export **matrix candidate selection**. Preserve document and both report
   digests. Select 1–8 distinct candidate IDs that were already evaluated.
   The original specification is always included.
4. Calculate the reviewed candidate matrix and select a new archive parent.
   Each candidate changes only the reviewed individual base-zone widths; the
   route CLI is invoked on the same geometry, case membership, observations,
   datum systems, material rules, independent starts, targets and input costs.
   Original project jobs and report history are not replaced.
5. Review the matrix in the report view, or reopen the archive later. It stores
   the exact source request bytes and reports, per-candidate requests and CLI
   reports, original selection and final summary. A missing or incomplete
   archive cannot be presented as a completed matrix. Reopening checks file
   content identity and reconstructs the decision rows without solving.

The frontier includes only rows within reviewed specification bounds that meet
the original route finite-case policy and have a finite route objective. It
minimizes that objective and weighted absolute change in specification,
maximizes the lower bounds of the joint and individual target pass fractions,
and minimizes the unresolved fraction. It does not use a weighted sum or
automatically prefer one point. The existing pooled specification policy result
is reported separately because it combines disjoint route populations and does
not count unrepresented records. Paired changes are always within one route
versus its original specification, never between independent routes.

Costs are frozen across specification alternatives by design: no fabrication
cost reduction is assumed when a specification changes. Specification-change
weights are preference weights rather than monetary costs. These are finite
observed records, not production yield, causal process improvements, released
PMI or approved process plans. Evidence content checks are not cryptographic
signatures or independent attestations.

## Review diagnostics

Select a matrix row to inspect the joint lower-bound shortfall, unresolved-fraction excess, nominal dimensional failures, unavailable objectives, reviewed specification bounds and each target's individual shortfall. The view reconstructs these diagnostics from the archived route policy and case results. Where the active Drafton geometry stamps and document revision match, the original target FaceKeys can be selected in the existing 3D viewer. A historical archive never claims a mapping to a different active geometry. Diagnostics do not automatically widen a limit or change a process.
