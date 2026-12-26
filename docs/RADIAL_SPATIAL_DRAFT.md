# Radial and spatial drafting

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
