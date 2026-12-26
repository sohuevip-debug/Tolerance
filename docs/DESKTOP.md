# Tolerance engineering workbench

Development entry point (not run for this delivery):

```sh
cargo run -p tolerance-desktop
```

Select a built Tolerance CLI and the Drafton integration-branch executable.
Enter an explicit document revision, select STEP and an existing parent folder.
The workbench creates a new output subdirectory, using the CLI's existing
--drafton-step-full orchestration. Alternatively attach existing three JSON
exchange files and choose Load verified geometry.

Choose a workflow on the right and supply the required JSON inputs (existing
CLI schemas); run in a background worker. Browse the report and select an exact
related face to return to the geometry schematic. For draft workflows, export
target data or open the appropriate template, edit explicit assumptions and
save to a new JSON file; select that file for the approved workflow. Approval
is decided by existing backend geometry/source checks, not the desktop UI.

Save project as project.tolerance.json. Reopening verifies current geometry;
a stored report is displayed only if its input digests and executable match.
Export checks again. Paths reference external assets (not portable embedded
files). The report envelope includes job, revision, executable and input
digests. Native STEP source and native geometry remain Drafton's responsibility.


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
