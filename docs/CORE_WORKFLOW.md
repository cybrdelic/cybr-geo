# Construction APIs and their scopes

Use the existing types, not a catalog of object-specific classes:

- **Mesh** for explicit surfaces and attributes. Author with `loft`, `sweep`,
  `heightfield`, or fields, then apply explicit edits. Sampling and subdivision
  do not invent the missing real-world shape.
- **Solid** for optional analytic operations (CadQuery/OpenCascade). Keep B-reps
  through cuts/joins and export once, rather than repeatedly converting meshes.
- **Feature / Frame** from the existing root namespace for an authored reference measured on real geometry.
  `Feature.at(SurfaceAnchor)` handles a point on a curved triangulated surface;
  explicit `Correspondence` supplies its lineage through edits.
- **InterfaceGraph** from `cybrgeo.interface_graph` for new relationship-first
  construction. Typed authored interfaces and pure feature constructors declare
  their dependencies. Edits stage only the affected dependency closure and
  publish it atomically. Use the shared families in `detail_features` and actual
  local receiving/support geometry; see [functional authoring](FUNCTIONAL_AUTHORING.md).
- **Part / Bundle** from `cybrgeo.presentation` to carry native parts, explicit
  material roles and rigid placement. `NativeScene` from `cybrgeo.detail_scene`
  consumes changed feature outputs, preserves unchanged display resources and
  applies explicit per-feature detail policies and display-memory budgets.
- **Graph** retains its existing dependency API. Its optional
  `Graph(physical=True)` mode has the [legacy mesh checking contract](PHYSICAL_ASSEMBLIES.md).
  `op`, `part`, `fit`, `edit` and earlier `op`+`body` callers retain their behavior.
  The separate [analytic Assembly](FINAL_ASSEMBLY.md) retains exhaustive checking
  for callers explicitly choosing it. Neither is a required finalizer for the
  constructive path.

Existing root imports are preserved for compatibility. Advanced operations are
also available in their focused modules; this pass adds no new root export.

The existing root `cybrgeo.Feature` continues to mean `cybrgeo.mates.Feature`.
The dependency descriptor `cybrgeo.interface_graph.Feature` is a different,
explicitly namespaced type. The NumPy-only core and optional `solid` extra are
preserved. No renderer or product recipe becomes a package dependency.

Graph budgets bound affected features and dependency edges, not native-kernel
wall time. Initial feature construction and initial display population traverse
their declared outputs; subsequent changes visit their actual dependent scopes.
Requested complete STEP/GLB exports still traverse the requested output. Export
work is not a mandatory mechanical audit.

## Existing geometry and relationship capabilities

1. Profiles share one planar-ring validator across mesh extrusion, CAD extrusion,
   CAD loft and shell sweeps. Invalid crossing/touching/nested/backtracking rings
   fail before construction. CAD loft no longer triangulates a mesh cap just to
   validate its input.
2. `cut_through(..., frame=frame)` handles straight through-cuts along any rigid
   orientation and derives depth from the finished host. The no-frame XY/Z path
   is unchanged. Profiles are local to the frame, not world XY coordinates.
3. `sweep(..., closed=True)` closes the actual topology and distributes transported
   frame holonomy around the loop. No duplicated end ring or seam cap is needed.
4. `Feature.at(anchor)` supplies a point/frame on a curved triangle surface.
   `Feature.follow(correspondence)` preserves explicit lineage. A Feature-valued
   graph node can be the `fit(target='contact')` dependency, so host edits can
   rebuild their reference and then dependent placement.
5. Anchor input validation and rotation immutability defects are fixed.

## What this does not fix

A point frame is not a curved contact footprint, insertion corridor, or a model of
fabric. A loop can still self-intersect if the chosen section is too large or its
path folds onto itself. Profile validation does not certify a swept 3D volume.
Arbitrary CAD remeshing still needs authoritative correspondence; named circular
vertex labels may cease to be circular after subdivision and correctly fail.

Pair-wide overlap exceptions still do not express feature-local contact rules.
There is no automatic closed-loop design solver, universal nonintersection,
production retopology/UV pipeline, or proof of mechanically functional assemblies.

The test suite demonstrates explicit bounded behaviors. AAA asset quality still
requires geometric authoring, reference-based proportions and visual qualification;
it cannot be obtained from an API name or number of tests.
