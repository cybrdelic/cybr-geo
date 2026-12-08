# Working on CYBR GEO

Read [the modeling workflow](docs/AGENT_MODELING.md) before building or revising an
asset. Read [the construction API](docs/CORE_WORKFLOW.md) and
[functional authoring](docs/FUNCTIONAL_AUTHORING.md) before constructing a
mechanism or claiming a functional relationship.

- Preserve the small general-purpose core. Object-specific design belongs in
  examples; simulations and image-fitting workflows belong outside the core.
  Do not add boot, car, tree or other asset factories to fix an example.
- Inspect the actual source and installed package before choosing operations.
  Do not silently replace a stronger earlier construction with simpler panels.
  Distinguish an asset regression from a core regression using the same authoring
  program on both core versions before drawing a conclusion.
- Build primary form first, actual construction second, detail third. Use shared
  curves, surfaces and measured features, not independently guessed coordinates.
  More polygons, smoothing, textures and lighting cannot repair wrong structure.
- Author new mechanisms from typed interfaces and shared construction authorities.
  Generate actual receiving cuts, seats, retention and declared local motion
  domains. Publish declared dependent features transactionally. Keep native-solid
  validity and local domain admission; names and metadata do not establish function.
  Do not append a whole-assembly scan or mandatory finalizer to this workflow.
- Preserve source and previous good results. Inspect multiple clay views and
  sections of the actual result. Passing tests is not proof of visual quality,
  physical function, structural strength or an “AAA” standard.
  A valid connected solid can still omit an intended span after a Boolean.
  Qualify a new continuous-member family against its declared native endpoints
  and extent, and inspect its actual exported resource before scaling repetition.
- For large examples, count physical component occurrences and distinct native
  definitions separately. Repeated fasteners, strings and rolling elements have
  real roles; arbitrary splitting, decorative duplicates and triangle counts
  do not demonstrate additional mechanical complexity. Establish the primary
  form and a representative complete mechanism before expanding repetition.
- Preserve normals, UVs and correspondence when exporting; verify what the
  receiving renderer actually loads. Keep all deliverables tied to one source
  and core revision. Never present stale media as a new build.
- A construction film must show operations in the 3D view, including intermediate
  and removed geometry, not merely reveal completed parts. Explain setup lines
  honestly rather than inventing a geometric effect for an import or assignment.
- Fix a core defect with a minimal reproducer and a general fix. Use focused local
  tests and relevant examples; do not introduce slow CI as a substitute for
  inspecting geometry or as an unnecessary prerequisite to showing progress.

## Surface-network additions

Read [SURFACE_API.md](SURFACE_API.md) for the additional APIs. Earlier releases
do not necessarily include these exports; record the actual imported revision. SurfaceNetwork seam constraints
and joined tessellation are not automatic closed-solid construction or design
quality guarantees. Preserve returned corner normals and UVs in render/export.

## Constructive and legacy assembly paths

New constructive programs use the named `cybrgeo.interface_graph`,
`cybrgeo.detail_features`, `cybrgeo.presentation` and `cybrgeo.detail_scene`
modules. Keep product-specific recipes in examples. A scoped constructor owns
its functional interfaces; graph budgets bound affected dependency counts and
display budgets bound resident display arrays. Neither guarantees native-kernel
latency, all physical behavior, or a universal manufacturing qualification.

The existing `Assembly` and `Graph(physical=True)` APIs retain their explicit
legacy checking contracts. When choosing one, follow
[FINAL_ASSEMBLY.md](docs/FINAL_ASSEMBLY.md) or
[PHYSICAL_ASSEMBLIES.md](docs/PHYSICAL_ASSEMBLIES.md) completely; do not bypass a
rejection, waive penetration, or treat `assume_valid_solid=True` as a test.
Those APIs are not mandatory gates for the constructive path. Focused library
fixtures and requested full exports remain separate, explicit operations.
