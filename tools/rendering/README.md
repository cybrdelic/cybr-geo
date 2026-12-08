# Optional native-scene rendering and inspection

These tools consume the actual arrays and placements produced by the
constructive examples. They are not dependencies of the CYBR geometry package.
The studio renderer adds lights and a floor, but no product geometry. Native
section views are constructed before rendering.

## Native construction and display

From the repository root, install the optional native CAD dependencies and the
Python image dependencies used by the output tools:

```bash
python -m pip install '.[solid]' Pillow
python -m examples.constructive.run iris --no-edits --no-inspection
```

Outputs are under `build/constructive/iris/`. Omit the two flags to construct
the supplied edits and actual native section. `--no-step` omits only the
requested native STEP output, not native geometry construction. The runner
guards the legacy assembly-check entry points present in the installed
package; absent historical private modules are recorded as unavailable rather
than assigned fabricated zero-call counters.

## Reduced-material resident CPU preview

Build the included C++20 source against **Embree 4.3.3**, whose runtime version
is checked by the renderer. A compatible TBB/system runtime and compiler are
also required. Embree headers and their Apache License are in `preview/embree4`.
`preview/embree_dependency.json` records the inherited dependency provenance.
No compiled executable or runtime library is committed.

```bash
make -C tools/rendering/preview BUILD=. EMBREE_LIBRARY=-lembree4
python -m examples.constructive.run iris --live-preview
```

If the runtime is outside the linker search path, provide its actual path as
`EMBREE_LIBRARY`. The Python adapter launches the executable beside its source.
The supplied Linux source/build profile does not imply that a native Windows
port has been tested.

Initial resident delivery shares immutable display definitions by native
resource and material. Local geometry edits upload new definitions and rebind
only the declared instances; restoring a retained definition reuses its
existing geometry. See [shared-delivery evidence and fixture](preview/SHARED_DELIVERY.md).
The fixed-membership adapter admits at most 32 geometry rebindings/new
definitions per packet, with a separate explicit budget for retained payload.
This display cache does not certify native mechanical relationships.

The preview uses RGB GGX/diffuse transport. It explicitly records omitted
optical and appearance fields, including refraction, anisotropy, coating,
microtexture, wood finish and fabric sheen. Default measurements use 1024×768,
four samples, three bounces and completed PNG output. Initial scene preparation
and subsequent local updates are measured separately.

## Cycles studio rendering

Install Blender 4.3.2 separately. The tested isolated OIDN Python binding is
`oidn==0.2.1`, with native OIDN 1.4.3. Keep it outside Blender's Python runtime:

```bash
python -m pip install --target tools/rendering/oidn_runtime oidn==0.2.1 --no-deps
python -m tools.rendering.studio --scene build/constructive/iris/scene.json \
  --shots hero mechanism macro --width 1600 --height 1200 --samples 32
```

The wrapper passes its Python executable and configured OIDN directory
explicitly. Use `--oidn-root` for another installation. Direct Blender calls
must set `CYBR_RENDER_PYTHON` and may set `CYBR_OIDN_ROOT`; there is no hardcoded
workspace interpreter. Image receipts record the scene, actual loaded native
array archives, renderer source and finished image hashes, as well as settings,
setup, geometry loading, tracing, filtering and PNG completion. A scene manifest
can remain unchanged when its geometry arrays change. The showcase packager
therefore matches both manifest and array hashes; an earlier render receipt
without archive hashes needs a new render before inclusion in a current package.

Archive-backed occurrences in a flat native scene share Blender mesh datablocks
when their exact array references and mesh interpretation match. Object material
slots and placement matrices remain per occurrence. Source normals, UVs and
triangle indices are preserved; no mesh simplification is performed. Inline
arrays and differing projection frames retain independent meshes. The image
receipt records the loader source hash and actual resource reuse counts. This
keeps repeated physical components from multiplying renderer memory without
changing the native scene or requiring another CAD build.

For primary-form inspection, add `--clay` to use neutral rough materials over
the same geometry. These receipts identify the neutral override explicitly;
keep inspection images separate from authored-material studio comparisons.

### Views without rebuilding CAD

`--view-overrides PATH` accepts a JSON object keyed by existing shot names:

```json
{"spindle_section": {"camera": {"eye": [0, -400, 660], "target": [0, -42, 660], "lens_mm": 65}, "fit": false, "include_patterns": ["^spindle\\."], "exclude": [], "studio": {"floor": false}}}
```

Camera and studio fields merge with the original shot; lists replace rather
than append. `include` and `include_patterns` intersect, and exclusions are
then subtracted. Set either inclusion field to `null` to remove that filter.
Only camera, fitting, visibility, exposure and the supported studio light/floor
fields are admitted. Unknown shots, geometry/material changes and component
transform overrides are rejected before the wrapper launches Blender.

Each overridden batch receipt records `view_overrides` with the exact file
path and SHA-256. Each image receipt additionally records its `shot_patch` and
full `effective_shot`. The scene hash remains the hash of the original loaded
scene bytes; archive hashes still identify the actual original loaded arrays.
The pure helpers `load_view_overrides(path, shots)` and
`apply_view_override(shot, patch)` in `view_overrides.py` can also be used by
packagers without importing Blender or loading geometry.

## Portable displays

The inspector command includes an actual native section. Generate it with the
default runner (without `--no-inspection`) before exporting:

```bash
python -m examples.constructive.run iris
python -m tools.rendering.export_glb build/constructive/iris/scene.json output/LUCENT.glb
python -m tools.rendering.make_inspector build/constructive/iris/scene.json \
  build/constructive/iris/inspection_section/scene.json --out output/LUCENT.html
```

GLB and the self-contained WebGL2 inspector represent the same native-derived
arrays. The inspector provides hierarchy, visibility, selection and authored
cameras. It is not a native editor or a photographic-render benchmark. Full
exports are explicit output work; they are not mandatory edit finalizers.
