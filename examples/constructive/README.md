# Constructive native examples

These original product programs share CYBR's typed native interfaces,
`InterfaceGraph`, immutable `presentation.Part` records and local `NativeScene`
delivery. They do not call `Assembly.build()` or the legacy assembly-wide
checker. Local dimensional admission and intrinsic native-solid validity
remain active. The optional old APIs keep their existing behavior.

Product-specific geometry recipes live in `features/`; the general library
contains shared threads, glands, fastening, dependency and representation
capabilities. Examples import the installed `cybrgeo` package and do not inject
a vendored package or import a downloaded product model.

| Example | Native construction and interface focus |
|---|---|
| VELLUM (`pen`) | Formed nib/feed, connected fluid routes, sealed piston and retained filling train |
| VECTRA H4 (`brake`) | Hydraulic bores/glands, friction stack, retained rotor hardware and connected hose termination |
| LUCENT (`iris`) | Curved leaves, shared pin-slot kinematics, received pivots, ring capture and assembly-access gate |
| CALDER (`kettle`) | Formed hollow vessel, connected tapered outlet, captured strainer, handle fastening and dual-thread knob insert |

Install the native extra and run from the repository root:

```bash
python -m pip install '.[solid]'
python -m examples.constructive.run iris kettle
```

Outputs and per-stage measurements are written under `build/constructive/`.
Native shapes are completed before a build/edit timer ends. Pose reuse is
labeled separately from native geometry changes. The default run also writes
the declared edited states, STEP and actual native inspection sections.
`--no-edits`, `--no-inspection` and `--no-step` select requested output work;
they do not enable hidden fallback assembly scans.

The companion [rendering instructions](../../tools/rendering/README.md) explain
the optional CPU preview, Cycles studio renderer, GLB exporter and offline
inspector. `api.py` holds example-only cameras/materials and the small Example
record; native part records belong to `cybrgeo.presentation`.

The source retains explicit dimensional domains and physical boundaries.
Geometry, appearance and nominal fit observations do not establish mechanical
load capacity, manufacturing readiness, thermal/optical performance or a
million-component scalability result. See the individual recipe documents,
[functional authoring](../../docs/FUNCTIONAL_AUTHORING.md), and the included
historical measurement records for the exact demonstrated scope.
