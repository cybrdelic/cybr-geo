# VECTRA H4 — original constructed hydraulic brake

The model is authored in CYBR native feature code. No downloaded brake geometry,
imported mesh or image-generated product is used. The assembly boundary includes
the rotor, carrier, hub adapter, four-piston caliper, pads, local hydraulic
passages, inlet hose and end fitting. The upstream master cylinder, vehicle
fork/frame and wheel are explicit external interfaces.

## Construction depth

- **Rotor and mounting:** a 24-slot wave friction ring, six curved carrier arms,
  corresponding floating-bobbin bores, spool shoulders, bearing washers,
  positive circlip grooves, six threaded hub receivers and mating socket bolts.
- **Caliper:** two sculpted and perimeter-rounded CNC bodies with machined relief
  pockets, shallow native CYBR/H4 markings, four actual blind piston bores,
  shared receiving seal grooves, a connected drilled gallery and split-face
  crossover passage, two full tie bolts/hex nuts/washers, and rear 51 mm frame
  mounting lugs with actual bores.
- **Pads and retention:** sector friction material with cut gas-relief slots,
  formed backing/retention eyes, a full through-pin, a native retaining groove,
  split clip, axial spacer and finite-thickness formed anti-rattle spring.
- **Hydraulics:** closed pressure ends on the hollow pistons, installed rectangular
  seals in matching glands, threaded gallery plugs with crush washers, hollow
  cross-drilled bleeders with conical seats and captured elastomer dust caps,
  and a hollow threaded banjo bolt, eye chamber and paired copper washers.
- **Hose:** one continuous native straight/arc/straight hollow liner, two complete
  counterwound reinforcement layers, straight termination lands, hollow inserted
  spigots with rounded retaining barbs, matching installed liner profiles and
  reinforcement envelopes, captured ferrule lips in actual neck grooves, and a
  threaded M5 external hydraulic port. The model describes installed geometry;
  crimp forces, hose pullout and leakage ratings are not claimed.

Every named thread is a real native helical construction shared with its receiving
cut, not a stack of rings or a texture. Standard hardware is reused as immutable
native geometry; placements are not counted as unique designs.

## Shared dimensions and domain

The leading and trailing piston radii generate their receiving body bores and
seal grooves. The pad thickness controls actual pad geometry and piston contact
placement. The rotor vent count changes its native topology independently.
The inner caliper stock begins at Z=6.7 mm, preserving at least 0.35 mm clearance
for the maximum admitted pad/rotor stack. Bridge material remains outside the
maximum admitted wave-rotor envelope. Necessary kernel validity stays enabled.

`make_example()` uses the existing CYBR InterfaceGraph and individual output
features for each body half, piston, gland, pad, fastener group and fluid port.
Its `feature_scopes` attach the actual outputs to the feature-local native scene
store. Dependency-count budgets are not represented as native-time guarantees.

## Inspection and representation

`make_inspection('section', base)` removes actual native material through the
leading piston axes and matching pad/seal stack. `make_inspection('thread', base)`
sections the body and female nut to expose the same engaged male/female thread.
Both are separately named inspection products and do not change or inflate the
baseline assembly.

The 16 reinforcement wires retain complete native swept solids. Their normal
presentation representation evaluates the exact same native spline and circular
radius, with 16 circle samples and 0.22 mm requested longitudinal spacing. The
receipt records circle sagitta and sampled surface/interpolation errors. These
are finite observations, not a universal continuous error certificate. Finer
requested representations fall back to native tessellation.

## Qualification and limits

`qualify_native_interfaces()` is a development fixture, never called by normal
construction. It reads actual native cylindrical radii for baseline and changed
piston/bore/gland products; checks the external mounting and pad-pin receivers;
and inspects the two explicitly paired native retention/thread products. It also
rejects unsupported domains. There is no exhaustive pair scan or mandatory
whole-product finalizer.

This geometry does not certify road use, pressure rating, thermal performance,
friction coefficient, fatigue, torque/preload, elastomer behavior or manufacturing
process capability. The examples are original geometric mechanisms, not a
replacement for engineering qualification. Authoritative timings belong to the
root runner's final `build/constructive/brake/measurements.json`, not concurrent development
smoke runs.
