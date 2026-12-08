# CANTOR 88

An original large native grand-piano geometry study built on the constructive
CYBR branch. The visible furniture and the internal component families are
authored in `piano.py` and `features/piano_features.py`; no product meshes or
external CAD models are imported.

## What is actually constructed

- One tangent cubic-Bezier outline drives the asymmetric case, lining, formed
  perimeter chamfers, soundboard, ribs, cast perimeter and open lid. The straight
  treble cheek reserves a full-width action bay before the bent tail begins.
- The actual keyboard has 52 shouldered white caps and 36 raised black caps in
  the A0–C8 layout. Its separate wooden levers have different dogleg geometry,
  received balance/front guide pins, bored balance weights, felt punchings and
  actual threaded capstans. A curved native key cover begins immediately behind
  the cap ends and is received by the case/lining stock.
- Eighty-eight bounded action scopes contain wippens, jacks, repetition forks,
  springs, bored hammer shanks and flanges, retained center pins, knuckles and
  formed backchecks. Each hammer has its own graded native wooden core and felt
  envelope. The largest rest envelope is below the shared string plane.
- The original uncrossed string layout contains 224 physical strings, grouped
  as 12 single-string, 16 two-string and 60 three-string courses. Every string
  is one connected native member containing a speaking span, tuning wrap,
  received tuning-pin tail and a headed hitch loop whose return enters its
  own actual receiving hole. Unison reuse is explicit;
  repeated placement is not counted as a new native design.
- Actual wire directions drive the tuning-pin holes, staggered anchor layout,
  continuous bridge grooves, received bridge pins and the hitch casting. The
  bridge begins on the real soundboard support plane. The parent casting
  reserves the wooden bridge region instead of filling it with intersecting
  ribs.
- Sixty-eight dampers use course-specific native felt grooves. Their stems lie
  between the actual wire lanes and pass through received soundboard guides.
  Four gauge/course families share their actual native local definitions and
  retain all 68 installed poses. The highest twenty notes have no damping heads
  in this study.
- Three native hinges have complementary knuckles, double-headed pins, actual
  rim/lid mortises, head-access recesses and native threaded fasteners. The
  flattened prop, both fork throats, received pins, underside seat and mounting
  fasteners share the same installed lid placement.
- The undercarriage includes received case braces, action endplates with real
  rail pockets, three tapered legs with actual tenons, receiving mortises and
  modeled bond layers, leg-derived ferrules, open caster forks, received stems,
  rounded wheels and retained axles. Each caster includes an actual thrust
  sleeve between fork and leg, and a received cross-pin through stem, leg and
  ferrule to retain the assembly when lifted. The fork roof follows the wheel
  envelope plus its declared clearance.
- Three pedal controls contain native lever castings, a common received axle,
  pull rods, received under-keybed cranks and threaded mounting carriers. Those
  crank outputs are the explicit mechanical boundary of the pedal family.

## Constructive ownership and completed operations

`InterfaceGraph` owns the case, rail, individual key, action, hammer, string,
bridge-pin, damper and hardware scopes. Native members and their receiving
geometry consume shared dimensions or actual source shapes. The source fails
if a declared physical member constructs more than one disconnected native
solid; this is a local constructor property, not a product-wide pair scan.

Initial construction and full requested exports traverse the declared outputs.
The supplied local edit changes the middle hammer's formed felt thickness from
2.2 to 2.6 mm while regenerating its matching core. Only the two native hammer
members are changed. The supplied inspection isolates five actual key/action
modules and physically sections the central action/hammer with native cuts.

No `Assembly.build`, `assembly._check` or `Graph.build` call is part of this
example's construction path. The shared runner instruments and prohibits those
entry points, records the actual imported package path and branch/revision, and
ties outputs to the finite imported-source inventory.

## What this study does not establish

This is a dimensioned, regulated-at-rest geometry study. It does not establish
musical tuning, an accurate sound model, string tension, iron/wood stress,
escapement across a full key stroke, repetition speed, friction or fatigue.
The steel-string geometry does not model real bass-string copper windings.
The pedal control family stops at its received under-keybed crank outputs;
complete sustain/sostenuto/shift trapwork beyond those outputs is not modeled.
No acoustic or manufacturing qualification is inferred from attractive renders
or native validity.

The native build, initial display, local geometry edit, native/GLB exports,
resident preview and CPU studio render remain separately measured operations.
Development pilot timings are not final performance claims. See the completed
runner/render receipts for source hashes, counts, settings and measured stages.

The hero shows the complete installed geometry. The interior shot explicitly
isolates the string, plate, bridge, damper and soundboard subassembly so those
relationships fill the view. The painted-casting and felt microfinishes are
appearance-only shader parameters; they do not displace native geometry, add
components or substitute for mechanical detail.

The undercarriage view explicitly isolates the native keybed, supporting
braces/endplates, legs/casters and pedal controls. It shows their installed
interfaces from below without the lid and upper furniture obscuring them.

## String-constructor regression and scoped evidence

The first complete render exposed a material native construction error: a
multiway Boolean sometimes returned a valid, connected tuning coil while
discarding the requested speaking span and inserted tail. Seventy-two of the
88 delivered course resources were affected. For course 43, the faulty native
result had only a 7.96 mm longitudinal envelope and 16.787 mm³ volume. Native
validity and solid count were insufficient to establish that the requested
feature survived the operation.

The corrected wire is one continuous native sweep. Tangent Bezier transitions
connect the inserted tail, native helix and exact straight speaking span; an
exact hitch arc connects to a short tangent return entering a real hole in
the hitch pin. Both pin receivers consume the actual owned path. The former
15 mm free return also intersected a neighboring hitch loop by 0.53144 mm³ in
the named two-string fixture; receiving the compact return in its own pin
removes that unsupported crossing.

One fixed `StringBankInterface` owns the 3.0 mm unison spacing, 8.0 mm upstream
anchor stagger, mirrored hitch routing, 0.95 mm bridge-pin radius and hitch
position law. It admits only this explicitly qualified layout. Bridge bores,
pins, string contact lanes, damper grooves and receiving anchors all consume
those dimensions. The single-string damper retains its 2 mm stem offset;
the two- and three-string families place the stem between their actual lanes.

Run the explicit regression with:

```sh
python -m examples.constructive.qualify_piano_strings --output build/constructive/piano_strings.json
```

The fixture checks all 88 native wire definitions against intended inserted
tails, winding and transition points, speaking start/midpoint/bridge contact,
hitch crown and received return. Native volume is compared with the area and
length of the owned pipe path. Four gauge representatives also pass through
the actual native display-array builder. Sixteen named native interface
checks and separately labeled analytic neighbor/damper bounds cover the
reported receiving and routing failures. This is a requested constructor
regression; it is not part of ordinary model construction, does not enumerate
assembly pairs, and does not qualify loaded string behavior or acoustics.

## Structural reference

Yamaha's instrument guide describes the relation between the hammer, repetition
mechanism and damper, and the manufacturing sequence for strings, keyboard and
action. These references informed the study's mechanical organization; CANTOR
is an original design and is not a model of a Yamaha product:

- https://www.yamaha.com/en/musical_instrument_guide/piano/mechanism/mechanism003.html
- https://www.yamaha.com/en/musical_instrument_guide/piano/manufacturing/manufacturing003.html
