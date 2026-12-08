# LUCENT — native variable optical diaphragm

LUCENT is an original CYBR optical module with **nine curved leaves, a common
control ring, actual retained pins and receiving slots, a captured ring race,
physical travel stops, a removable machined bezel and native threaded cover
fastening**. Its nominal housing is 98 mm in diameter. The integral finger
barrel extends the local envelope beyond that diameter.

The source is `examples/constructive/iris.py` and `examples/constructive/features/iris_features.py`.
Every displayed product component originates as a completed CYBR `Solid`.
There is no imported product, render-only replacement, decorative mesh stand-in,
or generated illustration. The final measurements are written by the common
runner to `build/constructive/iris/measurements.json`; the development qualification is
`build/constructive/evidence/iris_qualification.json`.

## What is mechanically different

The leaves occupy **nine explicit axial guide levels**. Each 0.20 mm leaf has
0.25 mm free separation from the next leaf plane. This is a stacked optical
diaphragm, not a conventional coplanar iris with unmodeled overlapping blades.
Each carrier rivet and drive pin has a different support height tied to its
leaf's station. They are real native definitions, not metadata that asks a
renderer to suggest support.

The 36 installed occurrences use 25 completed native solid definitions at the
baseline. The nine optical leaves reuse one native boundary definition under
different rigid placements. Their pins have different native shoulder lengths.
This model does not claim a large unique population or a new topology family
for every repeated occurrence.

## One relation drives the mechanism

Let the fixed pivot radius be 35 mm and the ring's drive-pin radius be 40 mm.
For the reference leaf, the pivot is `P=(35,0)` and its pin is
`D(theta)=(40 cos(theta),40 sin(theta))`.

The leaf's longitudinal slot is its local positive Y axis. The leaf angle is

`beta(theta) = atan2(Dy, Dx-35) - 90 degrees`.

The pin coordinate along the slot is `|D-P|`. A common ring angle therefore
determines every pin and every leaf pose directly. There is no iterative
placement guess, unresolved constraint loop or retrospective collision solve.
The other eight stations rotate this same construction by multiples of 40°.

The admitted ring interval is **12° through 34°**. The native stop slot uses
the actual thumb-stem width and carrier wall radius to construct its end faces.
Development fixtures find zero native stop interference at 12° and 34°, and
0.586 mm³ of interference when the ring is deliberately placed 0.25° beyond
either limit. Invalid angle inputs are rejected before graph publication.

| Ring angle | Leaf angle | Pin position along slot | Native clear inscribed aperture diameter |
|---|---:|---:|---:|
| 12° | −26.3866° | 9.2837 mm | 33.4467 mm |
| 24° baseline | −5.4136° | 16.3424 mm | 14.2432 mm |
| 34° | 4.6988° | 22.4431 mm | 3.8978 mm |

The last column is the exact native distance to the optical axis, doubled. The
opening has nine curved edges; the value describes the clear inscribed circle,
not a claim that the opening is perfectly circular.

## Counterparts owned by the constructors

| Authority | Constructed members and receiving geometry |
|---|---|
| `IrisSpec` pivot interface | Actual carrier bore and bottom-head counterbore; installed double-headed rivet; axial shoulder; leaf receiving bore |
| `IrisSpec` drive interface | Actual control-ring receiving bore; retained lower head and shoulder; journal through the real longitudinal leaf slot; upper retaining head |
| `IrisSpec` ring race | Carrier inner and outer radial walls; ring ID/OD; upper capture washer; opened spring clip; actual carrier groove |
| Shared thumb-window authority | Integral ring stem and fluted finger barrel; angular stop faces; an axially open insertion gate; removable cover sleeve closing the upper gate |
| Shared fixed baffle | The same 19 mm optical bore radius in carrier and cover; the external pin corridors remain hidden from the optical opening |
| Shared `ThreadPair` | Real 2.5 mm diameter / 0.45 mm pitch helical cover screws, matching carrier receiving threads, smooth-shank bores, cover head counterbores and seats |

These are geometric construction authorities. Their presence does not establish
swaging force, fastener preload, wear life or a standards fit class.

### Axial retention

The carrier's pivot shoulder datum is Z=4.00 mm. Leaf planes begin at
Z=5.05 mm and advance by 0.45 mm. Each pivot and each drive pin leaves 0.07 mm
of axial space above and below its leaf. Lower heads and shoulders capture the
pins in their actual receiving members. The heads represent an installed
swaged state; they are not advertised as removable screws.

The control ring occupies Z=2.85–4.05 mm. Its lower pin heads stop at Z=2.55 mm,
leaving 0.05 mm over the carrier floor. The capture washer occupies
Z=4.08–4.33 mm and the spring clip Z=4.33–4.68 mm. The carrier groove spans
Z=4.30–4.70 mm. Including every axial gap, the ring can rise at most 0.05 mm
and descend at most 0.05 mm. Those excursions fit inside the leaves' ±0.07 mm
pin-guide clearances, preserving 0.02 mm margin at the extremes.

The fixed cover begins at Z=9.60 mm. The highest retained pin head ends at
Z=9.20 mm. None of the blade levels is inferred from appearance or repaired by
a global collision pass.

### Assembly access is geometry

A closed carrier side slot would trap the integral thumb ring and prevent its
insertion. The carrier therefore has an actual angular opening extending from
the operating slot to its top. The ring can enter axially through this gate.
The removable cover includes a native downward sleeve segment that closes the
upper opening after insertion. Its interior radius is 45 mm, allowing it to
pass the installed 44.75 mm outer-radius spring clip with 0.25 mm clearance.
Inset sleeve end faces supply assembly clearance.

The cover plate and its sleeve are one native solid, secured by the same four
cover screws. The operating slot remains open beneath the sleeve. Selected
native insertion fixtures exercise three ring angles and four axial offsets,
and check the cover's path past the installed clip. The geometry supports this
assembly sequence; swaging tooling, elastic insertion force and process
automation remain outside the example's qualified scope.

## Continuous clearance comes from occupied regions

The optical part of each leaf is made from native curved boundaries and clipped
by two exact circular constraints. At the two admitted leaf-angle endpoints,
it must fit inside the same 30.5 mm radial envelope about the optical axis.
Its local X coordinate remains negative. Across this angular interval the
radial-distance function has no interior maximum, so the endpoint constraints
bound the optical body's radius continuously through the entire motion.

That optical reservation leaves 2.95 mm to other pivot shoulders and 8.48 mm
to drive-pin heads. The outboard slot arm has its own capsule and angular-sector
reservation. Coordinate bounds separate it from other pivot posts and from
drive pins in the upper and lower half planes. The neck is confined to its
short local bridge. The nine axial strata prevent blade-to-blade material
intersection without asking arbitrary pairs to prove themselves afterward.

The development evidence records those analytic bounds separately from selected
native interface-distance observations. It does not relabel sampled optical
projection or selected native observations as a continuous universal theorem.

## The baffle is required optical geometry

The pin sectors and continuous motion envelopes are intentionally outside the
usable optical aperture. Early native projection exposed disconnected light
leaks when the housing bore was too large. The final carrier and cover consume
one **19 mm baffle radius**, which masks those outboard openings while preserving
the largest admitted central aperture.

The baseline crown of 1.0 mm was qualified at nine selected ring angles from
12° to 34°. The fixture projects the actual native leaf tessellation at a
0.010 mm chord request onto a 0.04 mm raster and finds one clear region with
zero disconnected light-leak area at those sampled states. This is baseline
axial-projection evidence. It does not qualify diffraction, off-axis optical
acceptance, stray-light finish or every parameter value in the admitted native
shape family. In particular, the 1.7 mm crown edit is demonstrated as a completed
native geometry change and rendered changed state, not as a fully qualified
optical redesign.

## Edits and work scope

The example uses the existing `InterfaceGraph` with `max_affected=40` and
`max_edges=80`. Every output has an explicit display scope with at most two
parts; all but the two-part race retention output have one part. Those are
dependency and publication bounds, not guarantees about native kernel latency.

| Edit | Actual source change | Affected output geometry |
|---|---|---|
| Aperture 24° → 34° | Common ring angle | 19 pose outputs; completed native solids reused; zero executed native construction blocks observed |
| Ring 9 → 18 windows | Count of native through-windows | One changed control-ring native member; stable component membership |
| Edge crown 1.0 → 1.7 mm | Curved aperture-edge arc | Nine leaf outputs reuse one newly completed canonical leaf definition; all stable component identities |

The topology edit removes more real material from the ring and changes its
native boundary. It is not a pose-only timing labeled as construction.
The boundary edit changes the real curved leaf edge. Native, display and
exported geometry all follow the same feature revisions.

## Views and reproduction

`hero` shows the assembled module. `mechanism` hides the actual carrier, cover
and cover screws to expose the pin-slot linkage and axial stack. `macro` uses
the same hidden-part state for a receiving slot, retaining head and pivot.
These are visibility choices over the same native parts; they add no product
geometry. The native `section` inspection cuts the actual carrier and cover
at a declared Y=−0.17 mm plane and retains the real mechanism solids.

Run the model and local edits with:

```bash
python -m examples.constructive.run iris --live-preview
```

Run the constructor-development fixtures explicitly with:

```bash
python -m examples.constructive.qualification.iris
```

The fixture is not imported or invoked by builds, edits, exports or previews.
It covers named counterparts, physical stops, the retained ring, optical
projection samples, assembly access, negative specifications, native-definition
reuse, a real topology edit and the native section. There is no ordinary
all-pairs scan, fingerprinting gate or mandatory finalizer.

Full native construction, display evaluation, local updates, resident preview,
STEP delivery and finished photographic rendering are measured separately by
the common runner. A reduced-material preview and a completed photographic
render remain different quality targets. This small optical module does not
establish million-component scaling or subsecond photographic rendering.
