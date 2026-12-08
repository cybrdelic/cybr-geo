# ATLAS 640 — original native three-axis milling machine

ATLAS 640 is a complete installed-state mechanical study written against the
`feat/constructive-features` CYBR GEO branch. It develops a compact machine into
thousands of physical component occurrences with real receiving geometry,
retention details and accessible internals. Its native construction lives in
[`mill.py`](mill.py) and
[`features/mill_features.py`](features/mill_features.py). No imported machine,
motor, rail, bearing, tool or mesh asset supplies the product geometry.

The example is deliberately an exposed service configuration. The compound
castings, rails, drive screws, spindle transmission and carrier routes remain
visible. The native `section` variant opens selected housings so that hidden
mechanical detail can be inspected. A polished image is a view of those same
native parts; it does not introduce additional product geometry.

## What the geometry contains

| System | Constructed detail and controlling relationship |
| --- | --- |
| Bed and column | Tapered native cast forms, six underside bed cores, integral rail lands, transverse column webs, open rear windows, receiving foot bores, co-seated column flange and six received mounting bolts. |
| Cross slide | Pocketed saddle, actual profiled X/Y rails, four trucks per axis, received carriage bolts, seated rail inserts, end-cap screws and wipers. |
| Vertical slide | Two received Z rails, four trucks, head rear mounting plate, recessed mounting access and an actual column bay for its drive and motor. |
| Linear truck internals | Four closed loaded/return circuits in each of twelve trucks. Every circuit has 26 full spherical rolling elements, longitudinal grooves and semicircular return channels in the caps: 1,248 received balls in total. |
| Feed transmissions | Three continuous native helical screw families with integral journals, received female nuts, mounting carriers, sleeves, bearing caps, coupled motors, actual radial clamp screws and corresponding shaft dimples. |
| Motors | Four assemblies sharing identical native cases and support hardware. Each has a finned case, capped bearing seats, bronze shaft bushes, rotor thrust sleeves, stator spacers, a received stator torque key and sixteen native conductor loops. The spindle motor has its own longer keyed rotor. |
| Spindle | Stepped hollow shaft, two native bearing packs with 40 rolling elements in total, grooved races, pocketed cages, an integral lower housing shoulder, inner and outer spacers, removable upper sleeve, shaft retaining clip and received cover fasteners. |
| Spindle torque route | Two shoulder-seated keyed pulleys, actual shaft and pulley keyways, retaining clips, a continuous native belt and a motor adapter received by the head. |
| Collet and tool | Shared native male/female nose thread, slotted collet, retaining nut and a four-flute end mill. The collet grip interval owns the inserted shank and the admitted stickout. |
| Table and vise | Four T slots with real undercuts, received rectangular clamp nuts, through-bolts and washers; a guided moving jaw; recessed jaw-plate bolts; one continuous lead screw/journal; keyed handwheel, crosspin, knob, journal bushes and a retained female nut. |
| Cable management | Three 26-link carriers. Each link has two bored side plates, two received crossbars and a hinge pin; each route also has a final terminal pin, two native routed cables, fixed/moving end anchors and actual supporting bridges to machine stock. |
| External detail | Formed gutter cut around the bed's outer envelope, integral support lugs, drain opening, radiused service cover with a real pocket/aperture and mounting taps, native identification lettering and seated feet. |

The count is not a count of unique geometries. Balls, washers, threaded
fasteners, carrier parts and common motor hardware reuse true native definitions.
Every placed instance still represents a physical part with a named role and
an actual location. The delivery receipt reports component occurrences, native
definition objects, display resources and triangles separately. None of these
quantities is substituted for another.

## Constructive authorities

Dimensions are millimetres. X is table travel, Y is saddle travel and Z is
vertical. Parent stock and mating members consume the same seat, bore, phase
or path authority.

### Guide and carriage seats

The Y rail lands are at Z = 180. Rail/truck construction produces the receiving
saddle plane at Z = 224. The saddle's upper rail plane is Z = 254; the X trucks
therefore receive the table at Z = 298. The table top is Z = 338. The Z rail and
truck transform similarly produces a head mounting face at Y = 146.

The rail profile owns four longitudinal loaded grooves. Each truck's loaded
groove, return channel, cap bend and ball positions consume the same closed
raceway construction. Balls use explicit full-sphere angular bounds; no
default hemisphere is accepted as a rolling element. These are custom nominal
geometric circuits, not a reproduction of a commercial rail standard or a
claim about bearing preload and contact angle.

### Spindle insertion and retention

The spindle frame is translated by the same 50 mm datum used by its receiving
head flange. The lower outer-race shoulder is integral with the housing. Both
bearing packs and their spacers can enter from the open top. The upper outer
sleeve is removable and seated beneath the bolted cover; the upper shaft clip
fits an actual groove. The lower nose has received recessed fasteners. There
are no independently floating decorative bearing rings.

The collet's local grip interval is Z = 447–478. The tool is constructed from
that interval, its 8 mm diameter and the admitted stickout. With the shared
spindle transform applied, stickout between 34 and 58 mm leaves the installed
tool tip above the 423 mm vise top with more than 15 mm clearance. This is the
declared resting state, not a cutting engagement.

The spindle motor and the spindle shaft each provide a shoulder, keyway and
retaining groove. Their pulley keys, pulleys and clips use those actual seats.
The native belt follows the two pulley contact radii. This establishes the
modeled torque route and assembly relationship; it does not establish belt
tension, rated torque or cutting duty.

### Vise phase and jaw authority

The moving jaw's clamping-face gap is `jaw_opening`, admitted from 48 to 76 mm.
The screw uses a 2 mm lead. A jaw displacement changes the screw angle by

```text
angle_degrees = -360 * (jaw_opening - 60) / 2
```

The female nut translates with the jaw while its received flange prevents
rotation. The male screw, continuous journal, handwheel, key and shaft
retention rotate together. The relation preserves the native thread phase;
moving the jaw is not an independent presentation offset. Jaw bolts are
received and recessed below the actual clamping faces.

### Cable-path authority

All three carriers use 20 mm pin pitch. Their semicircular turn radius follows
from the same discrete pin geometry, `20 / (2 sin(pi / 16))`. Every adjacent
pin spacing is therefore the declared pitch. The link plate holes, side-level
alternation, pins, bars and continuous cable routes consume that path.

The fixed terminals are received by integral bed, saddle or column stock.
The moving terminals connect through modeled brackets to saddle, table or
head. Their tapped holes and terminal foot seats derive from the actual
terminal datums; an isolated anchor block is not treated as a connection to
the machine. The shown U routes describe the installed state. Their entire
continuous motion envelope is outside this example's qualification.

## Bounded updates and representation

Every output belongs to a named feature scope with an upper bound of 32
physical parts. Raceway circuits have their own 26-ball scopes; carrier links
have their own five-part scopes. The graph admits at most 32 affected features
and 64 affected edges. Full construction and export necessarily visit the
requested whole machine once; an edit visits its declared dependency closure.

Two edits are included in the standard runner:

| Edit | Native consequence | Presentation consequence |
| --- | --- | --- |
| Tool stickout 44 → 38 mm | Reconstructs one four-flute tool feature from the collet grip authority. | Replaces that native-derived geometry resource and instance. |
| Vise opening 60 → 72 mm | Reuses the authored member definitions; updates moving jaw, nut and phase-coupled screw/handwheel poses in three declared features. | Emits pose changes for those feature members; unrelated machine resources remain resident. |

Native display policy is 0.06 mm chord tolerance and 0.18 radians for the
general model; rolling-element scopes use 0.025 mm and 0.2 radians. These
values describe native-to-display approximation. They are neither machining
tolerances nor a promise of unlimited detail at arbitrary magnification.
Native B-reps remain the authority for geometry and STEP delivery.

The assembly path does not call `Assembly.build`, `assembly._check`, the old
`Graph.build`, an all-pairs intersection walk or a finalization gate. The
runner prohibits and counts those legacy entry points. Intrinsic native-result
validity still runs when a new `Solid` is constructed and its cost is reported.
Eliminating an exhaustive assembly pass does not eliminate the cost of
constructing helical solids, forming booleans or tessellating a detailed
native result.

## Reproduce the deliverable

From the repository root:

```bash
python -m examples.constructive.run mill --output-root build/constructive
```

This writes the native-derived scene, mesh resources, STEP assembly, declared
edits, native inspection variant and timing/provenance receipts beneath
`build/constructive/mill`. Use `--live-preview` to measure the running preview
delivery path. Optional `--no-step`, `--no-inspection` and `--no-edits` switches
omit their respective output jobs and should remain visible in any benchmark
description.

The actual Python package path, branch/revision and finite source hashes are
recorded in `measurements.json`, along with a source-unchanged-at-completion
observation. A development pilot is not the final source receipt.

The rendering job should include `hero`, `rear`, `working_envelope`,
`rail_macro`, `spindle_macro` and `chain_macro`. The main scene also has a
`service` view that removes the declared cover. In the separately constructed
`section` variant, `spindle_section` and `raceway_section` show real native
cuts through the head/spindle housing and one guide truck. The original
assembled scene is retained.

## Reading the measurements

Use the final generated delivery report for measured timings. Keep the
following separate:

1. Complete fresh native construction, including intrinsic native validity.
2. Initial native display construction and its unique resource count.
3. Local geometry or pose update and its actual visited features/resources.
4. Scene/array serialization, STEP export and native section construction.
5. Renderer startup, resident geometry update, resident frame rendering and
   complete high-quality image output.

A resident frame below one second does not mean that the complete fresh
machine, first tessellation, STEP file or high-quality image was created in
one second. These stages have separate receipts. No 100× speedup claim follows
from this example without a matched baseline performing the same work.

The finite development diagnostics for corrected interfaces are recorded
separately from construction timing. They inspect specifically named seats
and known error cases, not every part pair, and they are not an automatic
model-acceptance pass.

## Scope of the engineering claim

This program demonstrates a detailed native machine with explicit nominal
mechanical relationships, useful service visibility and bounded edits. It is
not a production-qualified CNC design. It does not establish cutting
stiffness, modal behavior, thermal accuracy, bearing preload, lubrication,
motor winding performance, electrical safety, belt tension, continuous-axis
clearance or a machine guarding system. Motor conductor loops describe
received geometry, not a validated winding schedule. Power/control and
coolant supply remain external service boundaries.

The next engineering stage would develop those requirements from the same
functional interfaces. Increasing render fidelity or component count alone
cannot supply the missing load cases, fits, materials and operating data.
