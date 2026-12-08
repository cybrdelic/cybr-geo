# CALDER — formed gooseneck kettle

CALDER is an original, unpressurized pour-over vessel made entirely with CYBR
native feature constructors. Its distinguishing capability is a continuous
thin vessel and tapered hollow outlet built from shared profile and receiving
geometry, accompanied by real retained hardware. It is a new product domain,
not a reskin of the pen, brake, engine or megastructure studies.

The model contains **28 named native solid occurrences**. They are not a claim
of 28 distinct topology families, million-component construction, thermal safety,
manufacturing qualification or subsecond photographic rendering. Native
construction, display and final rendering are measured separately by the root
runner. A renderer must use these actual native products.

## Source and supported domain

`examples/constructive/features/kettle_features.py` implements the reusable families. Product
composition and explicit dependency declarations are in `examples/constructive/kettle.py`.

| Authority | Default and admitted range | Constructive consequences |
|---|---|---|
| `VesselEnvelope` | Belly radius 76 mm, admitted 73–79 mm; height 121 mm, admitted 119–123 mm | Exterior meridian, mouth/lid datum, inlet station, handle stations and weldment stock |
| Radial wall input |0.9 mm, admitted 0.75–1.2 mm| Interior meridian translates all exterior stations radially; independent bottom clipping raises the planar floor |
| `OutletSpec` | Inlet bore radius 8.2 mm, admitted 7.8–9.0 mm; exit 3.6 mm, admitted 3.3–4.0 mm | Actual body receiver, inlet tube, joining collar socket, perforated plate radius and hollow delivery loft |
| Outlet wall |0.7 mm, admitted 0.6–0.9 mm| Paired circles on one native centerline |
| Screen pattern | Hole radius 0.64 mm, pitch 2.05 mm | Native extrusion inner wires within a reserved solid rim; hole/pitch domain preserves ligament |
| `HandleSpec` |16 mm wood width,1 mm spacers,4.2 mm ears,1.2 mm counterbores | Both receiving ears, wood bore, flanged bushing, relieved spacers, washer seat and threaded fastener stack |
| `LidPose` |0–38 mm vertical lift| Rigid placement of completed lid/knob definitions; no native reconstruction |

All dimensions are millimetres. Numeric admission bounds this small family’s
profile counts, dimensions, hole grid and published members. They do not place
a hard bound on kernel execution time or temporary native memory.

The vessel wall is a **radial meridian offset**, not a claimed constant normal
thickness shell. The same meridian interpolation data are translated in radius;
the bottom is clipped separately so changing its elevation does not alter the
inner side interpolation. The outlet uses paired circular profiles on a common
native spline, again without claiming a constant normal offset everywhere.

## Actual geometry and functional chains

### Formed vessel, rolled mouth and base

One native vessel solid includes the revolved curved wall, rolled hollow lip and
two positively fused clevis weldments. Each bridge extends into the exterior
blank before the common interior cavity is removed. This provides connected
native stock and removes unwanted projections inside the vessel. The outlet
receiver is cut fully through the vessel using its shared inlet radius.

The rolled mouth has a 1.25 mm outer minor radius and 0.35 mm internal roll void. It
provides the gravity-seat datum and a known clear radius for the lid skirt. A
turned underside standing ring, conductive interlayer and closing disc provide
actual base geometry and contact faces. No bonding-process or heat-transfer
claim follows from that geometric stack.

### Hollow gooseneck and captured screen

The outlet starts inside the vessel, passes through the shared receiving
aperture and rises through a controlled gooseneck before ending at a thin open
pouring lip. Thirteen paired native circular profiles follow the same curved
centerline. The straight inlet and loft join at the exact same end plane.

The joining collar receives that inlet’s real outside diameter and takes its
concave saddle from the exact vessel exterior. The model does not leave an
uncut body wall inside the route. A genuinely perforated inlet plate is formed
with hole wires in its native extrusion. Its outer rim sits against the tube
end and a returned lip; that return is natively fused into the inlet tube, so
the screen cannot simply slide out of a loose sleeve. The receiving opening
remains larger than the extent of the screen holes.

The atmospheric outlet and externally supplied water are the system boundary.
Pouring behavior, hydraulic losses, weld leakage and forming strain remain
unqualified.

### Bushed and bolted walnut grip

The curved grip is a native closed spline profile with 1.6 mm native edge rounding
on its long side curves. Its two receiving bores use the same mount stations
as the welded clevises. Flanged bronze bushings sit in those holes; matching
recesses in the two ceramic spacers capture each bushing flange. The spacer
thickness creates a real geometric gap between the wood and each metal ear.
This is not a measured thermal-insulation claim.

Each joint has an actual threaded bolt, shared-phase receiving hex nut and two
washers. Head and nut counterbores are constructed from the same washer-seat
planes. The smooth bolt grip begins at the exact thread-end plane, preserving
thread valleys. External head/nut faces provide tool approach from either side.
The constructed geometry does not qualify torque, preload, fatigue, wood
movement or carrying load.

### Seated vented lid and retained knob

The lid has a real annular gravity seat, a 4.65 mm fitted skirt with 0.35 mm radial
clearance and a separate offset steam vent. It has no pressure seal or latch.
The lid and the knob remain one rigid lift-off group.

An underside screw clamps a washer, lid and bronze knob foot into an internally
threaded insert. The insert also has a real 8 mm external helical thread, and the
walnut knob receives the matching native thread cutter. This outer thread
provides axial retention of the insert. A smooth blind sleeve would not retain
the downward clamping load and is deliberately absent. The crown is integral
wood; there is no floating decorative cap.

The thread families are geometric truncated 60-degree profiles, not an ISO fit
class or a qualified fastening specification.

## Local graph and meaningful edits

The existing `InterfaceGraph` is the construction runtime. It declares at most
four affected feature nodes and ten dependency edges; it is not an alternative
registry. Every feature has a finite actual publication scope.

| Feature output | Parts | Requested native display chord |
|---|---:|---:|
| Vessel and base |4|0.080 mm|
| Outlet, joining collar and screen |3|0.045 mm|
| Grip and fastening hardware |15|0.035 mm|
| Lid and retained knob |6|0.045 mm|

The example supplies three edits:

1. Radial vessel wall 0.90→1.10 mm rebuilds the actual vessel-family geometry.
2. Inlet bore radius 8.20→8.80 mm rebuilds the tube, screen/capture dimensions,
   collar socket and actual body receiving aperture together. Seven member
   records are in that admitted edit scope.
3. Lid lift 0→28 mm moves the six existing immutable native definitions. It is a
   pose edit and is not reported as a geometry-build speed benchmark.

All edits preserve the 28 named component identities required by the resident
renderer adapter. Native definition objects, display resources and occurrences
are reported separately by the runner.

## Views of the same object

The example supplies `hero`, `underside`, `outlet_detail` and
`lid_handle_detail` cameras. `make_inspection(kind='section', base=example)`
cuts the actual native vessel, spout/collar and lid/knob products. The fixed
Y=0.035 mm plane removes the viewer-facing half, with a small declared offset to
avoid coincident midplane seams. The inlet screen and hardware remain visible.
The inspection adds `knob_section` to reveal the lid screw and dual-thread
insert directly. These are source-solid section products, not render-only
replacement meshes or a downloaded model.

## Focused development qualification

Run `python -m examples.constructive.qualification.kettle` to reproduce the constructor-development
fixtures. Their evidence is written to `build/constructive/evidence/kettle_qualification.json`.
The fixtures are separate from ordinary builders, edits, exporters and previews.

They exercise five rejected inputs plus five named local relationships:

- A small probe through the actual inlet finds no vessel, collar, tube or screen
  web obstructing that route.
- The screen has no nominal overlap with the tube. A 0.3 mm movement in either
  axial direction meets actual material of its tube/capture return.
- One complete handle joint verifies the bolt’s actual receiving clevis, its
  shared threaded nut and the wood’s receiving bushing bore.
- The knob insert fits its actual wood receiver and inner screw. A 0.2 mm
  unrotated downward pull meets the real outer thread material. This one
  displacement demonstrates a blocked straight pull path; it is not an exact
  first-contact search or a continuous collision-range certificate.
- The installed lid has clear native skirt geometry and an unobstructed
  offset steam vent.

These are constructor-specific development fixtures, not an exhaustive
finished-assembly audit. The ordinary model contains no all-pairs enumeration,
assembly finalizer, global fingerprint or mandatory release scan. Native kernel
validity remains enabled for every completed CYBR solid.

## Development corrections retained as evidence

A full-perimeter grip fillet failed in OCCT; the published family applies the
fixed 1.6 mm fillet only to the long native spline edges. This is an explicit
supported formation choice, without a runtime retry loop.

An initial 0.01 mm overshoot of the straight inner pipe created tiny planar
slivers that had no native triangulation despite a valid solid. The published
constructor removes the overshoot and joins at the exact shared plane. It does
not skip faces or replace the display source.

The initial smooth knob insert was replaced by the real dual-thread insert
after checking the load direction. The initial separate screen-return sleeve
was fused into the native spout. Both corrections change actual geometry.

For the knob fixture, larger trial displacements returned empty OCCT Boolean
intersections. Evidence therefore uses only the observed 0.2 mm blocked straight
pull and makes no displacement-range claim. This is not a general continuous
motion or load qualification.
