# AURIS — native wired headphones

AURIS is an original over-ear product study constructed directly with CYBR native
solids and an InterfaceGraph. The design brings compound shell and cushion
surfaces together with visible fastenings and an internally received dynamic
driver. It contains no downloaded CAD, imported product meshes, image-generated
parts, or pretend circuit board.

## Physical construction

The two warm-metal earcup shells use closed native exterior lofts, paired cavity
lofts, incorporated threaded bosses, and real rear acoustic slots. The inner
baffle receives the driver on a shared annular seat. Three screws pass through
the baffle into matching threaded basket posts; four separate screws attach the
baffle to the earcup shell. Smooth shank-entry receivers are cut ahead of the
helical engagement in both sets of posts.

Each sculpted ear cushion has a separate native foam volume, leather cover,
perimeter welt with a matching received seat, and a flexible undercut attachment
bead. Local head reliefs receive the baffle fasteners; removing the flexible
pad exposes their tool-access faces. **CushionCaptureInterface** supplies both the bead dimensions and the
baffle's narrower entry and wider capture groove. This is the installed state:
elastic deformation during bead insertion and foam loading are outside the
model's qualified scope.

A native U-yoke carries each cup on paired retained threaded pivots. Its large
profile corners have a 0.6 mm native blend. **SwivelInterface** defines the complete
axial stack: cup boss end, 0.15 mm inner thrust washer, 4 mm yoke seat, 0.6 mm
outer washer, and bolt-head seating plane. The screw grip derives from that
stack. The spring headband has terminal clevis ears, genuine capsule-shaped
6 mm adjustment slots, received yoke tongues, thrust washers, and threaded
clamps. Slots are cut from the combined band and clevis stock, so a later union
cannot refill the receiver. The cushion starts above the clevis assembly space.

The driver contains a spoked basket, corrugated annular diaphragm with an
integral former, formed dust cap, pole and back flange, annular magnet, return
plate, resin bond sleeve, and a native twelve-turn copper coil. Its 0.18 mm wire
diameter is geometry, rather than a color stripe. Two complete copper lead paths
leave through the annular clearance and pass axially below the magnet before
routing to the input terminals. Those routes are native cubic curves with
locally bounded control hulls; the geometry is not inferred from a rendered
wire.

The external electrical boundary is **two input pins per cup**. Each pin is
received in a shouldered ceramic barrel, and each barrel is received in a shell
boss with a matching planar flange seat. Nominal-contact bonded joints are
represented geometrically. There is no amplifier, connector harness or acoustic
simulation behind this boundary.

## Relationship-first authoring

The reusable product datums are typed immutable records:

| Interface | Shared counterpart geometry |
|---|---|
| ClampInterface | Native helical engagement, smooth grip receiver and screw head seat |
| SwivelInterface | Cup boss, yoke seat, two washer planes and pivot screw grip |
| DriverSeatInterface | Baffle support ledges, basket seat and diaphragm capture plane |
| CushionCaptureInterface | Flexible bead, insertion entry and undercut receiver |
| FeedthroughInterface | Shell boss, bore, ceramic barrel/flange and copper pin |
| BandInterface | Tongue clearance, thrust washers, clevis ears and adjustment-slot limits |

There are 11 graph output scopes, each bounded to at most 17 members. The
finished baseline has 82 occurrences. Two earcups share the same native feature
definitions, while their stable semantic identities and rigid poses remain
distinct.

Three authored edits demonstrate the update path:

| Edit | Rebuilt output scopes | Requested geometry instances |
|---|---:|---:|
| Five to seven vent rows | Two cup scopes | 10 |
| 24 mm to 27 mm cushion depth | Two cushion scopes | 6 |
| Zero to six degrees cup swivel | Eight positioned scopes | No new native definitions |

The swivel edit reuses existing native shapes. The ±6° input interval is an
authoring limit, not a continuous motion-clearance certificate. Headband height
slots have real geometry; the example does not expose height as a graph edit.

Neither the constructors nor graph edits call Assembly.build, an assembly
finalizer, motion scans or exhaustive pair enumeration. Native solid validity
remains intrinsic to the native solid type. The separate qualification program
checks explicitly named receiver and routing relationships during family
development; it does not run automatically during product construction.

## Display authority and speed

Most parts use native BRep face tessellation. The three circular copper sweeps
have a constructor-owned sampled representation derived from exactly the OCCT
curve and circular radius used to sweep their complete native solids. This
avoids the expensive general-purpose tessellation of a long, thin swept
surface. The display adapter reports finite sampled surface deviation,
float32 packing error, and adjacent normal steps; it does not claim a
continuous geometric error certificate. A finer policy falls back to the
native faces.

The initial pilot exposed a display bottleneck: 15.56 s of native construction
and 139.74 s of display preparation for 1.95 million triangles. That pilot is
superseded by the corrected source. Final package construction, display,
export, resident preview and studio-render timings must come from the fresh
integrated run. Do not quote the pilot as a final benchmark or describe a
resident render time as end-to-end product construction time.

## Inspection and verification

The native inspection removes half of the right shell, baffle, cushions and
selected driver solids. It retains the full copper coil, leads, yokes and left
cup for context. This is a separately constructed native section, not a shader
cut or transparent material.

The focused qualification script covers screw entry receivers, driver seating,
diaphragm capture, cushion bead and welt seats, pivot washer planes, terminal
receivers, ten named lead-routing relationships, and the terminal clevis at
both height-slot endpoints. It also exercises the two geometry edits, shape
reuse on the pose edit, stable names, invalid input rejection and the three
native-curve display policies. Its evidence records the exact observed scope.

The model is an engineering-oriented geometry study. It does not establish
frequency response, acoustic damping, impedance, magnetic field, coil power,
diaphragm excursion, comfort, bonded-joint strength, clamp-slip load, fatigue,
manufacturing tolerances, or regulatory compliance. Those need their own
explicit functional models and evidence before a production claim.

## Reproduction from the repository

```bash
python -m examples.constructive.run headphones --live-preview
python -m examples.constructive.qualification.headphones --output build/constructive/evidence/headphones_qualification.json
```

The preview requires the optional renderer described in `tools/rendering/README.md`.


## December 8 source repair after close-up review

The earlier dust cap curved toward the central pole and intruded into it by
12.986619645 mm³. The old named interface fixtures omitted that relationship.
`DriverStackInterface` now owns the former rim, cap rise and pole start. The cap
curves forward from the unchanged diaphragm rim, with a declared 1.5 mm axial
reservation. The focused `qualification.headphones_cap` fixture measures zero
common material and 1.507481343 mm minimum separation for this native family.
It also retains the old profile as a regression demonstration and rejects a
reversed cap or a pole beginning at the cap rim. This fixture is separate from
ordinary construction and is not a whole-product acceptance scan.

The native yoke crown now uses tangent cubic bends through its curved regions;
the receiver legs and tongue keep their shared interfaces. The band nut has
actual wrench flats, and the head cushion has 0.6 mm native edge returns.
These repairs do not add components or alter the declared eighty-two-member
assembly. Earlier packaged media and timings describe the previous source;
new media must be built from this repaired source before being labeled current.
