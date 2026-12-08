# PLUVIA — an original, fully open engineered umbrella

PLUVIA is native CYBR GEO construction of a roughly one metre, eight-gore umbrella. Its formed canopy, curved ribs, clevis-ended stretchers, retained pivots, captured runner, spring latch, threaded finial and sculpted hook are generated from source. No product geometry, replacement display mesh or image generation supplies the object.

The example adds curved thin material and a deployable structure to the existing product families. Its supported state is the **fully open manufactured geometry**. The source does not claim to simulate cloth, fold the canopy, predict spring forces or establish wind resistance.

## Geometry and the functional chain

An immutable `UmbrellaSpec` owns a native spline rib, its root pivot and its stretcher joint at a specified station along that same curve. The runner pivot radius and a 266 mm stretcher centre distance determine runner height through the shared closure equation. The rib eye, stretcher fork, runner clevis and their transverse bores all consume those centres. Their pins are installed rivets with real heads outside the receiving cheeks.

The outer stretcher fork receives both the 3 mm eye and the actual 4 mm diameter curved rib. Its extra cavity is cut by a radius-expanded copy of the native rib curve. Merely assigning a sufficient eye gap would have missed the thicker round rib that passes through that eye. The crown similarly owns receiving channels for the real rib curve.

The runner has a sliding bore around the shaft and a lower receiving pocket. A formed spring leaf passes through an actual shaft window and places its ledge against the pocket roof at the height solved from the linkage. Its root pin passes through the leaf and both shaft walls. This is the installed open latch, not an elastic-motion demonstration. The native inspection section removes material from the actual shaft and runner to show this relationship.

### Supported canopy and real thickness

Each gore starts from a native spline face formed through shared radial and angular stations. Its radial edges are driven by the actual rib's upper support locus. Interior fullness and edge scallop are declared geometric formation parameters. The forming face is approximated with a 0.005 mm native fitting tolerance; this is not a stress-equilibrium or constant-normal-offset claim.

The solid gore is a **0.32 mm vertical extrusion** of that face. Its outer three percent uses a trim of the same surface for an additional 0.65 mm hem reinforcement. This formation strategy deliberately reports vertical thickness; it does not rename that displacement as constant normal thickness on a sloping surface.

A raised seam seal is made from narrow trims of the two actual adjacent gore surfaces. Both strips are extruded by the selected seal thickness and joined at the common boundary. The seal ends clear of the crown and tip clamps. It is native geometry with actual supporting contact, while its adhesive process and strength remain outside the qualified scope. The woven material appearance is a finite shader microtexture; those visual fibres are not counted as native subcomponents.

### Crown and tip capture

The canopy has both central and outer attachment geometry. The crown and threaded finial capture its inner boundary. Their receiving surfaces are formed from the **actual native gore surfaces**: upward prisms remove cloth-side material from the lower crown seat, and downward prisms from the translated top surfaces form the upper finial seat. A flat nominal clamp plane would have intersected the immediately rising cloth surface; this shared forming geometry resolves that issue constructively. Inside the canopy opening, the actual crown and its thickness-displaced counterpart also form the finial receiver so extra support stock cannot fill the mating interval. That inner receiver includes a local metal stop; the model claims contact without interpenetration, not uniform air clearance or calibrated clamp preload.

At each rib end, a sleeve receives the actual curved rib with a nominal 0.08 mm geometric bond layer. The sleeve and bond are also trimmed against the underside of the two actual adjacent gores. A cylindrical ferrule is therefore not allowed to protrude through the cloth.

A small vertical retaining screw follows the actual vertical cloth thickness. Both adjacent top surfaces and the actual reinforced gore solids form the underside of its retaining button, including the hem step reached by the button's outer edge. The actual gore has a received stud opening; the ferrule and real rib stock consume the same native helical receiving tool. Thread axis, phase, pitch and engagement come from the shared `ThreadPair` authority. The finite bond is present as native geometry, but no adhesive strength has been inferred from its presence.

### Shaft, handle and assembly access

The hollow shaft carries real receiving openings, a crown shoulder, a ferrule capture collar and helical end interfaces. The upper finial has the corresponding receiver in its actual stock. The lofted walnut hook has the corresponding lower shaft receiver, an entry relief and a neck ferrule captured between its top face and the shaft collar. The handle is attached through those native interfaces rather than positioned under a decorative collar.

An assembly sequence consistent with the installed state is:

1. Pass the runner over the shaft before adding the crown and handle. Install the spring leaf through the open shaft end, align its root bore and insert the transverse pin before forming its opposite retention head.
2. Seat the crown on the shaft shoulder. Place the rib roots between the crown clevises and install their pivot blanks through the common receiving bores.
3. Place each stretcher between its runner clevis and around its rib joint. Insert the headed pivot blanks, then form their opposite heads. The model represents those installed heads; it does not claim that a finished double-headed rivet can be pushed through its smaller bore.
4. Fit the conforming rib-end sleeves with their geometric bond layer. Place the formed gores over the shared rib supports, capture the inner boundary with the threaded finial, and install the tip retaining buttons through the received fabric openings. Apply the radial seals within their reserved region.
5. Install the hook and its ferrule over the common shaft thread. The shaft collar and handle seat capture the ferrule.

Rivet forming, canopy forming and adhesive curing are explicit manufacturing operations. The installed geometry does not provide process forces or tooling qualification.

## Counts, reuse and bounded edits

The model contains **88 component occurrences and 17 native definitions** in the current family. Eight radial placements legitimately reuse the same gore, rib, stretcher, tip and pivot definitions. Alternating fabric material roles do not make those geometries unique. Native definition count, occurrence count and display triangle count must remain separate.

Every declared `FeatureScope` has at most three parts. The two requested edit demonstrations fit the existing 32-instance resident geometry-packet limit:

| Edit | Real geometry affected | Occurrences |
|---|---|---:|
| Raised radial seal thickness, 0.50 to 0.70 mm | Joined native trims extruded from both supporting gore faces | 8 |
| Hook grip radius, 14 to 16 mm | Sculpted hook loft, actual threaded receiver and matching ferrule stock | 2 |

Both edits retain stable instance identities and membership. They are native geometry edits, not a camera move or material change.

Gore fullness remains an actual graph input. A 4 to 6 mm fullness revision correctly changes the eight gores, eight seals, crown pair and eight three-member tip clamps: **42 occurrences**. Its contact consumers must update because they use the actual canopy faces. This larger revision exceeds the current 32-instance local geometry packet and requires a new initial scene delivery. The constructor does not conceal those dependencies or claim that only the fabric changes.

## Development evidence and limits

`qualification/umbrella.py` contains focused development fixtures for named tip, crown and seam counterparts and actual native sections. A separate named linkage fixture covers the rib/stretcher, runner/shaft, latch and their receiving pins. These fixtures are never called by the builder, scene delivery or renderer. They do not enumerate arbitrary pairs across an assembly or impose a mandatory finalization step.

The fixtures count volume only from actual common **solids**. CadQuery's generic mass method returns area or length for a face-only or edge-only result, so an exact contact must not be mislabeled as penetrating volume. Native contact distance and contact-face area are recorded separately where useful.

Invalid dimensions are rejected before native publication. Native `Solid` validity remains intrinsic to construction. The final integrated source and renderer measurements are the timing authority; pilot timings during concurrent development are not a finished performance claim.

The example establishes an explicit open geometry family with real receiving detail. It does not establish folding motion, membrane mechanics, spring actuation force, fatigue, bond strength, weather sealing, load capacity, preload or production readiness. The exact requested scale and render timings must be reported from completed operations rather than extrapolated from occurrence reuse or cache hits.

## Reproduction from the repository

```bash
python -m examples.constructive.run umbrella --live-preview
python -m examples.constructive.qualification.umbrella
python -m examples.constructive.qualification.umbrella_linkage
```

The preview requires the optional renderer described in `tools/rendering/README.md`.


## December 8 tip fastener repair

The threaded canopy button now includes an accessible native slotted drive:
6.2 mm long, 0.9 mm wide and 1.0 mm deep. Its floor remains 2.0 mm above the
shared thread origin, preserving the canopy-facing receiver and threaded stem.
The local native fixture constructs the actual tip family, requires one solid
per ferrule, bond and button, and verifies that a sample within the authored
slot is empty. It is not a new assembly audit. The source repair changes no
component counts. Earlier render and timing receipts remain historical.
