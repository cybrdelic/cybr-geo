# Construct functional detail from shared native geometry

New constructive programs give each relationship an explicit authority, create
its real geometry, and rebuild only declared dependents. Ordinary builds and
local edits do not enumerate arbitrary part pairs, fingerprint the whole model,
or invoke a finalizer. Native validity and each constructor's local admitted
domain remain part of construction.

This is an additive workflow. Existing `Assembly` and `Graph(physical=True)`
callers keep their [analytic](FINAL_ASSEMBLY.md) and
[mesh](PHYSICAL_ASSEMBLIES.md) checking contracts. A constructive model does not
silently acquire those legacy guarantees, and it need not run their global
checks. Library-development fixtures qualify a family separately from normal
model construction.

## Give each interface one construction authority

Start with a named typed specification that generates both sides. A thread
authority includes diameter, pitch, profile, phase, axial engagement and
clearance; it emits the real male, female and receiving cutter. The actual
parent consumes that cutter. A label such as "threaded port" cannot substitute
for an uncut bore. Use the same principle for fastening seats, seal glands,
antirotation keys, captured clips, fluid paths and motion guides.

`cybrgeo.detail_features` supplies `ThreadSpec`, `ThreadPair`, `ThreadFormation`,
`FasteningSpec`, `FastenedJoint`, `GlandSpec`, `RadialGland` and `SealedPiston`.
These are shared native families with explicit numeric domains and actual
receiving geometry. They do not establish preload, strength, fatigue, leakage
life or a standards fit class. The current truncated 60-degree thread profile
is an authored family, not a declaration of ISO interchangeability.

Parent stock must honor the interface. When forming a male thread in an
existing boss, remove material from the parent-owned annulus before joining
the shared thread. A valid union can otherwise fill every thread valley and
defeat its counterpart. `form_thread_on_owned_boss` performs that operation in
an explicit local frame. Similarly, a bolt's major-radius smooth grip begins
at the exact thread end plane; an overlapping construction epsilon can fill
the last valleys. Native validity alone would not catch either design error.

Keep a receiving envelope separate from the finished perforated member. Cutting
a collar with an already-bored leg can leave an unwanted plug in the leg's bore;
cutting a rail seat with the finished drilled rail can leave posts inside its
mounting holes. Generate the receiver from the owned outside envelope, then
construct its intended bores, shoulders and retention explicitly.

Construct delicate joined curves and Boolean features in their owned local
datum, then place the completed member with a rigid transform. That reduces
orientation-sensitive kernel errors, but does not by itself establish that a
Boolean retained every intended portion. A result can be one valid solid while
containing only a short fragment of the requested member. In a focused family
fixture, measure the actual native result at its declared endpoints and over
its expected span; examine the exported resource from the same result. Prefer
an owned continuous path for continuous formed wire, and establish any required
joins within the family's supported domain. Keep intrinsic native validity
active. Do not turn these development fixtures into a product-wide build gate.

## Follow the complete functional chain

An installed state includes receiving material, seats and retention. A ring
with a coincident axis is not a retained ring. A nipple under a loose cap is
not a captured cap. A decorative ferrule is not a complete hose termination.
Construct the actual groove, shoulder, receiving cavity or installed contact
profile. Reserve material, clearance and the motion interval from the same
authority before emitting the member.

For a hydraulic example, trace the route through the hollow fitting, liner,
cross-port, internal passages and receiving chambers. Construct the real bore
intersections and identify the external system boundary. For a pen, connect
the reservoir, ink and return-air routes, feed and formed nib; a piston drive
also needs its travelling nut, guide, spindle journal, retention and admitted
stroke. Product recipes belong in `examples/constructive/`, including their
specialist helper modules, rather than becoming core asset factories.

Retention must oppose the claimed force direction. A blind shoulder above an
insert cannot retain it against a downward pull by an underside screw. The
receiving material needs the corresponding threaded, captured or formed
interface. A screen capture return must join its tube; an unjoined smooth
sleeve does not retain the screen.

Installed clearance and assembly access are distinct relationships. An
integral drive lug needs an insertion opening and a closure that preserves
its operating slot. Generate the access, or state that the model describes
an installed state requiring an external forming process. Reserve the local
motion envelope of connected members together. Independent clearances can
be plausible while their combined relative travel is impossible.

Large examples need the same ownership rule at their support interfaces. Do
not position two independently authored components until they appear close.
Pass their common seat or envelope into both constructors:

| Relationship | Shared construction authority | Geometry that consumes it |
|---|---|---|
| Service cover on a lofted casting | Cover plane, stock thickness, perimeter and fastener pattern | Planar casting recess, cover and actual screw receivers |
| Prop in a pivot fork | Pin axis, eye envelope, shaft width and throat clearance | Prop eye/shaft, fork slot, pin and local mounting stock |
| Hinge under a raised lid | Actual lid underside, leaf thickness and knuckle axis | Lid receiver, hinge leaves, knuckles and pin |
| Keyframe or guide rail on a bed | Rail underside, support shoulder and mounting pattern | Bed seating pocket, rail and received mounting members |
| Damper above a string course | Course count, wire radius, positions and direction | Felt contact/grooves, damper head and guide-wire lane |

A finite development fixture can expose a mistake in one named relationship.
Its purpose is to repair the shared constructor so subsequent instances inherit
the correct relationship. It is not a reason to add a model-wide pair scan or
to claim that the entire product has been mechanically qualified.

## Use explicit dependencies and atomic publication

`cybrgeo.interface_graph.Interface` carries an authored input and optional
domain predicate. Its `Feature` declares the exact input and feature names a
pure builder reads. The graph rejects undeclared dependencies and cycles;
it does not infer engineering intent or solve arbitrary closed-loop mechanisms.
Compile an admitted mechanism relation into its constructor before publication.

`InterfaceGraph.edit` finds the affected closure, checks its feature and edge
budgets before running builders, stages outputs in dependency order, and
publishes only if every affected builder succeeds. Failed edits retain the
previous revision and values. Inputs and outputs must be immutable snapshots
or native handles treated as immutable. Builders must not mutate supplied
shapes or external state; rollback cannot undo arbitrary Python side effects.

`max_affected` and `max_edges` bound dependency discovery. They do not bound
native Boolean runtime, native memory or work hidden inside a callback.
A callback that rebuilds an entire product is still a whole-product rebuild
even when it occupies one graph node. Declare each real ownership scope and
allow genuinely broad edits to have broad, explicit dependencies.

The existing root `cybrgeo.Feature` remains `cybrgeo.mates.Feature` for measured
geometry references. Import the graph descriptor from its named module.

## Minimal native counterpart example

Install the existing optional backend with `pip install '.[solid]'`. This
example constructs a shared threaded pair and updates its real native
geometry. It demonstrates that family, not a complete retained fastening joint;
use `fastened_stack` with actual receiving members when that is the design.

```python
from cybrgeo.detail_features import ThreadSpec, threaded_pair
from cybrgeo.detail_scene import FeatureScope, NativeScene
from cybrgeo.interface_graph import Feature, Interface, InterfaceGraph
from cybrgeo.presentation import Bundle, Part


def counterparts(inputs):
    pair = threaded_pair(inputs['thread'])
    return Bundle((
        Part('male', pair.male, 'steel'),
        Part('female', pair.female, 'brass'),
    ))


graph = InterfaceGraph(
    {'thread': Interface(ThreadSpec(5., .8, 7., clearance=.07, wall=1.8))},
    {'counterparts': Feature(('thread',), counterparts)},
    max_affected=1,
    max_edges=1,
)
scene = NativeScene({
    'counterparts': FeatureScope(('coupling', 'counterparts'), max_parts=2),
})
initial_display = scene.initialize(graph)
change = graph.edit({
    'thread': ThreadSpec(5., .8, 8., clearance=.07, wall=1.8),
})
changed_display = scene.update(graph, change)
```

The graph and display layer are separate transactions. If display publication
fails, its previous display remains available while the successful native graph
edit remains committed. Retry the same native revision after choosing a supported
display policy or sufficient display budget; no native reconstruction is needed
solely to recover a failed scene delivery.

## Preserve one geometry across representations

`cybrgeo.presentation.Part` binds a completed `Solid` to an explicit material
key and proper rigid placement. It copies and freezes the placement array.
`Bundle.parts` carries a feature's parts; its optional `metrics` are descriptive
observations, never mechanical acceptance. Native handles and display payloads
must be treated as immutable. Material palettes, lights and cameras belong to
the application or example. Do not infer a part's material or function from its
name.

`NativeScene` consumes declared output features. Initial population is linear
in those outputs. Later publication uses `EditReceipt.rebuilt` and retains
unaffected scopes and native display resources. `FeatureScope.max_parts`
bounds a published feature's component count. `NativeScene.max_bytes` bounds
committed display arrays and inactive cached display arrays; it does not bound
native B-reps, kernel temporaries or staging peaks.

The native solid remains the source for normal views, inspection sections and
exports. Missing native faces must fail delivery rather than disappear from a
render. Constructor-owned round-sweep display uses the same native edge and
radius with an explicit finite-sampling policy; it is not a continuous surface
error proof. A tighter request falls back to native face tessellation. Display
refinement cannot invent missing seats, channels, transitions or wall thickness.

Use immutable native definitions and reuse their display resources. A pose
change moves an existing definition. A geometry edit changes a declared source
parameter and constructs new dependent native members. Report them separately.
An explicit full STEP/GLB export can traverse all requested parts because that
is the requested output work; it must not become a hidden acceptance gate for
ordinary local construction or scene changes.

## Detail must follow forming and function

Build the primary form, actual construction and functional interfaces before
fine surface detail. Use native formed lofts, turned profiles, continuous
helical sweeps, connected passages, relieved slots, real thickness and actual
receiving cuts where they belong. A downloaded replacement product or a texture
cannot fill geometry the constructor omitted.

Related end planes must be shared. An arbitrary overshoot epsilon can leave
tiny residual faces where paired lofts meet a straight inlet. A display failure
at that transition calls for a corrected construction or a supported display
adapter, not skipped faces. For forming offsets, distinguish a displacement
along an authored axis from a constant normal offset; claim the one actually
constructed.

Include the entire counterpart envelope in the authority. A diaphragm cap can
curve into its central pole even while the coil and surrounding annular gap
are correctly received. A tool can appear aligned while its shank ends short
of the collet or its tip enters the table. Derive cap direction, pole end,
tool engagement and free space from their shared axial intervals; do not
repair them with independent visual offsets. For furniture and instrument
mechanisms, key shoulders, hinge knuckles, bridge supports and seating faces
need the same explicit construction.

Inspect native-kernel defaults when introducing a family. For example, the
installed CadQuery `Solid.makeSphere` defaults to a hemisphere: a bearing-ball
constructor must explicitly request the full angular domain. A focused family
fixture can establish the resulting volume and topology once. This is not a
reason to append a whole-product audit to every build.

Native kernel validity remains part of each `Solid` construction. Optional
topology cleanup must not destroy valid small features or become a way to
bypass validity. Mechanical precision follows the shared dimensions, profiles,
frames and receiving operations within the family's admitted domain; it does
not follow from the density of a rendered mesh.

## Qualify constructors outside the ordinary build path

Use focused development fixtures on named interfaces and admitted boundaries:
real threaded counterparts, oversized owned bosses, grip/thread transitions,
receiving bores, installed seal profiles, guide travel and assembly access.
Negative specifications should reject before publication. Such fixtures may
inspect selected native intersections and sections to establish the family's
behavior; do not move them into builders, exporters or renderers as a new
mandatory product-wide audit.

Evidence applies to the tested family, parameters and views. Sampled motion or
optical poses do not establish continuous motion or off-axis optical quality.
Photographic appearance does not establish manufacturability. A passing graph
transaction proves its publication behavior, not the physical correctness of
every callback a user could supply.

## Report completed work at its actual boundary

Separate cold native construction, cached definition reuse, local geometry
rebuilds, pose changes, display generation, transfer, tracing, filtering and
the completed image. Record startup and export costs where included. Helper
instrumentation counts named native construction blocks, including their
wrapper/validity work; it does not count every internal kernel operation or
guarantee wall time. Lazy materialization is not a completed native result.

Attach a timing claim to the source revision, parameters, environment, scene
settings and finished operation. Keep diagnostic previews separate from
photographic render measurements. A measured local update does not establish
million-unique-part native construction, an all-feature demonstration, a
comparable 100x speedup or subsecond final-quality rendering. Those claims need
their own completed workload evidence.
