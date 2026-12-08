# Shared resident native displays

`ResidentDelivery` converts each distinct native display resource/material pair
once. Instances retain their own rigid transforms. A local geometry change uploads
a fresh immutable definition and rebinds only the named instances; restoring an
earlier definition reuses its geometry and acceleration data.

The `instance_group` protocol reads `CYBRREB1` packets containing zero through
32 new definitions followed by explicit instance/geometry/transform records.
There may be at most 32 changed geometry bindings and 65,536 explicit pose records.
All IDs, matrices, payload limits and native display arrays are admitted before
the logical scene transaction publishes. A rejected request reports its unchanged
scene revision and leaves the resident process available for a corrected request.
The existing `geometry_group` command retains its deliberate shared-definition
mutation semantics; the constructive delivery adapter does not use it.

Each instance tracks its index in the definition's reverse-membership list.
Rebinding removes that membership by swapping the last entry, avoiding a scan
or copy of the potentially large sibling set. Local updates refit only the named
instance bounds and their ancestor paths. Initial conversion and loading still
visit every requested instance, as required to deliver the initial scene.

Mesh positions, supplied normals and material IDs are carried unchanged.
Shot-specific presentation transforms remain composed with native instance
transforms when a pose changes. Materials are restricted to the initial palette.
Membership changes require a new initial scene delivery.

The default retained native-display payload budget is 512 MiB and can be set via
`max_cached_bytes`. Reaching it rejects an uncached variant before publication.
It is a payload bound, not a bound on native CAD storage, acceleration memory,
presentation-floor storage, temporary staging memory or wall time. Inactive
definitions remain cached within that bound for later reuse.

## Explicit development fixture

Build the optional renderer first. On hosts with only a versioned Embree runtime,
pass its actual library path through `EMBREE_LIBRARY`:

```bash
make -C tools/rendering/preview build EMBREE_LIBRARY=/lib/x86_64-linux-gnu/libembree4.so.4
python -m tools.rendering.preview.qualify_shared_delivery
```

The fixture consumes actual previously exported headphone washer arrays. It
creates a synthetic repeated-display workload with two materials; it does not
claim those repetitions are unique CAD designs or a new product. The previous
adapter source at `ec9e66e` and the current adapter run against the same current
Embree executable, isolating the delivery choice from changes in transport.

The observations cover one-instance isolation, position/normal/material
preservation, presentation-transform composition, zero-upload restoration,
rendered restoration, reversed membership maintenance, invalid mixed-transaction
rollback, continued resident operation and the retained-payload bound. Size,
resource and timing records are written under `build/constructive/shared_delivery`.
No fixture is called by ordinary model construction or rendering.

## Recorded scaling observation

The [raw observation](../../../docs/CONSTRUCTIVE_SHARED_DELIVERY.json) retains
the old/new adapter comparison, source hashes, resource counts, memory readings,
packet receipts and named isolation checks. These are single local observations
made during concurrent model authoring, not controlled repeated timing trials.

| Display instances | Previous display definitions | Shared definitions | Previous process-ready time | Shared process-ready time | Previous renderer RSS | Shared renderer RSS |
|---|---:|---:|---:|---:|---:|---:|
| 128 | 128 | 2 | 130.17 ms | 6.59 ms | 33.96 MB | 5.59 MB |
| 512 | 512 | 2 | 488.84 ms | 8.91 ms | 119.90 MB | 5.78 MB |
| 2,048 | 2,048 | 2 | 2,263.92 ms | 9.48 ms | 463.70 MB | 7.05 MB |

At 2,048 placements, restoring one edited instance required an 80-byte binding
packet, zero new geometry uploads and zero geometry acceleration rebuilds.
The initial unique triangle payload fell from 1,720,320 to 1,680 triangles,
with identical original positions, normals and material assignments. The two
definitions reflect two material variants of one native washer display. These
measurements concern display sharing and resident loading; they are not CAD
construction times or evidence of millions of distinct native part designs.
