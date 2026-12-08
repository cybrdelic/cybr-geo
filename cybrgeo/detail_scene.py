"""Feature-local native display delivery with explicit scale and residency.

This is a representation store, not physical acceptance or a new authoring
registry. InterfaceGraph remains the construction authority. A changed feature
publishes a local packet; unchanged feature bundles are never enumerated again.
Native products already exist. Timings do not claim deferred native work is done.
"""
from collections import OrderedDict
from dataclasses import dataclass, field
from threading import RLock
from time import perf_counter
import math
import numpy as np


@dataclass(frozen=True)
class DetailPolicy:
    chord_mm: float = .025
    angle_radians: float = .12

    def __post_init__(self):
        if not (math.isfinite(self.chord_mm) and .0005 <= self.chord_mm <= 2):
            raise ValueError('Native display chord must be between .0005 and 2 mm')
        if not (math.isfinite(self.angle_radians) and .01 <= self.angle_radians <= .5):
            raise ValueError('Native display angle must be between .01 and .5 radians')


@dataclass(frozen=True)
class FeatureScope:
    """An explicitly authored path and its finite published-output domain.

    max_parts bounds this feature's scene publication, not native operation time.
    The path is supplied by the model; no material or functional role is inferred
    from a name. Descendants refer to their actual graph-owned output feature.
    """
    path: tuple[str, ...]
    max_parts: int
    policy: DetailPolicy = field(default_factory=DetailPolicy)

    def __post_init__(self):
        if not self.path or any(not isinstance(p,str) or not p or '/' in p for p in self.path):
            raise ValueError('An explicit nonempty hierarchy path is required')
        if not isinstance(self.max_parts,int) or not 1 <= self.max_parts <= 4096:
            raise ValueError('Feature publication requires a finite part bound')


@dataclass(frozen=True)
class NativeResource:
    identity: int
    owner: object
    policy: DetailPolicy
    vertices: np.ndarray
    triangles: np.ndarray
    native_seconds: float
    evidence: dict = field(default_factory=dict)

    @property
    def bytes(self): return self.vertices.nbytes + self.triangles.nbytes


@dataclass(frozen=True)
class Instance:
    identity: str
    resource: NativeResource
    matrix: np.ndarray
    material: str
    group: str
    role: str
    feature: str
    path: tuple[str, ...]


@dataclass(frozen=True)
class SceneDelta:
    previous_revision: int | None
    revision: int
    visited_features: tuple[str, ...]
    removed_instances: tuple[str, ...]
    upserted_instances: tuple[Instance, ...]
    new_resources: tuple[NativeResource, ...]
    native_display_seconds: float
    elapsed_seconds: float
    resident_bytes: int
    cache_bytes: int
    geometry_reuses: int

    def receipt(self):
        return {
            'previous_revision':self.previous_revision,'revision':self.revision,
            'visited_features':list(self.visited_features),
            'removed_instances':list(self.removed_instances),
            'upserted_instances':len(self.upserted_instances),
            'new_native_display_resources':len(self.new_resources),
            'new_triangles':sum(len(r.triangles) for r in self.new_resources),
            'native_display_seconds':self.native_display_seconds,
            'display_methods':{method:sum(r.evidence.get('method')==method for r in self.new_resources)
                               for method in sorted({r.evidence.get('method','native_brep') for r in self.new_resources})},
            'completed_delta_seconds':self.elapsed_seconds,
            'resident_bytes':self.resident_bytes,'cache_bytes':self.cache_bytes,
            'geometry_reuses':self.geometry_reuses,
            'scope':'Changed graph output features only; no whole-model export or physical audit',
            'native_construction_included':False,
        }


class ResidencyExceeded(ValueError): pass


def native_arrays(solid, policy):
    """Display the actual BRep. This does not invent additional design detail."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepLib import BRepLib_ToolTriangulatedShape
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopAbs import TopAbs_REVERSED
    BRepMesh_IncrementalMesh(solid.shape.wrapped,policy.chord_mm,False,policy.angle_radians,False)
    vertices=[];triangles=[]
    for face in solid.shape.Faces():
        location=TopLoc_Location()
        poly=BRep_Tool.Triangulation_s(face.wrapped,location)
        if poly is None:
            raise ValueError('Native solid face has no display triangulation')
        BRepLib_ToolTriangulatedShape.ComputeNormals_s(face.wrapped,poly)
        transform=location.Transformation();offset=len(vertices)
        reversed=face.wrapped.Orientation()==TopAbs_REVERSED
        sign=-1. if reversed else 1.
        for j in range(1,poly.NbNodes()+1):
            p=poly.Node(j).Transformed(transform);n=poly.Normal(j).Transformed(transform)
            vertices.append((p.X(),p.Y(),p.Z(),sign*n.X(),sign*n.Y(),sign*n.Z()))
        for j in range(1,poly.NbTriangles()+1):
            a,b,c=poly.Triangle(j).Get()
            triangles.append((offset+a-1,offset+(c if reversed else b)-1,offset+(b if reversed else c)-1))
    v=np.asarray(vertices,dtype=np.float32);t=np.asarray(triangles,dtype=np.uint32)
    if v.ndim!=2 or v.shape[1]!=6 or not len(t):
        raise ValueError('Native product did not produce a volumetric display')
    v.flags.writeable=False;t.flags.writeable=False
    return v,t


def representation_arrays(part, policy):
    """Use a constructor-owned curve display only within its observed policy.

    This finite-sampling comparison is a representation choice, never physical
    acceptance or a continuous error certificate. The complete native solid is
    retained in either case. Tighter requests use native face tessellation.
    """
    candidate=part.display
    fallback_reason='No constructor-owned native-curve display'
    if candidate is not None:
        evidence=dict(candidate.get('evidence',{}))
        if (evidence.get('native_brep_replaced') is False and
            evidence.get('authority')=='same OCCT spline edge and circular radius used for native pipe sweep' and
            evidence.get('continuous_surface_error_bound_claim') is False):
            points=np.asarray(candidate['vertices'],dtype=np.float64)
            normals=np.asarray(candidate['normals'],dtype=np.float64)
            triangles=np.asarray(candidate['triangles'],dtype=np.uint32)
            if (points.ndim!=2 or points.shape[1]!=3 or normals.shape!=points.shape or
                triangles.ndim!=2 or triangles.shape[1]!=3 or not triangles.size or
                not np.isfinite(points).all() or not np.isfinite(normals).all() or
                int(triangles.max())>=len(points)):
                raise ValueError('Constructor-owned display contains invalid arrays')
            packed=np.asarray(np.column_stack((points,normals)),dtype=np.float32)
            packing=float(np.linalg.norm(packed[:,:3].astype(np.float64)-points,axis=1).max())
            stations=int(evidence['stations']);sides=int(evidence['ring_sides'])
            ring=normals[:stations*sides].reshape(stations,sides,3)
            circum=np.sum(ring*np.roll(ring,-1,axis=1),axis=2)
            axial=np.sum(ring[:-1]*ring[1:],axis=2)
            angular=max(float(np.arccos(np.clip(circum,-1.,1.)).max()),
                        float(np.arccos(np.clip(axial,-1.,1.)).max()))
            observed=float(evidence['sampled_corresponding_surface_error_max_mm'])+packing
            if observed<=policy.chord_mm and angular<=policy.angle_radians:
                packed.flags.writeable=False;triangles.flags.writeable=False
                return packed,triangles,dict(evidence,method='same_native_curve_sampled_display',
                    requested_chord_mm=policy.chord_mm,requested_angle_radians=policy.angle_radians,
                    packing_error_max_mm=packing,observed_surface_plus_packing_mm=observed,
                    adjacent_smooth_normal_step_max_radians=angular,
                    acceptance_scope='Display policy from finite samples; not continuous geometric certification')
            fallback_reason='Requested display policy is finer than supplied native-curve sampling'
        else:fallback_reason='Native-curve authority or finite-sampling declaration missing'
    vertices,triangles=native_arrays(part.solid,policy)
    return vertices,triangles,{'method':'native_brep_face_tessellation',
        'requested_chord_mm':policy.chord_mm,'requested_angle_radians':policy.angle_radians,
        'native_brep_replaced':False,'fallback_reason':fallback_reason}


class NativeScene:
    """A bounded resident display view over actual graph output features.

    Initial population is explicitly linear output work. Subsequent updates
    consume EditReceipt.rebuilt, visit those outputs and retain other scopes.
    The memory cap bounds committed display arrays plus inactive cached arrays.
    Kernel-internal temporary allocations and native BReps are separate costs.
    A failed stage leaves the prior scene revision and resources published.
    """
    def __init__(self, scopes, *, max_bytes=256*1024*1024):
        self.scopes=dict(scopes)
        if any(type(s) is not FeatureScope for s in self.scopes.values()):
            raise TypeError('Every output requires an explicit FeatureScope')
        if len({s.path for s in self.scopes.values()})!=len(self.scopes):
            raise ValueError('Feature hierarchy paths must be unique')
        if not isinstance(max_bytes,int) or max_bytes<1024:
            raise ValueError('Explicit display residency budget required')
        self.max_bytes=max_bytes;self.revision=None
        self._features={};self._resources=OrderedDict();self._references={};self._inactive=OrderedDict()
        self._cache_bytes=0;self._resident_bytes=0;self._next_id=1
        self._lock=RLock()

    def initialize(self, graph):
        with self._lock:
            if self.revision is not None:raise ValueError('Scene already initialized')
            revision,values=graph.snapshot(tuple(self.scopes))
            return self._apply(revision,values)

    def update(self, graph, edit_receipt):
        with self._lock:
            if self.revision is None:raise ValueError('Initialize the scene first')
            if edit_receipt.revision!=self.revision+1:
                if edit_receipt.revision==self.revision and not edit_receipt.rebuilt:
                    return self._apply(self.revision,{})
                raise ValueError('Scene requires the next committed graph revision')
            changed=tuple(k for k in edit_receipt.rebuilt if k in self.scopes)
            revision,values=graph.snapshot(changed)
            if revision!=edit_receipt.revision:raise ValueError('Graph advanced before display snapshot')
            return self._apply(revision,values)

    def refine(self, graph, feature, policy):
        """Explicitly refine one feature's representation, preserving its design."""
        if type(policy) is not DetailPolicy:raise TypeError('DetailPolicy required')
        with self._lock:
            revision,values=graph.snapshot((feature,))
            if revision!=self.revision:raise ValueError('Scene and geometry revisions differ')
            old=self.scopes[feature]
            self.scopes[feature]=FeatureScope(old.path,old.max_parts,policy)
            try:return self._apply(revision,values)
            except BaseException:
                self.scopes[feature]=old
                raise

    def _apply(self, revision, values):
        started=perf_counter();staged={};new={};uses={};native_seconds=0.;reuses=0
        next_id=self._next_id
        for feature,bundle in values.items():
            scope=self.scopes[feature];parts=bundle.parts
            if len(parts)>scope.max_parts:
                raise ValueError('Feature output exceeds its declared part bound: '+feature)
            local={}
            for part in parts:
                identity=feature+'/'+part.name
                if identity in local:raise ValueError('Duplicate component identity within feature')
                key=(id(part.solid),scope.policy)
                resource=new.get(key) or self._resources.get(key)
                if resource is None:
                    tick=perf_counter();v,t,evidence=representation_arrays(part,scope.policy);duration=perf_counter()-tick
                    native_seconds+=duration
                    resource=NativeResource(next_id,part.solid,scope.policy,v,t,duration,evidence)
                    next_id+=1;new[key]=resource
                    if resource.bytes>self.max_bytes:
                        raise ResidencyExceeded('Single display resource exceeds residency budget')
                else:reuses+=1
                local[identity]=Instance(identity,resource,part.matrix,part.material,part.group,part.role,feature,scope.path)
                uses[key]=uses.get(key,0)+1
            staged[feature]=local
        # Incremental reference accounting visits only replaced scopes.
        changes=dict(uses);removed=[]
        for feature,local in staged.items():
            old=self._features.get(feature,{})
            removed.extend(name for name in old if name not in local)
            for item in old.values():
                key=(id(item.resource.owner),item.resource.policy)
                changes[key]=changes.get(key,0)-1
        resident_bytes=self._resident_bytes
        for key,delta in changes.items():
            prior=self._references.get(key,0);after=prior+delta
            resource=new.get(key) or self._resources[key]
            if after<0:raise RuntimeError('Negative display reference count')
            if prior==0 and after>0:resident_bytes+=resource.bytes
            elif prior>0 and after==0:resident_bytes-=resource.bytes
        if resident_bytes>self.max_bytes:
            raise ResidencyExceeded('Requested active feature displays exceed residency budget')
        prior_revision=self.revision
        # Everything below is publication of the staged local packet.
        for key,resource in new.items():
            self._resources[key]=resource;self._cache_bytes+=resource.bytes
        for key,delta in changes.items():
            self._references[key]=self._references.get(key,0)+delta
            self._resources.move_to_end(key)
            if self._references[key]==0:self._inactive[key]=None
            else:self._inactive.pop(key,None)
        self._features.update(staged)
        self._next_id=next_id;self._resident_bytes=resident_bytes;self.revision=revision
        while self._cache_bytes>self.max_bytes:
            key,_=self._inactive.popitem(last=False)
            self._cache_bytes-=self._resources.pop(key).bytes
            self._references.pop(key,None)
        return SceneDelta(prior_revision,revision,tuple(staged),tuple(removed),
                          tuple(p for local in staged.values() for p in local.values()),
                          tuple(new.values()),native_seconds,perf_counter()-started,
                          self._resident_bytes,self._cache_bytes,reuses)

    def requested_instances(self, path=()):
        """Explicit output traversal for a requested subtree; never edit admission."""
        path=tuple(path)
        with self._lock:
            return tuple(item for name,items in self._features.items()
                         if self.scopes[name].path[:len(path)]==path for item in items.values())

    def hierarchy(self):
        """Serialize explicit ownership paths for inspection, not correctness proof."""
        with self._lock:
            return [{'feature':name,'path':list(self.scopes[name].path),
                     'instances':list(items),'policy':{
                         'chord_mm':self.scopes[name].policy.chord_mm,
                         'angle_radians':self.scopes[name].policy.angle_radians}}
                    for name,items in self._features.items()]
