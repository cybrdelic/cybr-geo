"""Constructive thread, fastening and radial-seal families for CYBR GEO.

The common dimensional records generate both inserted and receiving geometry.
They are deliberately small native construction families, not generic claims of
assembly, load, fatigue, pressure or manufacturing-process qualification. Native
kernel validity is retained. No constructor performs an assembly pair scan or a
retrospective Boolean-overlap acceptance pass.

All dimensions are millimetres. Native thread partners share axis +Z and phase.
The thread profile is a truncated 60-degree geometric family, not an ISO fit
class. Caching retains completed immutable-operation native definitions.
"""
from __future__ import annotations

from dataclasses import dataclass, asdict
from functools import lru_cache
from math import ceil, cos, sin, pi, sqrt, isfinite
from time import perf_counter
from types import MappingProxyType

from .solid import Solid, _cq


_TOTAL_NATIVE_BLOCKS = 0
_TOTAL_NATIVE_SECONDS = 0.


def native_work_snapshot():
    """Cumulative executed timed native-construction blocks in this process.

    Cache hits do not increment these counters. A block can include its named
    kernel operation and the associated native validity/wrapper work; this is
    not a count of every internal OpenCascade function call.
    """
    return {'executed_native_blocks':_TOTAL_NATIVE_BLOCKS,
            'executed_native_seconds':_TOTAL_NATIVE_SECONDS}


@dataclass(frozen=True)
class NativeOperation:
    name: str
    seconds: float


class _Work:
    """Measured native-call accounting with an explicit operation-count cap.

    The count cap is not a wall-time guarantee. Each family's numeric domain
    separately caps turns, profiles and dimensions before its native work starts.
    """
    def __init__(self, cap=32):
        self.cap = cap
        self.operations = []

    def call(self, name, fn):
        global _TOTAL_NATIVE_BLOCKS, _TOTAL_NATIVE_SECONDS
        if len(self.operations) >= self.cap:
            raise ValueError('Constructive native-operation budget exceeded')
        t = perf_counter()
        try:
            return fn()
        finally:
            dt=perf_counter()-t
            self.operations.append(NativeOperation(name,dt))
            _TOTAL_NATIVE_BLOCKS+=1
            _TOTAL_NATIVE_SECONDS+=dt

    def evidence(self):
        return {'native_operation_count':len(self.operations),
                'native_operation_cap':self.cap,
                'native_operation_seconds':sum(x.seconds for x in self.operations),
                'native_operations':[asdict(x) for x in self.operations],
                'count_scope':'Executed named native construction blocks, not all internal kernel calls',
                'latency_bound_claimed':False,
                'runtime_pair_audit_performed':False}


def _finite_positive(*values):
    if any(type(x) not in (int,float) or not isfinite(x) or x <= 0 for x in values):
        raise ValueError('Finite positive dimensions required')


def _cylinder(radius, height, z=0.):
    return _cq().Solid.makeCylinder(float(radius), float(height), (0,0,float(z)))


def _annulus(outer, inner, height, z=0.):
    cq = _cq()
    outer_wire = cq.Wire.makeCircle(outer, (0,0,z), (0,0,1))
    inner_wire = cq.Wire.makeCircle(inner, (0,0,z), (0,0,1))
    return cq.Solid.extrudeLinear(outer_wire,[inner_wire],(0,0,height))


@lru_cache(maxsize=128)
def washer(outer, inner, height):
    """Native planar annulus, z=0..height, including its receiving aperture."""
    _finite_positive(outer,inner,height)
    if not inner < outer or outer > 100 or height > 30:
        raise ValueError('Washer outside admitted annular family')
    work=_Work(4)
    return work.call('native washer with receiving bore',
                     lambda:Solid(_annulus(float(outer),float(inner),float(height))))


@dataclass(frozen=True)
class ThreadSpec:
    diameter: float
    pitch: float
    length: float
    clearance: float = .06
    wall: float = 1.2
    female_length: float | None = None
    female_z: float = 0.

    def __post_init__(self):
        _finite_positive(self.diameter,self.pitch,self.length,self.clearance,self.wall)
        fl = self.length if self.female_length is None else self.female_length
        _finite_positive(fl)
        if not isfinite(self.female_z):raise ValueError('Nonfinite female station')
        if not 2.5 <= self.diameter <= 24:
            raise ValueError('Thread diameter family is 2.5..24 mm')
        if not .25 <= self.pitch <= min(2.,self.diameter*.32):
            raise ValueError('Pitch outside admitted profile family')
        if not 1.75*self.pitch <= self.length <= 80:
            raise ValueError('Thread length outside admitted profile family')
        if self.length/self.pitch > 64:
            raise ValueError('Thread family supports at most 64 turns')
        if not .01 <= self.clearance <= min(.2,self.pitch*.22):
            raise ValueError('Thread clearance outside admitted nested-profile range')
        if not .30 <= self.wall <= 8:
            raise ValueError('Receiving sleeve wall outside admitted range')
        if not 1.5*self.pitch <= fl <= self.length:
            raise ValueError('Female engagement requires at least 1.5 turns')
        if not 0 <= self.female_z <= self.length-fl+1e-10:
            raise ValueError('Female engagement leaves male thread extent')
        if self.root_radius <= .25:
            raise ValueError('Insufficient male root material')

    @property
    def major_radius(self):return self.diameter*.5
    @property
    def root_radius(self):return self.major_radius-.55*self.pitch
    @property
    def female_bore_radius(self):return self.root_radius+self.clearance
    @property
    def sleeve_outer_radius(self):return self.major_radius+self.clearance+self.wall
    @property
    def engagement(self):return self.length if self.female_length is None else self.female_length


@dataclass(frozen=True)
class ThreadPair:
    spec: ThreadSpec
    male: Solid
    female: Solid
    female_cutter: Solid
    evidence: dict

    @property
    def pitch(self):return self.spec.pitch
    @property
    def root_radius(self):return self.spec.root_radius
    @property
    def major_radius(self):return self.spec.major_radius

    @property
    def engaged_cutter(self):
        """Common receiving tool; current qualified implementation spans full male length."""
        return self.female_cutter


@dataclass(frozen=True)
class ThreadFormation:
    """Actual formed parent member and the shared local formation tools."""
    pair: ThreadPair
    member: Solid
    formation_cutter: Solid
    receiving_cutter: Solid
    evidence: dict


def form_thread_on_owned_boss(host:Solid,pair:ThreadPair,*,outer_radius,
                              origin=(0.,0.,0.),axis=(0.,0.,1.),
                              radial=(1.,0.,0.),bore_radius=0.):
    """Form the shared male thread without parent stock filling its valleys.

    The parent owns and declares its entire cylindrical formation band: local
    z0..pair.spec.length, radius<=outer_radius. Material outside the thread root
    in that band is removed before the actual native thread is joined. This is
    a constructive stock-removal rule, not an inferred host fit or retrospective
    overlap check. Any axial bore in this band must be declared by bore_radius;
    unrelated parent features must not be silently placed in the owned band.
    """
    if not isinstance(host,Solid) or type(pair) is not ThreadPair:
        raise TypeError('Native owned host and completed ThreadPair required')
    _finite_positive(outer_radius)
    s=pair.spec
    if not s.major_radius+.05<=outer_radius<=200:
        raise ValueError('Declared formation stock must surround the thread crest')
    if not isfinite(bore_radius) or not 0<=bore_radius<s.root_radius-.2:
        raise ValueError('Thread formation bore leaves insufficient root wall')
    if (len(origin)!=3 or len(axis)!=3 or len(radial)!=3 or
            not all(isfinite(v) for v in (*origin,*axis,*radial))):
        raise ValueError('Finite thread formation frame required')
    an=sqrt(sum(v*v for v in axis));rn=sqrt(sum(v*v for v in radial))
    if an<1e-12 or rn<1e-12:raise ValueError('Nonzero formation frame axes required')
    a=tuple(v/an for v in axis);r=tuple(v/rn for v in radial)
    if abs(sum(x*y for x,y in zip(a,r)))>1e-9:
        raise ValueError('Formation radial direction must be perpendicular to axis')
    work=_Work(12);t=perf_counter();cq=_cq()
    location=cq.Plane(origin=origin,xDir=r,normal=a).location
    cutter=work.call('parent-owned thread formation annulus',
        lambda:Solid(_annulus(outer_radius,s.root_radius,s.length).moved(location)))
    shaped=work.call('remove parent stock from all thread valleys',
        lambda:host.shape.cut(cutter.shape))
    male=work.call('place common native male thread',lambda:pair.male.shape.moved(location))
    shaped=work.call('join formed common male thread to parent',lambda:shaped.fuse(male))
    if bore_radius:
        bore=work.call('declared axial thread bore',lambda:_cylinder(bore_radius,s.length+.2,-.1).moved(location))
        shaped=work.call('preserve declared thread bore',lambda:shaped.cut(bore))
    member=work.call('formed parent intrinsic native validity',lambda:Solid(shaped.clean()))
    receiver=work.call('place matching native receiving tool',lambda:Solid(pair.female_cutter.shape.moved(location)))
    return ThreadFormation(pair,member,cutter,receiver,
        {**work.evidence(),'constructor':'native thread formed in parent-owned cylindrical band',
         'native_complete_seconds':perf_counter()-t,'origin_mm':tuple(origin),'axis':a,'radial':r,
         'formation_band_mm':[0.,s.length],'declared_stock_outer_radius_mm':outer_radius,
         'remaining_root_radius_mm':s.root_radius,'declared_axial_bore_radius_mm':bore_radius,
         'required_parent_contract':'All host material in this formation band lies within the declared outer radius; no unrelated feature owns that band',
         'same_thread_pair':pair.evidence})


def _helical_ridge(spec, work, *, relief=False):
    cq = _cq()
    p,r=spec.pitch,spec.root_radius
    # A radial/axial trapezoid. The auxiliary helix preserves its radial frame.
    # Both solids use this same path phase and base profile; the relief is a
    # strict radial/axial superset, so mating geometry is constructed together.
    z0=.5*p
    span=spec.length-p
    path=work.call('native helical centerline',lambda:cq.Wire.makeHelix(p,span,r,center=(0,0,z0)))
    aux=work.call('native radial frame helix',lambda:cq.Wire.makeHelix(p,span,r+max(1.,p),center=(0,0,z0)))
    root=r-.03*p
    crest=spec.major_radius
    hc=.10*p
    hr=hc+(crest-root)/sqrt(3.)
    if relief:
        # Positive radial gap and flank/axial gap are encoded before either
        # partner is published. This is not an inferred post-build clearance.
        root-=spec.clearance
        crest+=spec.clearance
        hc+=spec.clearance*.55
        hr+=spec.clearance*.55
    profile=cq.Wire.makePolygon([(root,0,z0-hr),(crest,0,z0-hc),
                                 (crest,0,z0+hc),(root,0,z0+hr)],close=True)
    return work.call('native receiving helical relief' if relief else 'native male helical ridge',
                     lambda:cq.Solid.sweep(profile,[],path,mode=aux))


@lru_cache(maxsize=96)
def threaded_pair(spec:ThreadSpec):
    """Return a completed male and female native helical pair and receiver tool.

    The female tool may cut a separately constructed parent boss. Callers must
    preserve its phase and place it with the male's declared interface frame.
    The default female sleeve has a real concentric material wall. Its requested
    subinterval is useful for a travelling nut on a longer native lead screw.
    """
    if type(spec) is not ThreadSpec:raise TypeError('ThreadSpec is required')
    work=_Work(24);t=perf_counter();cq=_cq()
    ridge=_helical_ridge(spec,work)
    relief=_helical_ridge(spec,work,relief=True)
    core=work.call('male core',lambda:_cylinder(spec.root_radius,spec.length))
    male_shape=work.call('male core and continuous thread union',lambda:core.fuse(ridge).clean())
    # The receiving tool extends slightly beyond both sleeve end planes.
    bore=work.call('receiving minor bore',lambda:_cylinder(spec.female_bore_radius,spec.length+.4,-.2))
    cutter_shape=work.call('common receiving bore and relief',lambda:bore.fuse(relief).clean())
    sleeve=work.call('female sleeve stock',lambda:_cylinder(spec.sleeve_outer_radius,spec.engagement,spec.female_z))
    female_shape=work.call('female helical receiving construction',lambda:sleeve.cut(cutter_shape).clean())
    male=work.call('male intrinsic native validity',lambda:Solid(male_shape))
    female=work.call('female intrinsic native validity',lambda:Solid(female_shape))
    cutter=work.call('receiver tool intrinsic native validity',lambda:Solid(cutter_shape))
    evidence={**work.evidence(),'constructor':'shared helical mating pair',
              'spec':asdict(spec),'phase_origin_z_mm':.5*spec.pitch,
              'major_radius_mm':spec.major_radius,'root_radius_mm':spec.root_radius,
              'radial_clearance_mm':spec.clearance,
              'axial_profile_relief_each_side_mm':spec.clearance*.55,
              'thread_turns':(spec.length-spec.pitch)/spec.pitch,
              'maximum_admitted_turns':64,'profile_flank_degrees':60.,
              'native_complete_seconds':perf_counter()-t,
              'qualification_scope':'Geometric common-phase mating construction; no ISO class, load, torque or fatigue claim'}
    return ThreadPair(spec,male,female,cutter,evidence)


@lru_cache(maxsize=128)
def socket_bolt(spec:ThreadSpec, grip=0., head_radius=None, head_height=None, socket_flat=None):
    """Threaded segment z0..length; smooth grip above it; head above grip."""
    if type(spec) is not ThreadSpec:raise TypeError('ThreadSpec required')
    if not isfinite(grip) or not 0 <= grip <= 80:raise ValueError('Bolt grip domain')
    r=spec.major_radius
    hr=1.7*r if head_radius is None else float(head_radius)
    hh=1.05*r if head_height is None else float(head_height)
    sf=1.45*r if socket_flat is None else float(socket_flat)
    _finite_positive(hr,hh,sf)
    if hr < r+.35 or sf/sqrt(3.) > hr-.35 or hh < .7:
        raise ValueError('Head/socket walls outside admitted fastener family')
    cq=_cq();pair=threaded_pair(spec);head_z=spec.length+grip;work=_Work(16)
    # A shallow circular edge break is part of the head's turned profile.
    bevel=min(.18,hh*.15)
    top=work.call('turned bolt head edge break',lambda:cq.Solid.makeCone(hr,hr-bevel,bevel,(0,0,head_z+hh-bevel)))
    head_stock=work.call('bolt head stock',lambda:_cylinder(hr,hh-bevel,head_z))
    head=work.call('bolt head construction',lambda:head_stock.fuse(top))
    # The complete thread band belongs to the shared helical authority. A
    # major-radius grip must not extend backward into it and fill its valleys.
    # Native face union joins the core, grip and head at their common planes.
    shank=work.call('bolt smooth grip',lambda:_cylinder(r,grip,spec.length)) if grip else None
    body=work.call('complete threaded bolt stock',lambda:pair.male.shape.fuse(head,shank) if shank is not None else pair.male.shape.fuse(head))
    socket_radius=sf/sqrt(3.)
    hexwire=work.call('socket profile',lambda:cq.Wire.makePolygon([(socket_radius*cos(i*pi/3),socket_radius*sin(i*pi/3),head_z+hh*.40)
                                for i in range(6)],close=True))
    socket=work.call('native socket tool',lambda:cq.Solid.extrudeLinear(hexwire,[],(0,0,hh)))
    return work.call('complete bolt with receiving drive socket',lambda:Solid(body.cut(socket).clean()))


@dataclass(frozen=True)
class FasteningSpec:
    diameter: float
    pitch: float
    lower_thickness: float
    upper_thickness: float
    through_clearance: float = .18
    thread_clearance: float = .06
    washer_thickness: float = .6
    nut_thickness: float = 3.

    def __post_init__(self):
        _finite_positive(self.diameter,self.pitch,self.lower_thickness,self.upper_thickness,
                         self.through_clearance,self.thread_clearance,self.washer_thickness,self.nut_thickness)
        if not 2.5<=self.diameter<=12 or not .03<=self.through_clearance<=.6:
            raise ValueError('Fastened-stack diameter/clearance domain')
        if self.lower_thickness+self.upper_thickness>60 or self.nut_thickness<1.5*self.pitch:
            raise ValueError('Fastened stack grip/engagement domain')

    @property
    def grip(self):return self.lower_thickness+self.upper_thickness


@dataclass(frozen=True)
class FastenedJoint:
    spec:FasteningSpec
    lower:Solid
    upper:Solid
    bolt:Solid
    nut:Solid
    lower_washer:Solid
    upper_washer:Solid
    receiving_cutter:Solid
    evidence:dict


def fastened_stack(lower:Solid,upper:Solid,spec:FasteningSpec):
    """Construct a complete local through-fastening and both receiving bores.

    Parent-owned stock occupies z0..lower_thickness and then ..grip. The parent
    constructor owns the planar attachment stock/ligament and access envelope;
    this function does not infer those facts from arbitrary external solids.
    It constructs receiving material removal and all axial hardware together.
    """
    if type(spec) is not FasteningSpec or not isinstance(lower,Solid) or not isinstance(upper,Solid):
        raise TypeError('Owned native stock and FasteningSpec are required')
    work=_Work(18);t=perf_counter();cq=_cq();s=spec
    length=s.nut_thickness+s.washer_thickness+2*s.pitch
    shift=-length
    thread=ThreadSpec(s.diameter,s.pitch,length,s.thread_clearance,
                      wall=max(.6,s.diameter*.35),female_length=s.nut_thickness,female_z=2*s.pitch)
    pair=threaded_pair(thread)
    bolt_native=socket_bolt(thread,grip=s.grip+s.washer_thickness)
    bolt=work.call('bolt local placement',lambda:bolt_native.move((0,0,shift)))
    wr=s.diameter*.95
    hole=s.diameter*.5+s.through_clearance
    w=washer(wr,hole,s.washer_thickness)
    lo_w=work.call('lower washer local placement',lambda:w.move((0,0,-s.washer_thickness)))
    hi_w=work.call('upper washer local placement',lambda:w.move((0,0,s.grip)))
    # Hex nut receives the same real helical tool as the cylindrical sleeve.
    nr=s.diameter*.92
    nz=2*s.pitch
    outline=cq.Wire.makePolygon([(nr*cos(i*pi/3),nr*sin(i*pi/3),nz) for i in range(6)],close=True)
    blank=work.call('hex nut stock',lambda:cq.Solid.extrudeLinear(outline,[],(0,0,s.nut_thickness)))
    nut=work.call('hex nut receiving thread',lambda:Solid(blank.cut(pair.female_cutter.shape).clean()).move((0,0,shift)))
    cutter=work.call('shared through aperture',lambda:Solid(_cylinder(hole,s.grip+.4,-.2)))
    low=work.call('lower receiving component',lambda:Solid(lower.shape.cut(cutter.shape).clean()))
    up=work.call('upper receiving component',lambda:Solid(upper.shape.cut(cutter.shape).clean()))
    evidence={**work.evidence(),'thread_evidence':pair.evidence,'native_complete_seconds':perf_counter()-t,
              'constructor':'shared through-fastened planar stack','grip_mm':s.grip,
              'through_bore_radius_mm':hole,'thread_engagement_mm':s.nut_thickness,
              'lower_washer_seat_z_mm':0.,'upper_washer_seat_z_mm':s.grip,
              'required_parent_contract':'Owned planar annular attachment stock and tool envelope; z0..grip',
              'omitted_physics':['preload','torque','fatigue','material allowables']}
    return FastenedJoint(s,low,up,bolt,nut,lo_w,hi_w,cutter,evidence)


@dataclass(frozen=True)
class GlandSpec:
    piston_radius: float
    bore_clearance: float
    section: float
    squeeze: float = .15
    axial_center: float = 0.
    side: str = 'bore'
    profile: str = 'ellipse'

    def __post_init__(self):
        _finite_positive(self.piston_radius,self.bore_clearance,self.section)
        if not all(isfinite(x) for x in (self.squeeze,self.axial_center)):
            raise ValueError('Finite gland placement/squeeze required')
        if not 1.5<=self.piston_radius<=40 or not .01<=self.bore_clearance<=.3:
            raise ValueError('Piston/bore dimensional domain')
        if not .4<=self.section<=4 or not .05<=self.squeeze<=.25:
            raise ValueError('Seal section/squeeze domain')
        if self.side not in ('piston','bore') or self.profile not in ('ellipse','rect'):
            raise ValueError('Supported glands are piston/bore and ellipse/rect profiles')
        if self.radial_height <= self.bore_clearance+.10:
            raise ValueError('Seal leaves no meaningful material groove')
        if self.side=='piston' and self.inner_radius <= .7:
            raise ValueError('Piston gland consumes its core')

    @property
    def bore_radius(self):return self.piston_radius+self.bore_clearance
    @property
    def radial_height(self):return self.section*(1-self.squeeze)
    @property
    def axial_seal_width(self):return self.section*self.section/self.radial_height
    @property
    def groove_width(self):return self.axial_seal_width*1.18
    @property
    def inner_radius(self):
        return self.bore_radius-self.radial_height if self.side=='piston' else self.piston_radius
    @property
    def outer_radius(self):
        return self.bore_radius if self.side=='piston' else self.piston_radius+self.radial_height
    @property
    def groove_radius(self):return self.inner_radius if self.side=='piston' else self.outer_radius


@dataclass(frozen=True)
class RadialGland:
    spec:GlandSpec
    seal:Solid
    groove_cutter:Solid
    bore_cutter:Solid
    evidence:dict

    @property
    def bore_radius(self):return self.spec.bore_radius
    @property
    def groove_radius(self):return self.spec.groove_radius
    @property
    def groove_width(self):return self.spec.groove_width


@lru_cache(maxsize=128)
def radial_gland(spec:GlandSpec):
    """Construct bore/piston groove and installed seal from shared radial lands.

    Elliptical section conserves the uncompressed circular cross-sectional area;
    rectangular section conserves its starting square area. This is designed
    installed geometry, not an elastic/contact simulation or pressure rating.
    """
    if type(spec) is not GlandSpec:raise TypeError('GlandSpec required')
    work=_Work(12);t=perf_counter();s=spec;cq=_cq()
    z=s.axial_center;gw=s.groove_width
    if s.side=='piston':
        cutter_inner=s.inner_radius; cutter_outer=s.piston_radius+.12
    else:
        cutter_inner=s.bore_radius-.12;cutter_outer=s.outer_radius
    groove=work.call('annular seal receiving gland',lambda:Solid(_annulus(cutter_outer,cutter_inner,gw,z-gw*.5)))
    if s.profile=='rect':
        seal=work.call('compressed rectangular seal',lambda:Solid(_annulus(s.outer_radius,s.inner_radius,s.axial_seal_width,z-s.axial_seal_width*.5)))
    else:
        mid=(s.inner_radius+s.outer_radius)*.5
        seal=work.call('compressed continuous elliptical seal',lambda:Solid(cq.Workplane('XZ').moveTo(mid,z)
            .ellipse(s.radial_height*.5,s.axial_seal_width*.5).revolve(360,(0,0),(0,1)).val()))
    bore=work.call('shared seal mating bore tool',lambda:Solid(_cylinder(s.bore_radius,gw+.4,z-gw*.5-.2)))
    evidence={**work.evidence(),'constructor':'radial seal with shared gland and mating bore',
              'spec':asdict(s),'bore_radius_mm':s.bore_radius,'piston_radius_mm':s.piston_radius,
              'seal_inner_radius_mm':s.inner_radius,'seal_outer_radius_mm':s.outer_radius,
              'installed_radial_height_mm':s.radial_height,'installed_axial_width_mm':s.axial_seal_width,
              'groove_width_mm':gw,'gland_cross_section_fill_fraction':(pi/4 if s.profile=='ellipse' else 1.)/1.18,
              'native_complete_seconds':perf_counter()-t,
              'qualification_scope':'Constructed installed shape and receiving lands; no elastic pressure/life claim'}
    return RadialGland(s,seal,groove,bore,evidence)


@dataclass(frozen=True)
class SealedPiston:
    spec:GlandSpec
    piston:Solid
    housing:Solid
    seal:Solid
    gland:RadialGland
    evidence:dict


def sealed_piston(piston:Solid,housing:Solid,spec:GlandSpec,*,bore_length):
    """Apply the generated receiving gland and bore to both native members.

    Parent supplies owned coaxial stock at z0..bore_length and sufficient radial
    housing stock. The feature returns the modified members and their seal as
    one typed result; displaying a loose ring alone is not this construction.
    """
    _finite_positive(bore_length)
    if not isinstance(piston,Solid) or not isinstance(housing,Solid):raise TypeError('Native piston/housing stock required')
    if spec.axial_center-spec.groove_width*.5 < 0 or spec.axial_center+spec.groove_width*.5 > bore_length:
        raise ValueError('Gland leaves its parent bore span')
    gland=radial_gland(spec);work=_Work(8);t=perf_counter()
    bore=work.call('full shared mating bore',lambda:_cylinder(spec.bore_radius,bore_length+.4,-.2))
    h=work.call('housing bore',lambda:housing.shape.cut(bore).clean())
    p=piston.shape
    if spec.side=='piston':p=work.call('piston receives actual gland',lambda:p.cut(gland.groove_cutter.shape).clean())
    else:h=work.call('housing receives actual gland',lambda:h.cut(gland.groove_cutter.shape).clean())
    p=work.call('piston intrinsic native validity',lambda:Solid(p))
    h=work.call('housing intrinsic native validity',lambda:Solid(h))
    return SealedPiston(spec,p,h,gland.seal,gland,
        {**work.evidence(),'gland_evidence':gland.evidence,'native_complete_seconds':perf_counter()-t,
         'required_parent_contract':'Coaxial stock, sufficient radial wall and z0..bore_length'})
