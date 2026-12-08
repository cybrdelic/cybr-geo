"""Original four-piston hydraulic brake, constructed from shared functional datums.

Millimetres. Native CYBR Solid output. No imported product geometry, assembly
pair scan or retrospective finalizer. The admitted geometric mechanisms are
explicit; pressure, fatigue and brake performance are not certified here.
"""
from dataclasses import dataclass
from functools import lru_cache
import math
import numpy as np
from cybrgeo.solid import Solid, _cq
from cybrgeo.detail_features import ThreadSpec, threaded_pair, socket_bolt, washer, GlandSpec, radial_gland


@dataclass(frozen=True)
class BrakeSpec:
    piston_radii: tuple = (12.,14.)
    piston_clearance: float = .045
    pad_thickness: float = 2.2
    rotor_radius: float = 100.
    rotor_thickness: float = 3.
    rotor_vents: int = 24
    def admitted(self):
        return (len(self.piston_radii)==2 and all(11.<=r<=14.6 for r in self.piston_radii)
                and sum(self.piston_radii)<30. and .025<=self.piston_clearance<=.08
                and 1.1<=self.pad_thickness<=2.6 and 98<=self.rotor_radius<=100.5
                and 2.8<=self.rotor_thickness<=3.3 and self.rotor_vents in (18,24,30))
    @property
    def front(self): return self.rotor_thickness/2+.30
    @property
    def back(self): return self.front+self.pad_thickness+1.8
    @property
    def centers(self): return ((-17.,83.),(17.,83.))
    @property
    def tie_axes(self): return ((-35.,104.),(35.,104.))
    @property
    def crossover(self): return (-18.,106.)
    @property
    def retainer(self): return (0.,108.)


def _admit(spec):
    if type(spec) is not BrakeSpec or not spec.admitted():raise ValueError('Brake geometry outside admitted domain')


def _cyl(radius,length,origin=(0,0,0),axis=(0,0,1)):
    return _cq().Solid.makeCylinder(float(radius),float(length),_cq().Vector(*origin),_cq().Vector(*axis))


def _ring(ro,ri,h,z=0.):
    cq=_cq();outer=cq.Wire.makeCircle(ro,(0,0,z),(0,0,1));inner=cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))
    return cq.Solid.extrudeLinear(outer,[inner],(0,0,h))


def _wire(points,z=0.,periodic=False):
    cq=_cq();xyz=[cq.Vector(float(x),float(y),float(z)) for x,y in points]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(xyz,periodic=True)]) if periodic else cq.Wire.makePolygon(xyz,close=True)


def _place(shape,origin,axis=(0,0,1)):
    v=np.asarray(axis,float);v/=np.linalg.norm(v);base=np.array([0.,0.,1.])
    if np.linalg.norm(v-base)>1e-12:
        if np.linalg.norm(v+base)<1e-12:shape=shape.rotate((0,0,0),(1,0,0),180.)
        else:
            cross=np.cross(base,v);shape=shape.rotate((0,0,0),tuple(cross),math.degrees(math.acos(float(v[2]))))
    return shape.translate(tuple(origin))


def _mirror_z(shape,side):
    return shape if side==1 else shape.mirror('XY')


def _cut_many(shape,cutters):
    return shape.cut(*cutters).clean() if cutters else shape


def _poly_arc(ri,ro,a0,a1,n=15):
    outer=[(ro*math.cos(a),ro*math.sin(a)) for a in np.linspace(a0,a1,n)]
    inner=[(ri*math.cos(a),ri*math.sin(a)) for a in np.linspace(a1,a0,n)]
    cq=_cq()
    def e(points):return cq.Edge.makeSpline([cq.Vector(x,y,0) for x,y in points])
    return cq.Wire.assembleEdges([e(outer),cq.Edge.makeLine((*outer[-1],0),(*inner[0],0)),e(inner),cq.Edge.makeLine((*inner[-1],0),(*outer[0],0))])


@lru_cache(maxsize=12)
def friction_rotor(spec):
    _admit(spec);cq=_cq();R=spec.rotor_radius;t=spec.rotor_thickness
    outer=_wire([((R+1.25*math.sin(12*a))*math.cos(a),(R+1.25*math.sin(12*a))*math.sin(a)) for a in np.linspace(0,2*math.pi,144,endpoint=False)],-t/2,True)
    holes=[cq.Wire.makeCircle(72.,(0,0,-t/2),(0,0,1))]
    # Real through slots arranged in alternating radial banks, not painted marks.
    for i in range(spec.rotor_vents):
        a=2*math.pi*i/spec.rotor_vents;r=87.2+2.2*(i%2)
        slot=cq.Workplane('XY').slot2D(12.8,2.0,math.degrees(a)+30).val().translate((r*math.cos(a),r*math.sin(a),-t/2))
        holes.append(slot)
    for i in range(6):
        a=2*math.pi*(i+.5)/6
        holes.append(cq.Wire.makeCircle(3.18,(77*math.cos(a),77*math.sin(a),-t/2),(0,0,1)))
    shape=cq.Solid.extrudeLinear(outer,holes,(0,0,t))
    return Solid(shape)


@lru_cache(maxsize=8)
def rotor_carrier(spec):
    _admit(spec);cq=_cq();z=-spec.rotor_thickness/2-.1-1.9
    shape=_ring(29.5,16.5,1.9,z)
    for i in range(6):
        a=2*math.pi*(i+.5)/6
        stations=[]
        for r in np.linspace(25,78,9):
            twist=.16*math.sin(math.pi*(r-25)/53)
            theta=a+twist;w=5.8+1.1*math.sin(math.pi*(r-25)/53)
            stations.append((r,theta,w))
        points=[(r*math.cos(a+w/r),r*math.sin(a+w/r)) for r,a,w in stations]
        points +=[(r*math.cos(a-w/r),r*math.sin(a-w/r)) for r,a,w in stations[::-1]]
        arm=cq.Solid.extrudeLinear(_wire(points,z),[],(0,0,1.9))
        end=_cyl(5.7,1.9,(77*math.cos(a),77*math.sin(a),z))
        shape=shape.fuse(arm,end)
    bores=[]
    for i in range(6):
        a=2*math.pi*(i+.5)/6
        bores.append(_cyl(3.02,3,(77*math.cos(a),77*math.sin(a),z-.5)))
        b=2*math.pi*i/6
        bores.append(_cyl(2.65,3,(22.5*math.cos(b),22.5*math.sin(b),z-.5)))
    return Solid(_cut_many(shape,bores))


@lru_cache(maxsize=8)
def hub_adapter(spec):
    cq=_cq();z=-spec.rotor_thickness/2-.1-1.9;bottom=z-4.8
    thread=ThreadSpec(5.,.8,4.8,clearance=.07,wall=1.8)
    shape=_ring(29.0,16.5,4.8,bottom)
    for i in range(6):
        a=2*math.pi*i/6;origin=(22.5*math.cos(a),22.5*math.sin(a),bottom)
        shape=shape.cut(_place(threaded_pair(thread).female_cutter.shape,origin))
    return Solid(shape.clean())


def hub_fastener(spec):
    z=-spec.rotor_thickness/2-.1-1.9;bottom=z-4.8
    thread=ThreadSpec(5.,.8,4.8,clearance=.07,wall=1.8)
    return {'bolt':socket_bolt(thread,grip=2.2,head_radius=4.2,head_height=2.8),
            'washer':washer(4.25,2.65,.3),'origin_z':bottom,'washer_z':z+1.9,
            'evidence':{'thread':threaded_pair(thread).evidence,'grip_mm':2.2,'carrier_bore_radius_mm':2.65}}


def circlip(shank_radius=3.,groove_radius=2.52,thickness=.5):
    cq=_cq();outer=shank_radius+1.05;inner=groove_radius+.025
    shape=_ring(outer,inner,thickness)
    wedge=cq.Workplane('XY').polyline([(0,0),(outer*2,-1.15),(outer*2,1.15)]).close().extrude(thickness+2).val().translate((0,0,-1))
    shape=shape.cut(wedge)
    for sign in (-1,1):
        ear=_cyl(.85,thickness,(shank_radius+.35,sign*1.4,0))
        shape=shape.fuse(ear)
    holes=[_cyl(.36,thickness+1,(shank_radius+.35,s*1.4,-.5)) for s in (-1,1)]
    return Solid(_cut_many(shape,holes))


@lru_cache(maxsize=8)
def floating_bobbin(spec):
    t=spec.rotor_thickness;top=t/2;carrier_low=-t/2-.1-1.9
    # One spool, captured by a real native groove/circlip beyond the lower washer.
    lower=carrier_low-1.35;groove_z=carrier_low-.95
    shaft=_cyl(2.98,top-lower,(0,0,lower))
    head=_cyl(4.5,.7,(0,0,top+.08))
    shoulder=_cyl(2.98,.08,(0,0,top))
    groove=_ring(3.2,2.52,.6,groove_z)
    spool=Solid(shaft.fuse(head,shoulder).cut(groove).clean())
    return {'spool':spool,'washer':washer(4.4,3.03,.45),'clip':circlip(),
            'washer_z':carrier_low-.45,'clip_z':groove_z,
            'evidence':{'rotor_radial_float_mm':.20,'carrier_radial_clearance_mm':.04,
                        'groove_radius_mm':2.52,'clip_inner_radius_mm':2.545,'axial_float_mm':.18}}


def piston_gland(spec,index):
    _admit(spec)
    return radial_gland(GlandSpec(piston_radius=spec.piston_radii[index],bore_clearance=spec.piston_clearance,
                                 section=1.35,squeeze=.14,axial_center=11.5,profile='rect'))


@lru_cache(maxsize=16)
def caliper_half(spec,side):
    _admit(spec)
    if side not in (-1,1):raise ValueError('caliper half side')
    cq=_cq()
    outline=[(-50,76),(-45,67),(-34,63),(-19,65),(20,65),(35,63),(47,70),(51,81),(48,97),(39,106),(18,112),(-20,112),(-41,106),(-49,96)]
    shape=cq.Solid.extrudeLinear(_wire(outline,6.7,True),[],(0,0,22.3))
    shape=cq.Workplane('XY').newObject([shape]).edges('>Z or <Z').fillet(1.25).val()
    for x,y in spec.tie_axes:shape=shape.fuse(_cyl(7.2,29.,(x,y,0)))
    cx,cy=spec.crossover;shape=shape.fuse(_cyl(5.,9.,(cx,cy,0)))
    # Pad-pin bridge and tool seats remain outside the rotor's maximum envelope.
    px,py=spec.retainer;shape=shape.fuse(_cyl(5.,22.3,(px,py,6.7)))
    # Hydraulic drill plugs enter a machined boss rather than an irregular edge.
    shape=shape.fuse(_cyl(5.0,12.,(-52.,95.4,22.),(1,0,0)))
    shape=shape.fuse(_cyl(5.0,7.,(22.,105.,22.),(0,1,0)))
    if side==-1:
        for x in (-25.5,25.5):
            lug=cq.Workplane('XY').center(x,60.).rect(16.,20.).extrude(8.).edges('|Z').fillet(4.).val().translate((0,0,14.))
            shape=shape.fuse(lug)
    cutters=[]
    for i,((x,y),r) in enumerate(zip(spec.centers,spec.piston_radii)):
        cutters.append(_cyl(r+spec.piston_clearance,17.2,(x,y,5.8)))
        cutters.append(piston_gland(spec,i).groove_cutter.shape.translate((x,y,0)))
        cutters.append(_cyl(1.6,14.,(x,y,22.),(0,1,0)))
    cutters.append(_cyl(1.65,89.,(-52.,95.4,22.),(1,0,0)))
    cutters.append(_cyl(1.5,11.,(cx,95.4,22.),(0,1,0)))
    cutters.append(_cyl(1.5,23.,(cx,cy,-.1)))
    cutters.append(_cyl(.85,15.,(22.,96.,22.),(0,1,0)))
    # Conical bleeder seat upstream of its common fine thread.
    cutters.append(cq.Solid.makeCone(.85,1.75,1.5,cq.Vector(22.,103.5,22.),cq.Vector(0,1,0)))
    for x,y in spec.tie_axes:cutters.append(_cyl(2.7,31,(x,y,-1)))
    cutters.append(_cyl(1.95,31,(px,py,-1)))
    if side==-1:
        for x in (-25.5,25.5):cutters.append(_cyl(3.25,10.,(x,57.,13.)))
    # Three recessed relief bays and raised ribs, bounded above the fluid roof.
    for x,w in [(-27.,16.),(0.,20.),(28.,15.)]:
        pocket=cq.Workplane('XY').center(x,81.).rect(w,17.).extrude(4.).edges('|Z').fillet(3.).val().translate((0,0,26.))
        cutters.append(pocket)
    if side==1:
        for text,x,y,size in [('CYBR',0.,99.,4.6),('H4',-30.,99.8,3.2)]:
            mark=cq.Workplane('XY').text(text,size,.35,font='DejaVu Sans',kind='bold',halign='center',valign='center',combine=False).val().translate((x,y,28.73))
            cutters.append(mark)
        for x in (-40.,40.):
            for j in range(4):
                mark=cq.Workplane('XY').slot2D(4.,.7,35).extrude(.4).val().translate((x,75.+4*j,28.7))
                cutters.append(mark)
    shape=_cut_many(shape,cutters)
    if side==1:
        # Face gland shared with its actual compressed O-ring, same annular datum.
        shape=shape.cut(_ring(3.65,1.95,.95).translate((cx,cy,0)))
    shape=_mirror_z(shape,side)
    plug=ThreadSpec(4.,.7,5.,clearance=.06,wall=1.5)
    bleed=ThreadSpec(4.,.7,5.,clearance=.06,wall=1.5)
    shape=shape.cut(_place(threaded_pair(plug).female_cutter.shape,(-47.,95.4,side*22.),(-1,0,0)))
    shape=shape.cut(_place(threaded_pair(bleed).female_cutter.shape,(22.,105.,side*22.),(0,1,0)))
    if side==1:
        inlet=ThreadSpec(6.,1.,6.,clearance=.07,wall=1.5)
        shape=shape.cut(_place(threaded_pair(inlet).female_cutter.shape,(34.,96.,23.)))
        shape=shape.cut(_cyl(1.5,4.,(34.,96.,21.)))
    return Solid(shape)


@lru_cache(maxsize=16)
def piston(spec,index):
    r=spec.piston_radii[index]
    length=12.2
    outer=_cyl(r,length)
    # The pad-facing cup is open; the closed hydraulic end is 1.8 mm thick.
    inner=_cyl(r-2.,length-1.8,(0,0,-.01))
    shape=outer.cut(inner)
    # Fine entry and cup-edge bevels are actual native material removal.
    shape=_cq().Workplane('XY').newObject([shape]).edges().chamfer(.18).val()
    return Solid(shape)


@lru_cache(maxsize=16)
def pad(spec):
    cq=_cq();_admit(spec)
    fr=_poly_arc(73.,spec.rotor_radius-2.,math.radians(65),math.radians(115))
    friction=cq.Solid.extrudeLinear(fr,[],(0,0,spec.pad_thickness))
    backwire=_poly_arc(69.8,100.,math.radians(63.5),math.radians(116.5))
    backing=cq.Solid.extrudeLinear(backwire,[],(0,0,1.8))
    ear=cq.Workplane('XY').center(0,103.5).rect(11.,17.).extrude(1.8).edges('|Z').fillet(3.0).val()
    backing=backing.fuse(ear).cut(_cyl(1.95,3.,(0,108,-.6))).clean()
    # Three gas-relief channels are cut into the actual friction material.
    channels=[]
    for x in (-18.,0.,18.):
        channels.append(cq.Workplane('XY').center(x,86).rect(1.1,32).extrude(.65).val().translate((0,0,-.05)))
    friction=friction.cut(*channels)
    return {'friction':Solid(friction),'backing':Solid(backing)}


def crossover_seal(spec):
    cq=_cq();cx,cy=spec.crossover
    # Compressed elliptical toroidal section inside its matching machined gland.
    wire=cq.Wire.makeEllipse(.36/.475,.475,(2.8,0,.475),(0,1,0),(1,0,0))
    path=cq.Wire.makeCircle(2.8,(0,0,.475),(0,0,1))
    seal=cq.Solid.sweep(wire,[],path,isFrenet=True)
    return Solid(seal.translate((cx,cy,0)))


def tie_fastener():
    spec=ThreadSpec(5.,.8,7.,clearance=.07,wall=1.8);pair=threaded_pair(spec);cq=_cq()
    nut=cq.Workplane('XY').polygon(6,9.4).extrude(7.).val().cut(pair.female_cutter.shape)
    return {'bolt':socket_bolt(spec,grip=59.6,head_radius=4.7,head_height=3.6),
            'nut':Solid(nut),'washer':washer(4.9,2.7,.8),
            'origin_z':-36.8,'evidence':dict(pair.evidence,clearance_bore_radius=2.7,full_stack_height=66.6)}


def pad_pin(spec):
    px,py=spec.retainer
    shape=_cyl(1.8,62.,(0,0,-33.));head=_cyl(3.5,2.0,(0,0,29.))
    groove=_ring(2.1,1.42,.6,-31.5)
    pin=Solid(shape.fuse(head).cut(groove))
    clip=circlip(1.8,1.42,.5)
    return {'pin':pin,'clip':clip,'clip_z':-31.45,'washer':washer(3.4,1.95,1.85),'washer_z':-30.85,'origin':(px,py,0),
            'evidence':{'pin_radius':1.8,'receiving_radius':1.95,'groove_radius':1.42,'clip_inner_radius':1.445}}


def pad_spring(spec):
    cq=_cq()
    # Formed spring bridge at Y>105, clear of the swept rotor; curled legs preload
    # the pad ears. This is a finite-thickness native sheet with a pin opening.
    outer=[(-6.1,105.),(-6.1,110.),(-4.8,111.),(4.8,111.),(6.1,110.),(6.1,105.),(5.7,105.),(5.7,109.7),(4.65,110.6),(-4.65,110.6),(-5.7,109.7),(-5.7,105.)]
    # Profile in Z/Y, extruded in X over the pin; opening separates the two legs.
    poly=[cq.Vector(-4.,y,z) for z,y in outer]
    sh=cq.Solid.extrudeLinear(cq.Wire.makePolygon(poly,close=True),[],(8.,0,0))
    sh=sh.cut(_cyl(2.1,20.,(0,108,-10)))
    return Solid(sh)


def drill_plug(side):
    spec=ThreadSpec(4.,.7,5.,clearance=.06,wall=1.5)
    bolt=socket_bolt(spec,grip=.65,head_radius=3.7,head_height=1.7)
    crush=washer(3.65,2.05,.65)
    return {'plug':Solid(_place(bolt.shape,(-47.,95.4,side*22.),(-1,0,0))),
            'seal':Solid(_place(crush.shape,(-52.65,95.4,side*22.),(1,0,0))),
            'evidence':threaded_pair(spec).evidence}


def bleeder(side):
    cq=_cq();s=ThreadSpec(4.,.7,5.,clearance=.06,wall=1.5);pair=threaded_pair(s)
    thread=pair.male.shape
    tip=cq.Solid.makeCone(.85,1.75,1.5,(0,0,-1.5),(0,0,1))
    hexhead=cq.Workplane('XY',origin=(0,0,5)).polygon(6,6.7).extrude(2.8).val()
    nipple=_cyl(1.55,6.5,(0,0,7.8)).fuse(_cyl(1.95,1.1,(0,0,10.7)))
    body=thread.fuse(tip,hexhead,nipple)
    body=body.cut(_cyl(.60,14.,(0,0,.35)),_cyl(.6,5,(-2.5,0,1.2),(1,0,0)))
    cap=cq.Solid.makeSphere(2.45,(0,0,14.6)).fuse(_cyl(2.45,4.3,(0,0,10.3)))
    cap=cap.cut(_cyl(1.65,4.7,(0,0,10.2)),_cyl(2.03,1.2,(0,0,10.7)))
    origin=(22.,105.,side*22.);axis=(0,1,0)
    return {'valve':Solid(_place(body,origin,axis)),'cap':Solid(_place(cap,origin,axis)),
            'evidence':dict(pair.evidence,seat_small_radius_mm=.85,seat_large_radius_mm=1.75,seat_length_mm=1.5,axial_bleed_bore_mm=1.2)}


def banjo():
    cq=_cq();spec=ThreadSpec(6.,1.,6.,clearance=.07,wall=1.5)
    bolt=socket_bolt(spec,grip=6.,head_radius=5.2,head_height=3.2)
    # Hollow bolt opens to hydraulic channel below; radial drill connects the eye.
    shape=bolt.shape.cut(_cyl(1.05,11.3,(0,0,-.1)),_cyl(1.0,7.,(-3.5,0,9.),(1,0,0)))
    eye=_ring(6.,3.38,4.)
    neck=_cyl(3.2,8.,(3.8,0,2.),(1,0,0))
    eye=eye.fuse(neck).cut(_cyl(1.25,13.,(0,0,2.),(1,0,0)))
    # Hollow inserted spigot and captured ferrule groove share the hose datum.
    shoulder=_ring(2.0,.875,.4)
    spigot=_hose_spigot()
    eye=eye.fuse(_place(shoulder,(11.4,0,2.),(1,0,0)),_place(spigot,(11.8,0,2.),(1,0,0)))
    eye=eye.cut(_place(_ring(3.5,2.8,1.2),(8.,0,2.),(1,0,0)))
    return {'bolt':Solid(shape.translate((34.,96.,23.))),
            'eye':Solid(eye.translate((34.,96.,30.))),
            'washer':washer(6.1,3.1,1.),'washer_z':(29.,34.),
            'evidence':dict(threaded_pair(spec).evidence,fluid_bore_radius_mm=1.05,eye_fluid_annulus_mm=.38)}



def _land_radius(distance):
    """The rounded barbs and their installed receiver share this radius law."""
    u=np.asarray(distance,dtype=float);r=np.full_like(u,1.24)
    for start in (1.0,4.4):
        v=(u-start)/2.2
        r+=np.where((v>0)&(v<1),.19*np.sin(np.pi*np.clip(v,0,1))**2,0.)
    return r


def _liner_radius(distance):
    r=_land_radius(distance)
    return np.sqrt(2.12**2-1.25**2+r*r)


def _profile_side(radius_function,z0=0.,z1=8.,samples=81):
    cq=_cq();zs=np.linspace(z0,z1,samples);rs=radius_function(zs)
    points=[cq.Vector(float(r),0,float(z)) for r,z in zip(rs,zs)]
    return cq.Edge.makeSpline(points),points


@lru_cache(maxsize=1)
def _land_curve():
    return _profile_side(_land_radius)


def _profiled_solid(radius_function,z0=0.,z1=8.,samples=81):
    cq=_cq()
    side,points=_land_curve() if radius_function is _land_radius and z0==0. and z1==8. and samples==81 else _profile_side(radius_function,z0,z1,samples)
    wire=cq.Wire.assembleEdges([cq.Edge.makeLine((0,0,z0),points[0]),side,
                               cq.Edge.makeLine(points[-1],(0,0,z1)),cq.Edge.makeLine((0,0,z1),(0,0,z0))])
    return cq.Solid.revolve(wire,[],360.,(0,0,0),(0,0,1))


@lru_cache(maxsize=1)
def _land_shape():
    return _profiled_solid(_land_radius)



def _liner_end():
    cq=_cq();outer,op=_profile_side(_liner_radius);inner,ip=_land_curve()
    reverse=cq.Shape.cast(inner.wrapped.Reversed())
    wire=cq.Wire.assembleEdges([outer,cq.Edge.makeLine(op[-1],ip[-1]),reverse,cq.Edge.makeLine(ip[0],op[0])])
    return cq.Solid.revolve(wire,[],360.,(0,0,0),(0,0,1))

def _hose_spigot():
    native=_land_shape()
    return native.cut(_cyl(.875,8.2,(0,0,-.1)))

def _hose_points(t):
    """Piecewise analytic centerline with exact straight termination lands."""
    t=np.asarray(t,dtype=float);distance=t*(12.+65.*math.radians(65.)+15.)
    a=np.clip((distance-12.)/65.,0,math.radians(65.))
    x=57.8+65.*np.sin(a);y=161.-65.*np.cos(a)
    first=distance<=12.;last=distance>=12.+65.*math.radians(65.)
    x=np.where(first,45.8+distance,x);y=np.where(first,96.,y)
    tail=np.maximum(distance-12.-65.*math.radians(65.),0.)
    x=np.where(last,57.8+65*math.sin(math.radians(65))+tail*math.cos(math.radians(65)),x)
    y=np.where(last,161.-65*math.cos(math.radians(65))+tail*math.sin(math.radians(65)),y)
    return np.stack([x,y,np.full_like(x,32.)],axis=-1)


def _hose_tangent(t):
    t=np.asarray(t,dtype=float);distance=t*(12.+65.*math.radians(65.)+15.)
    a=np.clip((distance-12.)/65.,0,math.radians(65.))
    return np.stack([np.cos(a),np.sin(a),np.zeros_like(a)],axis=-1)


def _hose_authority(trim=0.):
    cq=_cq();angle=math.radians(65.);A=(45.8+trim,96.,32.);B=(57.8,96.,32.)
    M=(57.8+65*math.sin(angle/2),161-65*math.cos(angle/2),32.)
    C=(57.8+65*math.sin(angle),161-65*math.cos(angle),32.);D=tuple(_hose_points(1.)-trim*_hose_tangent(1.))
    return cq.Wire.assembleEdges([cq.Edge.makeLine(A,B),cq.Edge.makeThreePointArc(B,M,C),cq.Edge.makeLine(C,D)])


def _tube_on_points(points,outer,inner=0.,return_edge=False):
    cq=_cq();edge=cq.Edge.makeSpline([cq.Vector(*p) for p in points]);path=cq.Wire.assembleEdges([edge])
    origin=edge.positionAt(0);tangent=edge.tangentAt(0)
    outline=cq.Wire.makeCircle(outer,origin,tangent)
    holes=[] if inner==0 else [cq.Wire.makeCircle(inner,origin,tangent)]
    native=cq.Solid.sweep(outline,holes,path,isFrenet=True)
    return (native,edge) if return_edge else native


def _captured_ferrule():
    # Construct the receiving wall directly; do not subtract nearly coincident
    # spline/cylinder surfaces. Both inserted hose and ferrule share the land law.
    cq=_cq();ro0=float(_liner_radius(0.))
    inner,ip=_profile_side(lambda z:2.72+_liner_radius(z)-ro0)
    outside=cq.Edge.makeLine((3.8,0,0),(3.8,0,8.))
    reverse=cq.Shape.cast(inner.wrapped.Reversed())
    outline=cq.Wire.assembleEdges([outside,cq.Edge.makeLine((3.8,0,8.),ip[-1]),reverse,cq.Edge.makeLine(ip[0],(3.8,0,0))])
    wall=cq.Solid.revolve(outline,[],360.,(0,0,0),(0,0,1))
    shape=wall.fuse(_ring(3.8,3.23,4.,-4.),_ring(3.8,2.72,2.,8.))
    lip=_ring(3.24,2.81,1.,-3.7)
    shape=shape.fuse(lip)
    for z in (1.,3.5,6.,8.5):shape=shape.cut(_ring(4.,3.60,.85,z))
    return shape


@lru_cache(maxsize=1)
def hose():
    cq=_cq();wire=_hose_authority(trim=8.);start=_hose_points(0.);end=_hose_points(1.);axis=_hose_tangent(1.)
    # Installed contact envelope conserves the original annular liner area.
    # This is geometric installed-state construction, not a material stress solve.
    ri=1.24;ro=math.sqrt(2.12**2-1.25**2+ri**2)
    middle_start=start+np.array([8.,0.,0.])
    outer=cq.Wire.makeCircle(ro,tuple(middle_start),(1,0,0));inner=cq.Wire.makeCircle(ri,tuple(middle_start),(1,0,0))
    liner_native=cq.Solid.sweep(outer,[inner],wire,isFrenet=True)
    installed_end=_liner_end()
    for origin,direction in [(tuple(start),(1,0,0)),(tuple(end),tuple(-axis))]:
        liner_native=liner_native.fuse(_place(installed_end,origin,direction))
    liner=Solid(liner_native)
    ts=np.linspace(0,1,321);center=_hose_points(ts);tan=_hose_tangent(ts)
    normal=np.cross(tan,np.array([0.,0.,1.]));normal/=np.linalg.norm(normal,axis=1)[:,None]
    other=np.cross(tan,normal);length=12.+65.*math.radians(65.)+15.
    from cybrgeo.sweep_display import round_sweep_display
    strands=[];displays=[]
    for hand in (-1,1):
        for k in range(8):
            angle=hand*2*math.pi*(length/9.5)*ts+2*math.pi*k/8
            distance=ts*length
            expansion=_liner_radius(np.minimum(distance,length-distance))-float(_liner_radius(0.))
            radius=np.full_like(angle,2.42+.15*hand)+expansion
            points=center+radius[:,None]*(np.cos(angle)[:,None]*normal+np.sin(angle)[:,None]*other)
            native,edge=_tube_on_points(points,.14,return_edge=True)
            strands.append(Solid(native))
            display=round_sweep_display(edge,.14,segment_length=.22,sides=16,max_segments=4096)
            display['evidence'].update({'requested_segment_length_mm':.22,'native_sweep_radius_mm':.14,'display_policy':{'chord_mm':.012,'angle_radians':.4},'scope':'same native reinforcing-wire edge, 16-sided circle; finite error observations only'})
            displays.append(display)
    ferrule=_captured_ferrule()
    collar_start=Solid(_place(ferrule,tuple(start),(1,0,0)))
    collar_end=Solid(_place(ferrule,tuple(end),tuple(-axis)))
    # Matching hollow spigot, ferrule-capture groove and external male fluid port.
    fitting=_ring(3.2,.875,4.)
    fitting=fitting.cut(_ring(3.5,2.8,1.2,2.6))
    fitting=fitting.fuse(_place(_hose_spigot(),(0,0,0),(0,0,-1)),_ring(2.0,.875,.4,-.4))
    hexbody=cq.Workplane('XY',origin=(0,0,4)).polygon(6,8.4).extrude(4.).val().cut(_cyl(.875,4.2,(0,0,3.9)))
    external=ThreadSpec(5.,.8,6.,clearance=.07,wall=1.5)
    threaded=threaded_pair(external).male.shape.translate((0,0,8.)).cut(_cyl(.875,6.2,(0,0,7.9)))
    fitting=fitting.fuse(hexbody,threaded)
    fitting_end=Solid(_place(fitting,tuple(end),tuple(axis)))
    return {'liner':liner,'braid':tuple(strands),'braid_display':tuple(displays),'start_ferrule':collar_start,'end_ferrule':collar_end,
            'inlet_fitting':fitting_end,'evidence':{'centerline':'shared native straight-circle-straight wire; exact 12/15 mm termination lands',
            'fluid_liner_bore_radius_mm':ri,'spigot_radius_mm':ri,'spigot_insertion_mm':8.,'spigot_fluid_bore_radius_mm':.875,
            'installed_liner_outer_radius_mm':ro,'nominal_liner_area_mm2':math.pi*(2.12**2-1.25**2),
            'installed_liner_area_mm2':math.pi*(ro**2-ri**2),'liner_contact':'shared 8 mm land with two rounded .19 mm retaining barbs and matching installed receiver; no pressure/pullout rating',
            'retaining_barb_max_radius_mm':1.43,'receiver_profile':'same authored rounded-barb radius law; native interpolated surface',
            'ferrule_neck_groove_radius_mm':2.8,'ferrule_lip_inner_radius_mm':2.81,
            'reinforcement_strands':16,'construction':'two separated counterwound helical layers','strand_radius_mm':.14,'pitch_mm':9.5,
            'external_thread':dict(threaded_pair(external).evidence),
            'inlet_boundary':'open M5x0.8 hydraulic inlet at outer fitting; upstream master cylinder outside model'}}


def section_half(shape,plane_x=0.,keep='negative'):
    cq=_cq();origin=plane_x if keep=='negative' else plane_x-250
    cut=cq.Solid.makeBox(250,300,180,(origin,-120,-90))
    result=shape.shape.cut(cut)
    return Solid(result)


def detail_section(shape,axis='x',value=0.):
    cq=_cq()
    cut=cq.Solid.makeBox(250,300,180,(value,-120,-90)) if axis=='x' else cq.Solid.makeBox(300,300,180,(-150,value,-90))
    return Solid(shape.shape.cut(cut))


def qualify_native_interfaces():
    """Focused library-development fixtures; never called by model construction.

    Inspect actual native face radii and two explicitly paired retention/thread
    products. This is not a product release gate or population pair scan.
    """
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    from time import perf_counter
    from dataclasses import replace
    def cylinders(solid):
        rows=[]
        for face in solid.shape.Faces():
            ad=BRepAdaptor_Surface(face.wrapped,True)
            if ad.GetType()!=GeomAbs_Cylinder:continue
            c=ad.Cylinder();p=c.Location();d=c.Axis().Direction()
            rows.append({'radius':c.Radius(),'origin':(p.X(),p.Y(),p.Z()),'axis':(d.X(),d.Y(),d.Z())})
        return rows
    def require_radius(rows,r,xy,label):
        matches=[x for x in rows if abs(x['radius']-r)<1e-7 and math.hypot(x['origin'][0]-xy[0],x['origin'][1]-xy[1])<1e-7 and abs(abs(x['axis'][2])-1)<1e-7]
        if not matches:raise AssertionError('Missing actual native cylinder: '+label)
        return matches[0]['radius']
    t=perf_counter();s=BrakeSpec();cases=[]
    for radius in (12.,12.6):
        spec=replace(s,piston_radii=(radius,14.));body=caliper_half(spec,1);p=piston(spec,0);g=piston_gland(spec,0)
        bore=require_radius(cylinders(body),radius+spec.piston_clearance,(-17,83),'piston receiving bore')
        journal=require_radius(cylinders(p),radius,(0,0),'piston outer surface')
        sealrows=cylinders(g.seal)
        inner=require_radius(sealrows,radius,(0,0),'seal contact inner radius')
        groove=require_radius(cylinders(body),g.spec.outer_radius,(-17,83),'body receiving seal groove')
        outer=require_radius(sealrows,g.spec.outer_radius,(0,0),'seal outer radius')
        if abs((bore-journal)-spec.piston_clearance)>1e-7:raise AssertionError('Native piston clearance')
        cases.append({'case':'piston_bore_gland','piston_radius_mm':journal,'receiving_bore_radius_mm':bore,'radial_clearance_mm':bore-journal,'seal_inner_radius_mm':inner,'seal_outer_radius_mm':outer,'native_groove_radius_mm':groove})
    rear=caliper_half(s,-1);rows=cylinders(rear)
    for x in (-25.5,25.5):require_radius(rows,3.25,(x,57.),'external frame mounting bore')
    cases.append({'case':'frame_mount_receivers','native_bore_radius_mm':3.25,'axis_spacing_mm':51.})
    bodyrows=cylinders(caliper_half(s,1));backrows=cylinders(pad(s)['backing'])
    require_radius(bodyrows,1.95,s.retainer,'caliper pad-pin bore');require_radius(backrows,1.95,s.retainer,'pad retention bore')
    retention=pad_pin(s)
    overlap=retention['pin'].shape.intersect(retention['clip'].shape.translate((0,0,retention['clip_z']))).Volume()
    if overlap>1e-7:raise AssertionError('Retention clip overlaps its pin outside declared groove')
    cases.append({'case':'pad_pin_receiver_and_native_retention','receiving_bore_radius_mm':1.95,'pin_radius_mm':1.8,'explicit_pair_overlap_mm3':overlap})
    fastener=tie_fastener();overlap=fastener['bolt'].shape.intersect(fastener['nut'].shape).Volume()
    if overlap>1e-7:raise AssertionError('Native helical engagement overlaps')
    cases.append({'case':'actual_tie_bolt_and_hex_nut','explicit_pair_overlap_mm3':overlap,'engagement_mm':7.,'pitch_mm':.8})
    worst=replace(s,pad_thickness=2.6,rotor_thickness=3.3)
    cases.append({'case':'constructive_pad_stock_clearance_at_maximum_domain','inner_stock_plane_mm':6.7,'maximum_pad_backing_mm':worst.back,'minimum_clearance_mm':6.7-worst.back})
    if 6.7-worst.back<.3:raise AssertionError('Backing leaves its reserved pad lane')
    for invalid in (replace(s,rotor_radius=103.),replace(s,piston_radii=(17.,14.)),replace(s,rotor_vents=25)):
        try:_admit(invalid)
        except ValueError:continue
        raise AssertionError('Unsupported construction domain accepted')
    return {'scope':'constructor-development fixture only; not used in build/edit/export','native_cases':cases,'negative_domains_rejected':3,'passed':True,'seconds':perf_counter()-t}
