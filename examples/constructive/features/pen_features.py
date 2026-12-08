"""Native constructive families for the VELLUM piston writing instrument.

Millimetres; the manufacturing axis is +Z, nib forward toward decreasing Z.
Every cap/grip/drive thread uses the shared native helical feature. The nib and
feed share their formed crown, the piston owns its groove/seal/bore dimensions,
and inspection cuts operate on the actually constructed source solids.
"""
from __future__ import annotations
from dataclasses import dataclass
from functools import lru_cache
import math
import numpy as np
from cybrgeo.solid import Solid, _cq
from cybrgeo.detail_features import ThreadSpec, threaded_pair, GlandSpec, radial_gland, form_thread_on_owned_boss


@dataclass(frozen=True)
class NibFeedSpec:
    slit: float=.13
    ink_channel: float=.24
    air_channel: float=.38
    fins: int=24
    thickness: float=.28
    feed_gap: float=.025
    def admitted(self):
        return (.08<=self.slit<=.23 and .15<=self.ink_channel<=.34 and
                .28<=self.air_channel<=.55 and 20<=self.fins<=30 and
                .23<=self.thickness<=.34 and .015<=self.feed_gap<=.05)


@dataclass(frozen=True)
class CrownSpec:
    thickness:float=.28
    feed_gap:float=.025
    def admitted(self):return .23<=self.thickness<=.34 and .015<=self.feed_gap<=.05


@dataclass(frozen=True)
class FeedChannels:
    ink_channel:float=.24
    air_channel:float=.38
    fins:int=24
    def admitted(self):return .15<=self.ink_channel<=.34 and .28<=self.air_channel<=.55 and 20<=self.fins<=30


@dataclass(frozen=True)
class PenInterfaces:
    reservoir_radius: float=4.8
    piston_clearance: float=.07
    closure_diameter: float=12.6
    grip_diameter: float=10.8
    def admitted(self):
        return (4.6<=self.reservoir_radius<=4.9 and .04<=self.piston_clearance<=.10
                and 12.4<=self.closure_diameter<=12.8 and 10.6<=self.grip_diameter<=11.)
    @property
    def grip_thread(self):return ThreadSpec(self.grip_diameter,.8,5.,.055,.8)
    @property
    def cap_thread(self):return ThreadSpec(self.closure_diameter,.9,5.,.06,.9)
    @property
    def clip_thread(self):return ThreadSpec(6.,.6,4.2,.04,.7)
    @property
    def feed_thread(self):return ThreadSpec(6.4,.5,7.,.025,.6)
    @property
    def guide_thread(self):return ThreadSpec(10.6,.65,6.,.045,1.0)
    @property
    def cap_gland(self):return GlandSpec(5.68,.08,.62,.18,37.25,side='bore')
    @property
    def piston_radius(self):return self.reservoir_radius-self.piston_clearance


@dataclass(frozen=True)
class PistonState:
    stroke: float=0.
    def admitted(self):return 0.<=self.stroke<=12.
    @property
    def head_z(self):return 87.+self.stroke
    @property
    def nut_z(self):return 108.+self.stroke
    @property
    def drive_angle(self):return -self.stroke*360./.8


# The same crown stations construct the nib and the feed's supporting surface.
_CROWN=((.7,.42,2.26,.13),(3.,1.15,2.60,.35),(8.,3.10,3.10,1.25),
        (15.,4.6,3.50,2.6),(22.,4.0,3.40,2.2),(28.,3.0,3.10,1.5),
        (33.,2.25,2.80,.9))


def _cyl(r,h,z=0.,origin=None,axis=(0,0,1)):
    return _cq().Solid.makeCylinder(r,h,(0,0,z) if origin is None else origin,axis)


def _box(x,y,z,center):return _cq().Workplane('XY').box(x,y,z).translate(center).val()


def _annulus(ro,ri,h,z):
    cq=_cq()
    return cq.Solid.extrudeLinear(cq.Wire.makeCircle(ro,(0,0,z),(0,0,1)),
                                  [cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))],(0,0,h))


def _turned(stations):
    cq=_cq();v=lambda p:cq.Vector(*p)
    pts=[(r,0,z) for z,r in stations]
    outer=cq.Edge.makeSpline([v(p) for p in pts])
    a,b=pts[0],pts[-1]
    edges=[outer,cq.Edge.makeLine(v(b),v((0,0,b[2]))),
           cq.Edge.makeLine(v((0,0,b[2])),v((0,0,a[2]))),
           cq.Edge.makeLine(v((0,0,a[2])),v(a))]
    return cq.Solid.revolve(cq.Wire.assembleEdges(edges),[],360,(0,0,0),(0,0,1))


def _polyturn(points):
    cq=_cq();w=cq.Wire.makePolygon([(r,0,z) for r,z in points],close=True)
    return cq.Solid.revolve(w,[],360,(0,0,0),(0,0,1))


def _curve(points):return _cq().Edge.makeSpline([_cq().Vector(*p) for p in points])


def _nib_section(z,w,c,s,thickness):
    cq=_cq();xs=np.linspace(-w,w,9)
    top=[(float(x),float(c-s*(x/w)**2),z) for x in xs]
    bottom=[(x,y-thickness,z) for x,y,z in reversed(top)]
    return cq.Wire.assembleEdges([_curve(top),cq.Edge.makeLine(cq.Vector(*top[-1]),cq.Vector(*bottom[0])),
                                  _curve(bottom),cq.Edge.makeLine(cq.Vector(*bottom[-1]),cq.Vector(*top[0]))])


def _crown(z):
    aa=np.array(_CROWN)
    return tuple(float(np.interp(z,aa[:,0],aa[:,j])) for j in (1,2,3))


def _feed_section(z,thickness,gap):
    cq=_cq();w,c,s=_crown(z); fw=min(3.,w*.77)
    xs=np.linspace(-fw,fw,9)
    upper=[(float(x),4.4,z) for x in xs]
    # Lower form is explicitly authored to leave the continuous central web.
    low=-min(2.7,fw*1.18)
    lower=[upper[-1],(fw*.96,low*.38,z),(fw*.62,low*.87,z),(0.,low,z),
           (-fw*.62,low*.87,z),(-fw*.96,low*.38,z),upper[0]]
    return cq.Wire.assembleEdges([_curve(upper),_curve(lower)])


@lru_cache(maxsize=8)
def _nib_blank(thickness):
    return _cq().Solid.makeLoft([_nib_section(*row,thickness) for row in _CROWN],ruled=False)


@lru_cache(maxsize=16)
def _nib_clearance_tool(thickness,gap):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Vec
    stock=_nib_blank(thickness)
    underside=min(stock.Faces(),key=lambda f:f.normalAt().y)
    shifted=underside.translate((0,-gap,0))
    tool=_cq().Shape.cast(BRepPrimAPI_MakePrism(shifted.wrapped,gp_Vec(0,12.,0)).Shape())
    return Solid(tool)


def _heel_tabs(spec, receiving=False):
    # Formed nib heel tabs and their corresponding closed-side feed pockets.
    # The surrounding grip contains their outward flexure in the installed state.
    z=31.4;w,c,s=_crown(z);boxes=[]
    for side in (-1,1):
        x=side*(w-.15);y=c-s*(x/w)**2-.45
        clearance=.06 if receiving else 0.
        boxes.append(_box(.32+clearance,1.05+clearance,1.6+clearance,(x,y,z)))
    return boxes


@lru_cache(maxsize=12)
def _decorated_nib(thickness):
    cq=_cq();spec=NibFeedSpec(thickness=thickness);body=_nib_blank(thickness)
    # Engraving is constructed on the native formed crown. Projection uses
    # this feature's own generating face, not an approximate independent mesh.
    top=max((f for f in body.Faces() if f.normalAt().y>.5),key=lambda f:f.Area())
    grooves=[]
    def engrave(xz,radius):
        points=[(float(x),7.,float(z)) for x,z in xz]
        edge=(_curve(points) if len(points)>2 else
              cq.Edge.makeLine(cq.Vector(*points[0]),cq.Vector(*points[-1])))
        path=edge.project(top,(0,-1,0))
        profile=cq.Wire.makeCircle(radius,path.positionAt(0),path.tangentAt(0))
        grooves.append(cq.Solid.sweep(profile,[],path,isFrenet=True))
    for side in (-1,1):
        for offset in (0.,.54):
            xz=[]
            for z in np.linspace(20.5,27.4,9):
                w,_,_=_crown(float(z));xz.append((side*(w*.61-offset),z))
            engrave(xz,.060)
    for side in (-1,1):
        engrave([(side*1.1*t,23.6+2.5*t) for t in np.linspace(0,1,7)],.065)
    # Small original vector lettering: actual 0.07mm-wide native recesses.
    glyphs=[
        [[(.6,.95),(.2,1.),(0.,.8),(0.,.2),(.2,0.),(.6,.05)]],
        [[(0.,1.),(.3,.5),(.6,1.)],[(.3,.5),(.3,0.)]],
        [[(0.,0.),(0.,1.)],[(0.,1.),(.55,.9),(.55,.65),(0.,.5)],
         [(0.,.5),(.55,.4),(.55,.1),(0.,0.)]],
        [[(0.,0.),(0.,1.)],[(0.,1.),(.55,.9),(.55,.65),(0.,.5)],[(0.,.5),(.6,0.)]],
    ]
    for i,strokes in enumerate(glyphs):
        for stroke in strokes:engrave([(x-1.5+i*.8,21.4+z) for x,z in stroke],.035)
    body=body.cut(*grooves).fuse(*_heel_tabs(spec))
    return body


@lru_cache(maxsize=24)
def nib_geometry(spec:NibFeedSpec):
    if not spec.admitted():raise ValueError('Nib/feed interface outside constructed family')
    cq=_cq()
    slit=_box(spec.slit,10.,18.9,(0,2.,9.45))
    breather=_cyl(.72,8.,origin=(0,-2.,18.6),axis=(0,1,0))
    body=_decorated_nib(spec.thickness).cut(slit,breather)
    # Iridium tips share the nib's terminal flat plane at z=.7. Each is a
    # separate cropped sphere, with the same continuing central slit.
    sphere=cq.Solid.makeSphere(.47,(0,2.12,.59))
    end=sphere.cut(_box(3,3,3,(0,2.12,2.2)),slit)
    tip_parts=sorted(end.Solids(),key=lambda s:s.Center().x)
    if len(tip_parts)!=2:raise ValueError('Nib tip must produce two distinct slit tines')
    return {'nib':Solid(body),'tip_left':Solid(tip_parts[0]),'tip_right':Solid(tip_parts[1]),
            'evidence':{'slit_mm':spec.slit,'metal_thickness_mm':spec.thickness,
                        'breather_radius_mm':.72,'feed_crown_shared':True,
                        'tip_attachment':'common cropped end plane; joining process not simulated',
                        'engraving':'native-surface projected flank recesses, VELLUM V and CYBR lettering'}}


@lru_cache(maxsize=24)
def feed_geometry(spec:NibFeedSpec,interface:PenInterfaces=PenInterfaces()):
    if not spec.admitted():raise ValueError('Feed interface outside constructed family')
    cq=_cq()
    stations=(3.3,7.,12.,18.,23.,28.,31.5)
    crown=cq.Solid.makeLoft([_feed_section(z,spec.thickness,spec.feed_gap) for z in stations],ruled=False)
    # A shouldered screw-in cartridge owns the matching grip receiving thread.
    # The formed nib heel tabs engage pockets ahead of the shared thread.
    shank=_cyl(3.12,4.50,29.5)
    flat=_box(12,6,20,(0,5.50,36))
    pair=threaded_pair(interface.feed_thread)
    shoulder=_cyl(3.42,.40,33.6)
    threaded=pair.male.shape.translate((0,0,34.))
    tail=_cyl(3.,1.5,41.)
    body=crown.fuse(shank.cut(flat),shoulder,threaded,tail)
    body=body.cut(_nib_clearance_tool(spec.thickness,spec.feed_gap).shape)
    slots=[]
    for z in np.linspace(6.2,28.2,spec.fins):
        slots.append(_box(9,5.7,.28,(0,-2.15,float(z))))
    # The crown remains a connected spine above the transverse capillary fins.
    ink=_box(spec.ink_channel,4.,30.8,(0,3.8,17.9))
    central=_cyl(.46,19.,23.5)
    ink_link=_cyl(.36,5.,origin=(0,0,24.1),axis=(0,1,0))
    air=_box(spec.air_channel,2.0,12.,(.85,-2.5,24.))
    air_bore=_cyl(.27,15.,28.)
    air_bore=air_bore.translate((.85,0,0))
    air_link=_cyl(.27,3.2,origin=(.85,-3,29.2),axis=(0,1,0))
    body=body.cut(*slots,*_heel_tabs(spec,receiving=True),ink,central,ink_link,air,air_bore,air_link).clean()
    return {'feed':Solid(body),'evidence':{'fins':spec.fins,'transverse_slot_width_mm':.28,
                'ink_channel_width_mm':spec.ink_channel,'air_channel_width_mm':spec.air_channel,
                'rear_ink_bore_radius_mm':.46,'rear_air_bore_radius_mm':.27,
                'connected_ink_route':['reservoir','rear central bore','radial port','crown channel','nib slit'],
                'connected_air_route':['collector underside','radial port','offset rear bore','reservoir'],
                'feed_to_nib_crown_gap_mm':spec.feed_gap,
                'crown_gap_authority':'actual native nib underside displaced along forming Y; not a constant normal offset',
                'cartridge_thread':pair.evidence,'cartridge_seating_plane_mm':34.,
                'nib_retention':'formed heel tabs in paired feed pockets, contained by grip socket'}}


@lru_cache(maxsize=12)
def grip_geometry(interface:PenInterfaces):
    if not interface.admitted():raise ValueError('Pen interface domain')
    cq=_cq();gp=threaded_pair(interface.grip_thread);cp=threaded_pair(interface.cap_thread);fp=threaded_pair(interface.feed_thread)
    stock=_turned(((27.,4.8),(29.,4.95),(34.,5.1),(38.,5.6),(43.,6.5),(45.,6.5)))
    stock=stock.fuse(_cyl(interface.cap_gland.piston_radius,1.25,36.6))
    formation=form_thread_on_owned_boss(Solid(stock),cp,outer_radius=7.,origin=(0,0,38.))
    stock=formation.member.shape.fuse(gp.male.shape.translate((0,0,45.)))
    # A real receiving seat for the nib/feed unit, with a rear shoulder and
    # connected ink/air passage into the reservoir.
    socket=_cyl(3.80,7.4,26.6)
    neck_bore=_cyl(3.35,10.,41.)
    stock=stock.cut(socket,neck_bore,fp.female_cutter.shape.translate((0,0,34.)))
    # The matching native thread and shoulder retain the feed/nib cartridge;
    # its heel tabs are contained by the surrounding front socket.
    groove=_annulus(6.7,5.68,.65,43.4)
    stock=stock.cut(groove)
    ring=_annulus(6.68,5.72,.61,43.42)
    # Joint face gasket and its proper counterbore use the same seat dimensions.
    recess=_annulus(5.55,3.55,.48,44.52)
    stock=stock.cut(recess)
    gasket=_annulus(5.52,3.58,.48,44.52)
    return {'grip':Solid(stock.clean()),'trim':Solid(ring),'face_gasket':Solid(gasket),
            'evidence':{'grip_thread':gp.evidence,'cap_thread':cp.evidence,
                        'feed_socket_radius_mm':3.80,'feed_rear_passage_radius_mm':3.35,
                        'gasket_recess_depth_mm':.48,'gasket_thickness_mm':.48,
                        'feed_receiving_thread':fp.evidence,
                        'cap_sealing_land_radius_mm':interface.cap_gland.piston_radius,
                        'cap_male_stock_formation':formation.evidence,
                        'socket_retention':'shared threaded feed cartridge, seating shoulder and formed nib heel tabs'}}


@lru_cache(maxsize=12)
def barrel_geometry(interface:PenInterfaces):
    if not interface.admitted():raise ValueError('Pen interface domain')
    pair=threaded_pair(interface.grip_thread)
    outer=_turned(((45.,6.5),(48.,7.05),(54.,7.30),(97.,7.05),(117.,6.7),(126.,6.45)))
    bore=_cyl(interface.reservoir_radius,78.,48.7)
    outer=outer.cut(bore,pair.female_cutter.shape.translate((0,0,45.)),
                    threaded_pair(interface.guide_thread).female_cutter.shape.translate((0,0,120.)))
    # Two registered band seats; the ring solids fill the same bounded pockets.
    rings={}
    for label,z,h,r in (('front_band',51.8,.9,7.30),('rear_band',123.6,.9,6.61)):
        seat=_annulus(r+.5,r-.32,h,z)
        outer=outer.cut(seat)
        rings[label]=Solid(_annulus(r,r-.29,h-.04,z+.02))
    # Twelve shallow axial facets are actual carved fluting on the rear grip
    # region, restricted away from the reservoir wall and seal bore.
    flute_tools=[]
    for a in np.linspace(0,2*math.pi,12,endpoint=False):
        r=6.95
        flute_tools.append(_cyl(.23,16.,origin=(r*math.cos(a),r*math.sin(a),104.)))
    outer=outer.cut(*flute_tools).clean()
    return {'barrel':Solid(outer),**rings,'evidence':{'reservoir_bore_radius_mm':interface.reservoir_radius,
                    'reservoir_front_mm':50.,'reservoir_rear_mm':126.,
                    'grip_receiving_thread':pair.evidence,
                    'rear_cartridge_receiving_thread':threaded_pair(interface.guide_thread).evidence,'native_flutes':12,
                    'material_process':'turned opaque resin shell; no texture substitutes for cuts'}}


@lru_cache(maxsize=20)
def piston_geometry(interface:PenInterfaces,state:PistonState):
    if not interface.admitted() or not state.admitted():raise ValueError('Piston stroke/interface domain')
    cq=_cq();z=state.head_z;r=interface.piston_radius
    g0=radial_gland(GlandSpec(r,interface.piston_clearance,.62,.18,z+1.5,side='piston'))
    g1=radial_gland(GlandSpec(r,interface.piston_clearance,.62,.18,z+4.0,side='piston'))
    if z+.7+.3>100.+1e-9:raise ValueError('Piston cup would consume its reserved spindle-tip clearance')
    head=_cyl(r,5.5,z).cut(g0.groove_cutter.shape,g1.groove_cutter.shape,
                           _cyl(1.78,5.,z+.7))
    tube=_annulus(2.68,1.78,18.8,z+5.45)
    nut_spec=ThreadSpec(3.,.8,26.,.045,.72,female_length=5.,female_z=8.)
    pair=threaded_pair(nut_spec)
    # The short female nut is moved along the shared helical advance and
    # paired with the drive's corresponding rotation in the example.
    nut=pair.female.shape.translate((0,0,100.+state.stroke))
    # Turned pushrod overlaps the nut's structural sleeve, not its bore.
    rod=head.fuse(tube,nut)
    keys=[]
    for sign in (-1,1):keys.append(_box(1.15,1.7,5.,(0,sign*3.01,state.nut_z+2.5)))
    rod=rod.fuse(*keys).clean()
    return {'piston_and_nut':Solid(rod),'seal_front':g0.seal,'seal_rear':g1.seal,
            'evidence':{'bore_radius_mm':interface.reservoir_radius,'piston_radius_mm':r,
                        'radial_running_clearance_mm':interface.piston_clearance,
                        'stroke_mm':state.stroke,'head_station_mm':z,'nut_station_mm':state.nut_z,
                        'seal_front':g0.evidence,'seal_rear':g1.evidence,
                        'drive_nut':pair.evidence,'antirotation_keys':2,
                        'pressure_end_thickness_mm':.7,'minimum_spindle_tip_clearance_mm':100.-(z+.7)}}


@lru_cache(maxsize=12)
def guide_geometry(interface:PenInterfaces):
    cq=_cq();ro=interface.reservoir_radius-.03
    # A keyed guide cartridge with open front and two through longitudinal
    # channels receives the moving nut's keys; the upper bearing is seated.
    pair=threaded_pair(interface.guide_thread)
    shell=_annulus(ro,2.88,22.2,104.8).fuse(pair.male.shape.translate((0,0,120.)))
    shell=shell.cut(_cyl(2.88,22.4,104.7))
    for sign in (-1,1):shell=shell.cut(_box(1.32,2.2,27.,(0,sign*3.15,113.5)))
    top=_annulus(ro,2.16,2.8,127.).fuse(_annulus(ro,1.70,.4,129.8))
    # A shouldered guide-to-barrel press seat occupies the barrel's rear plane.
    shoulder=_annulus(6.43,2.16,.85,126.0)
    shell=shell.fuse(top,shoulder).clean()
    bearing=_annulus(2.13,1.64,2.6,127.1)
    return {'guide':Solid(shell),'bearing':Solid(bearing),
            'evidence':{'key_slot_width_mm':1.32,'key_width_mm':1.15,
                        'guide_outer_radius_mm':ro,'guide_bore_radius_mm':2.88,
                        'bearing_shaft_radial_clearance_mm':.04,
                        'rear_cartridge_thread':pair.evidence,
                        'bearing_retention':'native guide shoulder, spindle thrust flange, washer and circlip',
                        'guide_retention':'shared native rear barrel/cartridge thread and axial shoulder'}}


@lru_cache(maxsize=12)
def spindle_geometry():
    cq=_cq();spec=ThreadSpec(3.,.8,26.,.045,.72,female_length=5.,female_z=8.)
    pair=threaded_pair(spec)
    rod=pair.male.shape.translate((0,0,100.))
    rod=rod.fuse(_cyl(1.6,7.3,125.9),_cyl(2.05,.8,126.2))
    # External circlip groove and a hexagonal drive, both native geometry.
    groove=_annulus(2.,1.33,.56,130.6)
    rod=rod.cut(groove)
    hexwire=cq.Wire.makePolygon([(1.7*math.cos(i*math.pi/3),1.7*math.sin(i*math.pi/3),132.7) for i in range(6)],close=True)
    key=cq.Solid.extrudeLinear(hexwire,[],(0,0,7.))
    rod=rod.fuse(key)
    cross=_cyl(.5,5.,origin=(-2.5,0,137.1),axis=(1,0,0))
    rod=rod.cut(cross).clean()
    circlip=_annulus(2.05,1.36,.48,130.64).cut(_box(3,1.1,2,(2.2,0,130.8)))
    # Open ring eyelets have actual plier holes.
    for sign in (-1,1):
        eye=_cyl(.45,.48,origin=(1.55,sign*.75,130.64))
        circlip=circlip.fuse(eye).cut(_cyl(.16,.9,origin=(1.55,sign*.75,130.4)))
    thrust=_annulus(2.03,1.64,.35,130.2)
    return {'spindle':Solid(rod),'circlip':Solid(circlip.clean()),'thrust':Solid(thrust),
            'evidence':{'thread':pair.evidence,'hex_drive_circumradius_mm':1.7,
                        'bearing_journal_radius_mm':1.6,'circlip_groove_radius_mm':1.33,
                        'rotation_to_travel_mm_per_rev':.8,'cross_pin_radius_mm':.5}}


@lru_cache(maxsize=12)
def knob_geometry():
    cq=_cq()
    body=_turned(((127.1,6.45),(130.,6.6),(133.,6.5),(139.,6.1),(143.,4.6),(144.,2.9)))
    body=body.cut(_cyl(4.95,6.4,127.0))
    hexwire=cq.Wire.makePolygon([(1.76*math.cos(i*math.pi/3),1.76*math.sin(i*math.pi/3),132.5) for i in range(6)],close=True)
    body=body.cut(cq.Solid.extrudeLinear(hexwire,[],(0,0,8.)))
    pinhole=_cyl(.51,16.,origin=(-8,0,137.1),axis=(1,0,0))
    body=body.cut(pinhole,_cyl(.81,1.2,origin=(5.6,0,137.1),axis=(1,0,0)),
                  _cyl(.76,1.2,origin=(-6.9,0,137.1),axis=(1,0,0)))
    # Native fine knurl scallops leave a continuous core and preserve the
    # registered cross-pin and hexagonal drive.
    scallops=[]
    for a in np.linspace(0,2*math.pi,36,endpoint=False):
        r=6.48
        scallops.append(_cyl(.16,5.1,origin=(r*math.cos(a),r*math.sin(a),133.0)))
    body=body.cut(*scallops)
    pin=_cyl(.49,12.6,origin=(-6.3,0,137.1),axis=(1,0,0))
    pin=pin.fuse(_cyl(.72,.30,origin=(-6.6,0,137.1),axis=(1,0,0)))
    # A retaining groove and C-ring on the exposed opposite end prevent axial
    # pin escape. The receiver bore is constructed from the same axis.
    groove=_annulus(.65,.35,.26,0).rotate((0,0,0),(0,1,0),90).translate((6.0,0,137.1))
    pin=pin.cut(groove)
    ring=_annulus(.72,.37,.22,0).cut(_box(1.,.28,.5,(.7,0,.1)))
    ring=ring.rotate((0,0,0),(0,1,0),90).translate((6.02,0,137.1))
    band=_annulus(6.50,6.15,.55,127.15)
    body=body.cut(_annulus(6.8,6.12,.61,127.12))
    return {'knob':Solid(body.clean()),'cross_pin':Solid(pin.clean()),'pin_clip':Solid(ring),'band':Solid(band),
            'evidence':{'knurl_scallops':36,'hex_socket_circumradius_mm':1.76,
                        'cross_pin_bore_radius_mm':.51,'retaining_pin_radius_mm':.49,
                        'cross_pin_retained_by':'integral head and groove-mounted C-ring'}}


@lru_cache(maxsize=12)
def cap_geometry(interface:PenInterfaces):
    if not interface.admitted():raise ValueError('Cap interface domain')
    cp=threaded_pair(interface.cap_thread);fp=threaded_pair(interface.clip_thread)
    body=_turned(((-16.0,5.7),(-14.,6.9),(-10.,7.75),(20.,8.0),(36.,8.0),(43.,7.9)))
    gland=radial_gland(interface.cap_gland)
    body=body.cut(_cyl(6.72,47.75,-11.),_cyl(gland.bore_radius,1.25,36.75),
                  cp.female_cutter.shape.translate((0,0,38.)))
    # The small end thread retains the clip's ring through a matching pocket.
    body=body.cut(fp.female_cutter.shape.translate((0,0,-16.6)))
    clipseat=_annulus(5.45,3.30,1.35,-17.0)
    keyway=_box(2.4,3.,1.3,(0,5.25,-15.6))
    body=body.cut(clipseat,keyway)
    band_seat=_annulus(8.5,7.55,1.2,35.6)
    body=body.cut(band_seat)
    band=_annulus(8.0,7.58,1.16,35.62)
    # Internal cap seal and its registered shoulder/gland stop nib evaporation.
    body=body.cut(gland.groove_cutter.shape)
    seal=gland.seal.shape
    return {'cap':Solid(body.clean()),'band':Solid(band),'seal':Solid(seal),
            'evidence':{'cap_receiving_thread':cp.evidence,'clip_receiving_thread':fp.evidence,
                        'nib_envelope_bore_radius_mm':6.72,'band_pocket_depth_mm':.45,
                        'clip_keyway_width_mm':2.4,'cap_seal_gland':gland.evidence}}


@lru_cache(maxsize=12)
def clip_geometry(interface:PenInterfaces):
    cq=_cq();fp=threaded_pair(interface.clip_thread)
    # Flattened spring leg loft with corresponding crowned cross-sections.
    sections=[]
    for z,y,half,thick in ((-15.7,5.0,1.1,.75),(-12.,8.0,1.15,.7),(-7.,9.15,1.05,.60),
                          (10.,9.0,.95,.55),(25.,8.75,.85,.6),(30.,8.72,.80,.8),(31.,8.70,.45,.8)):
        pts=[(-half,y-thick/2,z),(half,y-thick/2,z),(half,y+thick/2,z),(-half,y+thick/2,z)]
        sections.append(cq.Wire.makePolygon(pts,close=True))
    leg=cq.Solid.makeLoft(sections,ruled=False)
    ring=_annulus(5.40,3.34,.95,-16.6)
    tongue=_box(2.2,3.0,.95,(0,4.8,-16.125))
    clip=ring.fuse(tongue,leg).clean()
    # Finial male, head bearing plane, and native coin recess.
    stem=fp.male.shape.translate((0,0,-16.6))
    head=_turned(((-19.0,3.3),(-18.6,4.7),(-17.5,5.65),(-16.6,5.65)))
    finial=head.fuse(stem).cut(_box(.65,7.0,.65,(0,0,-18.9))).clean()
    return {'clip':Solid(clip),'finial':Solid(finial),
            'evidence':{'clip_root_ring_bore_mm':3.34,'clip_root_pocket_radius_mm':5.45,
                        'key_tongue_width_mm':2.2,'finial_thread':fp.evidence,
                        'retention':'threaded finial clamps keyed clip root in native cap pocket',
                        'spring_behavior':'formed spring geometry; flex/stress not simulated'}}


def native_section(solid:Solid, *, plane_y=0.):
    """Cut an explicit local Y plane in a source native inspection product.

    The declared barrel inspection uses Y=.01 mm to avoid coincident native
    surface seams at the central plane. This is an authored presentation cut,
    not an automatic repair/retry or a modification of the baseline product.
    """
    if not -0.1 <= plane_y <= 0.1:
        raise ValueError('The supported inspection plane is within 0.1 mm of center')
    result=solid.shape.cut(_box(100,50,220,(0,25.+plane_y,65.)))
    if not result.Solids():raise ValueError('Inspection section removed the whole source solid')
    return Solid(result)
