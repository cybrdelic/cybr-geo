"""AURIS: compound-shell, captured-cushion and retained-yoke native families."""
from dataclasses import dataclass,asdict
from functools import lru_cache
from math import sin,cos,pi,isfinite,sqrt
from cybrgeo.solid import Solid,_cq
from cybrgeo.detail_features import ThreadSpec,threaded_pair,socket_bolt,washer,_Work

@dataclass(frozen=True)
class CupSpec:
    wall:float=2.2
    vent_rows:int=5
    def admitted(self):
        return isfinite(self.wall) and 1.8<=self.wall<=2.6 and type(self.vent_rows) is int and self.vent_rows in (5,7)
    def __post_init__(self):
        if not self.admitted():raise ValueError('Cup wall1.8..2.6mm; vent rows5/7')

@dataclass(frozen=True)
class CushionSpec:
    depth:float=24.
    def admitted(self):return isfinite(self.depth) and 21.<=self.depth<=27.
    def __post_init__(self):
        if not self.admitted():raise ValueError('Cushion envelope depth21..27mm')

@dataclass(frozen=True)
class FitSpec:
    cup_center_x:float=79.
    cup_center_z:float=76.
    swivel:float=0.
    def admitted(self):return self.cup_center_x==79. and self.cup_center_z==76. and isfinite(self.swivel) and -6.<=self.swivel<=6.
    def __post_init__(self):
        if not self.admitted():raise ValueError('Qualified79mm half-width,76mm cup height and±6° swivel')

@dataclass(frozen=True)
class ClampInterface:
    thread_origin:float
    engagement:float=2.2
    head_seat:float=-2.
    bore_radius:float=1.4
    head_radius:float=2.
    head_height:float=1.1
    @property
    def grip(self):return self.thread_origin-self.engagement-self.head_seat
    @property
    def thread_entry(self):return self.thread_origin-self.engagement

@dataclass(frozen=True)
class SwivelInterface:
    axis_z:float=10.
    thread_origin:float=33.5
    engagement:float=3.
    boss_end:float=40.
    inner_thrust:float=.15
    yoke_width:float=4.
    outer_washer:float=.6
    bore_radius:float=1.7
    @property
    def yoke_inner(self):return self.boss_end+self.inner_thrust
    @property
    def yoke_outer(self):return self.yoke_inner+self.yoke_width
    @property
    def head_seat(self):return self.yoke_outer+self.outer_washer
    @property
    def screw_grip(self):return self.head_seat-self.thread_origin-self.engagement

@dataclass(frozen=True)
class FeedthroughInterface:
    centers:tuple=(-3.,3.)
    axis_z:float=10.
    inner_y:float=-43.
    seat_y:float=-50.
    barrel_radius:float=1.30
    pin_radius:float=.5
    boss_radius:float=2.2
    flange_radius:float=2.
    flange_thickness:float=.6
    @property
    def insertion(self):return self.inner_y-self.seat_y

@dataclass(frozen=True)
class CushionCaptureInterface:
    lip_outer:tuple=(35.7,46.7)
    lip_inner:tuple=(34.7,45.7)
    neck_outer:tuple=(35.4,46.4)
    neck_inner:tuple=(35.,46.)
    radial_clearance:float=.1
    lip_bottom:float=-1.6
    lip_top:float=-.7
    groove_top_clearance:float=.15
    root_z:float=-3.

@dataclass(frozen=True)
class DriverSeatInterface:
    radius:float=31.
    aperture:float=23.7
    support_inner:float=25.2
    basket_plane:float=1.5
    diaphragm_plane:float=1.2

@dataclass(frozen=True)
class DriverStackInterface:
    """Axial authority for the diaphragm former, forward cap and central pole.

    The cap's entire envelope is in front of the former rim. The pole begins
    behind that rim by a positive declared axial reservation. This prevents a
    reversed cap from entering the pole while preserving the diaphragm seat.
    """
    former_inner_radius:float=7.35
    former_wall:float=.20
    former_front:float=5.5
    former_rear:float=11.
    pole_radius:float=7.2
    pole_front:float=7.
    pole_rear:float=15.
    cap_rise:float=2.5
    cap_wall:float=.15
    def __post_init__(self):
        if not (self.former_inner_radius>self.pole_radius>0 and
                self.former_rear>self.pole_front>self.former_front and
                self.pole_rear>self.former_rear and
                0<self.cap_wall<self.cap_rise<self.former_front):
            raise ValueError('Driver cap must stay forward of its rim and central pole')
    @property
    def cap_center(self):return self.former_front-self.cap_rise
    @property
    def cap_pole_axial_reservation(self):return self.pole_front-self.former_front


@dataclass(frozen=True)
class BandInterface:
    world_x:float=89.
    pin_z:float=151.
    travel:float=6.
    tongue_half_width:float=7.
    side_thrust:float=.2
    ear_outer:float=11.
    slot_top:float=165.
    shoe_bottom:float=145.
    shoe_top:float=168.
    @property
    def ear_inner(self):return self.tongue_half_width+self.side_thrust

HOUSING_CLAMP=ClampInterface(3.2)
DRIVER_CLAMP=ClampInterface(5.8)
SWIVEL=SwivelInterface()
FEEDTHROUGH=FeedthroughInterface()
DRIVER_SEAT=DriverSeatInterface()
DRIVER_STACK=DriverStackInterface()
PAD_CAPTURE=CushionCaptureInterface()
BAND=BandInterface()

HOUSING_SCREWS=((-25.,-29.),(25.,-29.),(-25.,29.),(25.,29.))
DRIVER_SCREWS=tuple((28.3*cos(2*pi*i/3),28.3*sin(2*pi*i/3)) for i in range(3))

def frame(shape,origin,axis=(0,0,1),radial=(1,0,0)):
    cq=_cq();return shape.moved(cq.Plane(origin=origin,xDir=radial,normal=axis).location)
def cyl(r,h,z=0.,x=0.,y=0.):return _cq().Solid.makeCylinder(r,h,(x,y,z))
def ring(ro,ri,h,z=0.):
    cq=_cq();return cq.Solid.extrudeLinear(cq.Wire.makeCircle(ro,(0,0,z),(0,0,1)),[cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))],(0,0,h))
def ellipse(rx,ry,z=0.):return _cq().Workplane('XY',origin=(0,0,z)).ellipse(rx,ry).val()
def elliptical_ring(rx,ry,ix,iy,h,z):return _cq().Solid.extrudeLinear(ellipse(rx,ry,z),[ellipse(ix,iy,z)],(0,0,h))
def loft(stations):return _cq().Solid.makeLoft([ellipse(rx,ry,z) for z,rx,ry in stations],False)
def lathe(points):return _cq().Workplane('XZ').polyline(points).close().revolve(360,(0,0),(0,1)).val()
def capsule(a,b,r,h,z=0.):
    return (_cq().Workplane('XY',origin=(0,0,z)).moveTo(r,a).lineTo(r,b).threePointArc((0,b+r),(-r,b))
            .lineTo(-r,a).threePointArc((0,a-r),(r,a)).close().extrude(h).val())
def pipe(points,r,return_edge=False):
    cq=_cq();edge=cq.Edge.makeSpline([cq.Vector(*p) for p in points]);path=cq.Wire.assembleEdges([edge]);normal=edge.tangentAt(0)
    wire=cq.Wire.makeCircle(r,edge.startPoint(),normal)
    native=cq.Solid.sweep(wire,[],path,True,False)
    return (native,edge) if return_edge else native

def bezier_pipe(segments,r):
    # One native C1 cubic chain: convex control hulls keep the coil exit inside
    # its annular clearance before the route passes axially below the magnet.
    from OCP.TColgp import TColgp_Array1OfPnt
    from OCP.TColStd import TColStd_Array1OfReal,TColStd_Array1OfInteger
    from OCP.Geom import Geom_BSplineCurve
    from OCP.gp import gp_Pnt
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    cq=_cq();points=[segments[0][0]]
    for segment in segments:points.extend(segment[1:])
    poles=TColgp_Array1OfPnt(1,len(points))
    for i,p in enumerate(points,1):poles.SetValue(i,gp_Pnt(*p))
    knots=TColStd_Array1OfReal(1,len(segments)+1)
    mult=TColStd_Array1OfInteger(1,len(segments)+1)
    for i in range(len(segments)+1):
        knots.SetValue(i+1,float(i));mult.SetValue(i+1,4 if i in (0,len(segments)) else 3)
    edge=cq.Edge(BRepBuilderAPI_MakeEdge(Geom_BSplineCurve(poles,knots,mult,3,False)).Edge())
    native=cq.Solid.sweep(cq.Wire.makeCircle(r,edge.startPoint(),edge.tangentAt(0)),[],cq.Wire.assembleEdges([edge]),True,False)
    return native,edge

@lru_cache(maxsize=4)
def hardware():
    s=ThreadSpec(2.5,.45,2.2,.05,wall=1.0);p=threaded_pair(s)
    pivot=ThreadSpec(3.,.5,3.,.06,wall=1.1)
    return {'spec':s,'pair':p,'shell_bolt':socket_bolt(s,grip=HOUSING_CLAMP.grip,head_radius=HOUSING_CLAMP.head_radius,head_height=HOUSING_CLAMP.head_height,socket_flat=1.5),
        'driver_bolt':socket_bolt(s,grip=DRIVER_CLAMP.grip,head_radius=DRIVER_CLAMP.head_radius,head_height=DRIVER_CLAMP.head_height,socket_flat=1.5),
        'pivot_spec':pivot,'pivot_pair':threaded_pair(pivot),
        'pivot_bolt':socket_bolt(pivot,grip=SWIVEL.screw_grip,head_radius=3.,head_height=1.6,socket_flat=2.),
        'band_bolt':socket_bolt(pivot,grip=23.2,head_radius=3.,head_height=1.6,socket_flat=2.)}

@lru_cache(maxsize=16)
def cup_geometry(s=CupSpec()):
    cq=_cq();w=_Work(24);h=hardware()
    outer=[(0,36,47),(2,37.25,48.25),(5,38,49),(9,37.8,48.7),(14,36.3,47.0),
           (19,32.9,43.4),(23,27.8,37.5),(26,20.2,29.0),(27,15,24)]
    inner=[(-1,36-s.wall,47-s.wall),(4,38-s.wall,49-s.wall),(12,38-s.wall,48-s.wall),(19,31,40),(23,23,31)]
    shell=w.call('sculpted exterior and paired received cavity',lambda:loft(outer).cut(loft(inner)))
    bosses=[cyl(3.6,8,0,x,y) for x,y in HOUSING_SCREWS]
    pivots=[frame(cyl(4.5,SWIVEL.boss_end-33.),(side*33.,0,SWIVEL.axis_z),(side,0,0),(0,1,0)) for side in (-1,1)]
    feedthrough_bosses=[frame(cyl(FEEDTHROUGH.boss_radius,FEEDTHROUGH.insertion),
        (x,FEEDTHROUGH.inner_y,FEEDTHROUGH.axis_z),(0,-1,0)) for x in FEEDTHROUGH.centers]
    stock=w.call('owned receiver swivel and feedthrough boss stock',lambda:shell.fuse(*bosses,*pivots,*feedthrough_bosses))
    tools=[frame(h['pair'].female_cutter.shape,(x,y,HOUSING_CLAMP.thread_origin),(0,0,-1)) for x,y in HOUSING_SCREWS]
    tools.extend(cyl(HOUSING_CLAMP.bore_radius,HOUSING_CLAMP.grip+.2,HOUSING_CLAMP.head_seat-.1,x,y) for x,y in HOUSING_SCREWS)
    for side in (-1,1):
        tools.append(frame(h['pivot_pair'].female_cutter.shape,(side*SWIVEL.thread_origin,0,SWIVEL.axis_z),(side,0,0),(0,1,0)))
        tools.append(frame(cyl(SWIVEL.bore_radius,SWIVEL.boss_end-SWIVEL.thread_origin-SWIVEL.engagement+.1),(side*(SWIVEL.thread_origin+SWIVEL.engagement),0,SWIVEL.axis_z),(side,0,0),(0,1,0)))
    vents=[]
    for row in range(s.vent_rows):
        yy=(row-(s.vent_rows-1)/2)*4.7
        for xx in (-7.5,0.,7.5):
            if (xx/12)**2+(yy/20)**2<.90:
                vents.append(frame(capsule(-1.0,1.0,.65,7.,21.),(xx,yy,0)))
    tools.extend(vents)
    for xx in FEEDTHROUGH.centers:tools.append(frame(cyl(FEEDTHROUGH.barrel_radius,FEEDTHROUGH.insertion+.2),
        (xx,FEEDTHROUGH.inner_y+.1,FEEDTHROUGH.axis_z),(0,-1,0)))
    body=w.call('shared threaded receivers acoustic vents and terminal bores',lambda:Solid(stock.cut(*tools)))
    bolts=tuple(Solid(frame(h['shell_bolt'].shape,(x,y,HOUSING_CLAMP.thread_origin),(0,0,-1))) for x,y in HOUSING_SCREWS)
    return {'shell':body,**{f'shell_screw_{i}':b for i,b in enumerate(bolts)},'evidence':{
        **w.evidence(),'constructor':'sculpted hollow earcup with owned receivers','wall_parameter_mm':s.wall,
        'wall_scope':'paired ellipse profile offsets, not a global normal-thickness guarantee',
        'vent_rows':s.vent_rows,'native_vent_slots':len(vents),'housing_screw_centers_mm':HOUSING_SCREWS,
        'pivot_receiver_axis':'local X, y0 z10','external_electrical_boundary':'two insulated terminals per earcup',
        'native_shell_solids':body.solid_count}}

@lru_cache(maxsize=4)
def baffle_geometry():
    cq=_cq();w=_Work(14)
    blank=cq.Solid.extrudeLinear(ellipse(36.2,47.2,-2.),[],(0,0,2.))
    blank=blank.fuse(ring(DRIVER_SEAT.radius,DRIVER_SEAT.support_inner,DRIVER_SEAT.basket_plane),
                     ring(DRIVER_SEAT.support_inner,DRIVER_SEAT.aperture,DRIVER_SEAT.diaphragm_plane))
    p=PAD_CAPTURE;c=p.radial_clearance
    tools=[cyl(DRIVER_SEAT.aperture,2.4,-2.2),
        elliptical_ring(p.lip_outer[0]+c,p.lip_outer[1]+c,p.lip_inner[0]-c,p.lip_inner[1]-c,
            p.lip_top-p.lip_bottom+p.groove_top_clearance,p.lip_bottom),
        elliptical_ring(p.neck_outer[0]+c,p.neck_outer[1]+c,p.neck_inner[0]-c,p.neck_inner[1]-c,.7,-2.2)]
    for x,y in (*HOUSING_SCREWS,*DRIVER_SCREWS):tools.append(cyl(1.4,3.9,-2.2,x,y))
    tools.append(ring(24.3,23.4,.55,-1.65))
    baffle=w.call('received cushion bead dust-screen edge and shared screw apertures',lambda:Solid(blank.cut(*tools)))
    holes=[]
    for row in range(-10,11):
        for col in range(-10,11):
            x=(col+.5*(row%2))*2.25;y=row*2.25*sqrt(3)/2
            if x*x+y*y<22.4**2:holes.append(cq.Wire.makeCircle(.67,(x,y,-1.5),(0,0,1)))
    screen=w.call('native perforated dust screen with captured edge',lambda:Solid(cq.Solid.extrudeLinear(
        cq.Wire.makeCircle(24.15,(0,0,-1.5),(0,0,1)),holes,(0,0,.15))))
    return {'baffle':baffle,'dust_screen':screen,'evidence':{**w.evidence(),'native_screen_holes':len(holes),
        'screen_thickness_mm':.15,'screen_edge_groove_z_mm':[-1.65,-1.10],
        'pad_entry_radial_band_mm':[34.9,35.5],'pad_capture_band_mm':[34.6,35.8],
        'assembly':'Installed flexible screen and cushion bead; insertion deformation is not simulated'}}

@lru_cache(maxsize=8)
def cushion_geometry(s=CushionSpec()):
    w=_Work(12);d=s.depth
    outer=[(-d,31.5,39),(-d+1.5,34,43),(-d*.7,37,47),(-8,38,49),(-3,35.8,46.8)]
    inner=[(-d-.1,25.2,32.8),(-d+1.5,25,32.5),(-d*.7,24.5,32),(-8,23.5,33),(-2.9,25,35)]
    total=w.call('sculpted annular cushion envelope',lambda:loft(outer).cut(loft(inner)))
    foamout=[(z+.5 if i==0 else z-.5 if i==len(outer)-1 else z,rx-.55,ry-.55) for i,(z,rx,ry) in enumerate(outer)]
    foamin=[(z-.6 if i==0 else z+.6 if i==len(inner)-1 else z,rx+.55,ry+.55) for i,(z,rx,ry) in enumerate(inner)]
    foam=w.call('received cushion foam volume',lambda:Solid(loft(foamout).cut(loft(foamin))))
    p=PAD_CAPTURE
    bead=elliptical_ring(*p.neck_outer,*p.neck_inner,p.lip_bottom-p.root_z,p.root_z).fuse(
        elliptical_ring(*p.lip_outer,*p.lip_inner,p.lip_top-p.lip_bottom,p.lip_bottom))
    seam=w.call('native perimeter seam welt',lambda:Solid(elliptical_ring(37.05,47.05,36.8,46.8,.28,-d*.7)))
    reliefs=[cyl(clamp.head_radius+.15,clamp.head_height+.2,clamp.head_seat-clamp.head_height-.1,x,y)
        for clamp,centers in ((HOUSING_CLAMP,HOUSING_SCREWS),(DRIVER_CLAMP,DRIVER_SCREWS)) for x,y in centers]
    cover=w.call('native cover skin with captured bead welt seat and shared screw-head reliefs',
        lambda:Solid(total.cut(foam.shape,seam.shape).fuse(bead).cut(*reliefs)))
    return {'cover':cover,'foam':foam,'seam':seam,'evidence':{**w.evidence(),'depth_mm':d,
        'cover_nominal_profile_offset_mm':.55,'captured_bead_lip_mm':.3,'screw_head_radial_relief_mm':.15,
        'assembly_access':'Remove the flexible captured pad to access shell and driver clamp screws',
        'construction':'paired annular loft envelope with separate foam and native undercut cover bead',
        'not_qualified':['foam pressure','leather strain','snap insertion force','acoustic seal']}}

@lru_cache(maxsize=4)
def driver_dust_cap(stack=DRIVER_STACK):
    cq=_cq();r=stack.former_inner_radius;z=stack.cap_center;h=stack.former_front;t=stack.cap_wall
    return Solid(cq.Workplane('XZ').moveTo(0,z)
        .threePointArc((r*.7075,z+stack.cap_rise*.2),(r,h)).lineTo(r,h-t)
        .threePointArc((r*.7075,z+stack.cap_rise*.2-t),(0,z-t)).close().revolve().val())


@lru_cache(maxsize=4)
def driver_pole(stack=DRIVER_STACK):
    return Solid(cyl(stack.pole_radius,stack.pole_rear-stack.pole_front,stack.pole_front)
        .fuse(cyl(18.7,.6,stack.pole_rear-.6)))


@lru_cache(maxsize=4)
def driver_geometry():
    cq=_cq();w=_Work(26);h=hardware()
    front=ring(DRIVER_SEAT.radius,24.5,1.5,DRIVER_SEAT.basket_plane);back=cyl(19.,2.,15.)
    webs=[]
    for i in range(6):
        web=cq.Workplane('XZ',origin=(0,1.4,0)).polyline([(25,3),(30,3),(20,15.1),(16,15.1)]).close().extrude(2.8).val()
        webs.append(web.rotate((0,0,0),(0,0,1),i*60))
    bosses=[cyl(2.8,4.5,1.5,x,y) for x,y in DRIVER_SCREWS]
    stock=w.call('driver basket spokes seat and threaded receiver stock',lambda:front.fuse(back,*webs,*bosses))
    cuts=[frame(h['pair'].female_cutter.shape,(x,y,DRIVER_CLAMP.thread_origin),(0,0,-1)) for x,y in DRIVER_SCREWS]
    cuts.extend(cyl(DRIVER_CLAMP.bore_radius,DRIVER_CLAMP.grip+.2,DRIVER_CLAMP.head_seat-.1,x,y) for x,y in DRIVER_SCREWS)
    basket=w.call('received shared driver clamp threads',lambda:Solid(stock.cut(*cuts)))
    stack=DRIVER_STACK;ri=stack.former_inner_radius;ro=ri+stack.former_wall
    p=[(ri,stack.former_front),(ri,stack.former_rear),(ro,stack.former_rear),(ro,stack.former_front),(9,stack.former_front),(16,4.0),
       (21,2.2),(22,1.7),(22.6,2.0),(23.2,1.55),(23.8,1.8),(24.2,1.5),(25,1.5),
       (25,1.2),(24.2,1.2),(23.8,1.5),(23.2,1.25),(22.6,1.7),(22,1.4),(21,1.9),(16,3.7),(9,5.2),(ri,5.2)]
    diaphragm=w.call('corrugated annular diaphragm and integral former',lambda:Solid(lathe(p)))
    cap=w.call('forward formed central dust cap from shared driver-stack authority',
        lambda:driver_dust_cap(stack))
    pole=w.call('central pole with back seating flange',lambda:driver_pole(stack))
    magnet=w.call('annular magnet with voice coil gap',lambda:Solid(ring(16.,8.5,6.4,8.)))
    top_plate=w.call('annular return plate received on magnet',lambda:Solid(ring(16.,8.35,.8,7.2)))
    resin=w.call('coil former bonding layer',lambda:Solid(ring(7.71,7.55,3.,7.)))
    helix=cq.Wire.makeHelix(.25,3.,7.8).translate((0,0,7.))
    start=helix.Edges()[0].startPoint();tangent=helix.Edges()[0].tangentAt(0)
    coil=w.call('continuous twelve-turn copper voice coil',lambda:Solid(cq.Solid.sweep(cq.Wire.makeCircle(.09,start,tangent),[],helix,True,False)))
    from cybrgeo.sweep_display import round_sweep_display
    displays={'voice_coil':round_sweep_display(helix.Edges()[0],.09,segment_length=.5,sides=64,max_segments=2048)}
    terminals={};leads={}
    for i,x in enumerate(FEEDTHROUGH.centers):
        terminal=frame(ring(FEEDTHROUGH.barrel_radius,FEEDTHROUGH.pin_radius,FEEDTHROUGH.insertion).fuse(
            ring(FEEDTHROUGH.flange_radius,FEEDTHROUGH.pin_radius,FEEDTHROUGH.flange_thickness,FEEDTHROUGH.insertion)),
            (x,FEEDTHROUGH.inner_y,FEEDTHROUGH.axis_z),(0,-1,0))
        pin=frame(cyl(FEEDTHROUGH.pin_radius,FEEDTHROUGH.insertion+1.),(x,FEEDTHROUGH.inner_y,FEEDTHROUGH.axis_z),(0,-1,0))
        terminals[f'insulator_{i}']=Solid(terminal);terminals[f'input_pin_{i}']=Solid(pin)
        cp=helix.Edges()[0].startPoint() if i==0 else helix.Edges()[-1].endPoint()
        sign=-1 if i==0 else 1
        a=(8.08,sign*.35,cp.z-.3);b=(8.08,sign*.35,6.45)
        c=(9.,-1.2-i*.7,6.05);d=(18.,-20.-i*2.,8.);e=(x,-35.,10.)
        segments=[
            [(cp.x,cp.y,cp.z),(8.04,sign*.15,cp.z),(8.08,sign*.35,cp.z-.1),a],
            [a,(a[0],a[1],a[2]+(b[2]-a[2])/3),(b[0],b[1],a[2]+2*(b[2]-a[2])/3),b],
            [b,(8.08,sign*.35,6.05),(8.5,-.5-i*.7,6.05),c],
            [c,(11.,-4.-i*.7,6.05),(18.,-14.-i*2.,8.),d],
            [d,(18.,-26.-i*2.,8.),(x,-31.,10.),e],
            [e,(x,-37.7,10.),(x,-40.3,10.),(x,FEEDTHROUGH.inner_y,FEEDTHROUGH.axis_z)]]
        native,edge=w.call('continuous coil lead through annular gap to input terminal',lambda seg=segments:bezier_pipe(seg,.09))
        leads[f'lead_{i}']=Solid(native)
        displays[f'lead_{i}']=round_sweep_display(edge,.09,segment_length=.075,sides=64,reference_axis=(1,0,1),max_segments=2048)
    bolts={f'driver_screw_{i}':Solid(frame(h['driver_bolt'].shape,(x,y,DRIVER_CLAMP.thread_origin),(0,0,-1))) for i,(x,y) in enumerate(DRIVER_SCREWS)}
    return {'basket':basket,'diaphragm':diaphragm,'dust_cap':cap,'pole':pole,'magnet':magnet,'return_plate':top_plate,
        'bonding_layer':resin,'voice_coil':coil,**terminals,**leads,**bolts,'display':displays,'evidence':{
        **w.evidence(),'diaphragm_outer_diameter_mm':50.,'native_voice_coil_turns':12,'coil_wire_diameter_mm':.18,
        'driver_stack_authority':asdict(stack),'cap_pole_axial_reservation_mm':stack.cap_pole_axial_reservation,
        'radial_pole_to_coil_clearance_mm':.51,'radial_coil_to_return_clearance_mm':.46,
        'driver_fastening_authority':'Shared2.5mm helical pair and received basket posts',
        'electrical_boundary':'Two external input pins per earcup; actual copper lead paths connect to voice coil',
        'feedthrough_joint':'Shouldered ceramic barrels seated on planar shell bosses; nominal-contact ceramic/shell and copper/ceramic bonded joints',
        'bond_process_scope':'Geometry represents installed bonded joints; bond chemistry, dielectric rating and pullout strength are unqualified',
        'not_qualified':['frequency response','impedance','magnetic force','excursion','power dissipation','acoustic damping']}}

@lru_cache(maxsize=4)
def yoke_geometry():
    cq=_cq();w=_Work(20);h=hardware()
    xi=SWIVEL.yoke_inner;xo=SWIVEL.yoke_outer
    # Continuous tangent bends replace the faceted polygon at the cup crown.
    # Straight receiver legs and the terminal tongue retain their shared seats.
    edges=[]
    def line(a,b):edges.append(cq.Edge.makeLine(cq.Vector(a[0],a[1],7.),cq.Vector(b[0],b[1],7.)))
    def bez(points):edges.append(cq.Edge.makeBezier([cq.Vector(x,y,7.) for x,y in points]))
    line((-xo,-1),(-xo,35))
    bez([(-xo,35),(-xo,53),(-24,61),(-7,61)])
    line((-7,61),(-7,82));line((-7,82),(7,82));line((7,82),(7,61))
    bez([(7,61),(24,61),(xo,53),(xo,35)])
    line((xo,35),(xo,-1));line((xo,-1),(xi,-1));line((xi,-1),(xi,35))
    bez([(xi,35),(xi,49),(22,56),(5,56)])
    line((5,56),(-5,56))
    bez([(-5,56),(-22,56),(-xi,49),(-xi,35)])
    line((-xi,35),(-xi,-1));line((-xi,-1),(-xo,-1))
    body=cq.Solid.extrudeLinear(cq.Wire.assembleEdges(edges),[],(0,0,6.))
    body=cq.Workplane(obj=body).edges('|Z').fillet(.6).val()
    disks=[frame(cyl(5.5,SWIVEL.yoke_width),(side*SWIVEL.yoke_inner,0,SWIVEL.axis_z),(side,0,0),(0,1,0)) for side in (-1,1)]
    body=w.call('native fork with received pivot seats and band tongue',lambda:body.fuse(*disks))
    cuts=[frame(cyl(SWIVEL.bore_radius,SWIVEL.yoke_width+.5),(side*(SWIVEL.yoke_inner-.25),0,SWIVEL.axis_z),(side,0,0),(0,1,0)) for side in (-1,1)]
    cuts.append(frame(cyl(1.7,16.),(-8.,75.,10),(1,0,0),(0,1,0)))
    yoke=w.call('through-pin receivers in U-yoke',lambda:Solid(body.cut(*cuts)))
    pivots={f'cup_pivot_{i}':Solid(frame(h['pivot_bolt'].shape,(side*SWIVEL.thread_origin,0,SWIVEL.axis_z),(side,0,0),(0,1,0))) for i,side in enumerate((-1,1))}
    pivotwashers={f'pivot_washer_{i}':Solid(frame(washer(3.,SWIVEL.bore_radius,SWIVEL.outer_washer).shape,(side*SWIVEL.yoke_outer,0,SWIVEL.axis_z),(side,0,0),(0,1,0))) for i,side in enumerate((-1,1))}
    pivotwashers.update({f'pivot_thrust_washer_{i}':Solid(frame(washer(3.,SWIVEL.bore_radius,SWIVEL.inner_thrust).shape,(side*SWIVEL.boss_end,0,SWIVEL.axis_z),(side,0,0),(0,1,0))) for i,side in enumerate((-1,1))})
    pivotwashers.update({f'band_thrust_washer_{i}':Solid(frame(washer(3.,1.7,BAND.side_thrust).shape,(side*BAND.tongue_half_width,75.,10),(side,0,0),(0,1,0))) for i,side in enumerate((-1,1))})
    origin=(-14.6,75.,10)
    bolts={'band_bolt':Solid(frame(h['band_bolt'].shape,origin,(1,0,0),(0,1,0))),
        'band_nut':Solid(frame(h['pivot_pair'].female.shape.intersect(
            cq.Workplane('XY').polygon(6,2*h['pivot_spec'].sleeve_outer_radius).extrude(h['pivot_spec'].length).val()),
            origin,(1,0,0),(0,1,0))),
        'band_washer_left':Solid(frame(washer(3.,1.7,.6).shape,(-11.6,75.,10),(1,0,0),(0,1,0))),
        'band_washer_right':Solid(frame(washer(3.,1.7,.6).shape,(11.,75.,10),(1,0,0),(0,1,0)))}
    return {'yoke':yoke,**pivots,**pivotwashers,**bolts,'evidence':{**w.evidence(),
        'cup_pivot_axis_local':'X through y0,z10','band_pivot_local_yz_mm':[75.,10.],
        'fork_gap_mm':80.3,'native_pivot_screw_threads':True,'height_slot_travel_mm':6.,
        'crown_transition':'Native tangent cubic bends with existing shared receiver legs',
        'band_nut_drive':'Six real wrench flats preserve the common female thread'}}

@lru_cache(maxsize=4)
def headband_geometry():
    cq=_cq();w=_Work(18)
    lower=cq.Solid.makeBox(400,100,300,(-200,-50,-149.))
    spring=cq.Workplane('XZ',origin=(0,11,151)).ellipse(90,105).ellipse(87,102).extrude(22.).val().cut(lower)
    shoes=[];cutters=[]
    for side in (-1,1):
        shoe=cq.Solid.makeBox(6.,2*BAND.ear_outer,BAND.shoe_top-BAND.shoe_bottom,
            (86 if side>0 else -92,-BAND.ear_outer,BAND.shoe_bottom))
        slot=cq.Solid.makeBox(7.,2*BAND.ear_inner,BAND.slot_top-131.,
            (85.5 if side>0 else -92.5,-BAND.ear_inner,131.))
        shoes.append(shoe)
        cutters.append(slot)
        cutter=cq.Solid.makeCylinder(1.7,24,(side*BAND.world_x,-12,BAND.pin_z),(0,1,0)).fuse(
            cq.Solid.makeCylinder(1.7,24,(side*BAND.world_x,-12,BAND.pin_z+BAND.travel),(0,1,0)),
            cq.Solid.makeBox(3.4,24,BAND.travel,(side*BAND.world_x-1.7,-12,BAND.pin_z)))
        cutters.append(cutter)
    metal=w.call('continuous spring band and shared terminal clevis stock',lambda:Solid(spring.fuse(*shoes).cut(*cutters)))
    cushion_blank=cq.Workplane('XZ',origin=(0,12.5,151)).ellipse(87,102).ellipse(82,97).extrude(25.).val().cut(
        cq.Solid.makeBox(400,100,318,(-200,-50,-149.)))
    cushion=w.call('native arched headband cushion with formed edge returns',
        lambda:Solid(cq.Workplane(obj=cushion_blank).edges().fillet(.6).val()))
    return {'spring':metal,'cushion':cushion,'evidence':{**w.evidence(),
        'spring_width_mm':22.,'cushion_native_edge_radius_mm':.6,'spring_radial_profile_offset_mm':3.,'terminal_ear_inner_y_mm':7.2,
        'terminal_ear_outer_y_mm':11.,'retained_yoke_pin_z_mm':151.,'height_slot_interval_z_mm':[151.,157.],
        'not_qualified':['spring stress','head contact pressure','clamp slip load','fatigue']}}

def section(solid,axis='y',at=.031):
    if axis!='y' or not -.1<at<.1:raise ValueError('Only central Y section family')
    return Solid(solid.shape.cut(_cq().Solid.makeBox(600,300+at,600,(-300,-300,-100))))
