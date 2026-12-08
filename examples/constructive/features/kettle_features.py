"""CALDER: original spun-vessel, hollow-outlet and retained-handle families.

All geometry is native CYBR/OCCT. Relationships own their receiving stock and
voids. Numeric domains bound profiles, holes and output members, not elapsed
kernel time. Geometric intent is not thermal, hydraulic or production approval.
"""
from __future__ import annotations
from dataclasses import dataclass, asdict
from functools import lru_cache
from math import isfinite, sqrt, cos, sin, pi
from time import perf_counter

from cybrgeo.solid import Solid, _cq
from cybrgeo.detail_features import ThreadSpec, threaded_pair, socket_bolt, washer, _Work


@dataclass(frozen=True)
class VesselEnvelope:
    belly_radius: float = 76.
    height: float = 121.

    def admitted(self):
        return (isfinite(self.belly_radius) and isfinite(self.height)
                and 73. <= self.belly_radius <= 79. and 119. <= self.height <= 123.)

    def __post_init__(self):
        if not self.admitted():raise ValueError('Vessel envelope: radius 73..79, height 119..123 mm')

    @property
    def radial_scale(self):return self.belly_radius/76.
    @property
    def axial_scale(self):return self.height/121.
    @property
    def mouth_radius(self):return 45.*self.radial_scale
    @property
    def rim_center_radius(self):return self.mouth_radius-.45
    @property
    def mouth_clear_radius(self):return self.rim_center_radius-1.25
    @property
    def seat_z(self):return self.height+1.25


@dataclass(frozen=True)
class OutletSpec:
    inlet_bore: float = 8.2
    exit_bore: float = 3.6
    tube_wall: float = .7
    screen_hole: float = .64
    screen_pitch: float = 2.05

    def admitted(self):
        return (all(isfinite(x) for x in (self.inlet_bore,self.exit_bore,self.tube_wall,self.screen_hole,self.screen_pitch))
            and 7.8 <= self.inlet_bore <= 9.0 and 3.3 <= self.exit_bore <= 4.0
            and .6 <= self.tube_wall <= .9 and .5 <= self.screen_hole <= .75
            and 1.85 <= self.screen_pitch <= 2.25 and 2*self.screen_hole+.45 <= self.screen_pitch)

    def __post_init__(self):
        if not self.admitted():raise ValueError('Outlet/screen outside admitted tapered-pipe family')

    @property
    def inlet_outer(self):return self.inlet_bore+self.tube_wall
    @property
    def exit_outer(self):return self.exit_bore+self.tube_wall


@dataclass(frozen=True)
class HandleSpec:
    width: float = 16.
    spacer: float = 1.
    ear: float = 4.2
    counterbore_depth: float = 1.2

    def admitted(self):
        return (all(isfinite(x) for x in (self.width,self.spacer,self.ear,self.counterbore_depth))
            and 15. <= self.width <= 17. and .8 <= self.spacer <= 1.2
            and 4. <= self.ear <= 4.5 and 1. <= self.counterbore_depth <= 1.4)

    def __post_init__(self):
        if not self.admitted():raise ValueError('Handle stock outside admitted two-clevis family')

    @property
    def ear_inner(self):return self.width/2+self.spacer
    @property
    def ear_outer(self):return self.ear_inner+self.ear
    @property
    def washer_seat(self):return self.ear_outer-self.counterbore_depth
    @property
    def bolt_origin_y(self):return self.washer_seat+.6+3.8+2.
    @property
    def grip(self):return 2*(self.washer_seat+.6)+3.8+2.-6.


@dataclass(frozen=True)
class LidPose:
    lift: float = 0.

    def admitted(self):return isfinite(self.lift) and 0. <= self.lift <= 38.
    def __post_init__(self):
        if not self.admitted():raise ValueError('Gravity lid lift is 0..38 mm')


def _frame(shape,origin,axis=(0,0,1),radial=(1,0,0)):
    cq=_cq()
    return shape.moved(cq.Plane(origin=origin,xDir=radial,normal=axis).location)


def _cylinder(r,h,origin=(0,0,0),axis=(0,0,1)):
    return _cq().Solid.makeCylinder(r,h,origin,axis)


def _ring(ro,ri,h,z=0.):
    cq=_cq()
    return cq.Solid.extrudeLinear(cq.Wire.makeCircle(ro,(0,0,z),(0,0,1)),
        [cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))],(0,0,h))


def _revolve_poly(points):
    return _cq().Workplane('XZ').polyline(points).close().revolve(360,(0,0),(0,1)).val()


@lru_cache(maxsize=16)
def vessel_forms(envelope:VesselEnvelope,wall=.9):
    """Same cubic radial profile drives exterior and radial-wall interior.

    Thickness is a radial offset except the planar bottom. It is deliberately
    not represented as a constant normal-thickness shell.
    """
    if type(envelope) is not VesselEnvelope or not isfinite(wall) or not .75<=wall<=1.2:
        raise ValueError('Spun vessel wall is .75..1.2 mm in admitted envelope')
    e=envelope;rs=e.radial_scale;hs=e.axial_scale;cq=_cq();w=_Work(8)
    stations=[(52,5),(65,10),(73.5,27),(76,48),(73,74),(66,96),(55,114),(45,121)]
    exterior=[(r*rs,z*hs) for r,z in stations]
    interior=[(r*rs-wall,z*hs) for r,z in stations]
    exterior[0]=(52*rs,5*hs)
    def form(p,top):
        q=cq.Workplane('XZ').moveTo(0,p[0][1]).lineTo(*p[0]).spline(p[1:],includeCurrent=True)
        if top>p[-1][1]:q=q.lineTo(p[-1][0],top)
        return q.lineTo(0,top).close().revolve(360,(0,0),(0,1)).val()
    outer=w.call('spun exterior from controlled meridian',lambda:Solid(form(exterior,e.height)))
    inner=w.call('shared radial-offset cavity with open mouth',lambda:Solid(form(interior,e.height+4).intersect(
        _cylinder(120.,e.height+6.,(0,0,5*hs+wall)))))
    return {'outer':outer,'inner':inner,'evidence':{**w.evidence(),'exterior_stations_mm':exterior,
        'radial_wall_mm':wall,'planar_bottom_mm':wall,'thickness_strategy':'radial meridian offset; not a constant normal offset'}}


def outlet_frame(e):
    return (65.*e.radial_scale,0.,42.*e.axial_scale)


def handle_stations(e):
    rs=e.radial_scale;hs=e.axial_scale
    return ((-84.*rs,104.*hs,-61.*rs),(-93.*rs,38.*hs,-74.*rs))


@lru_cache(maxsize=16)
def handle_fastener(h:HandleSpec):
    spec=ThreadSpec(4.,.7,6.,.06,wall=1.45,female_length=3.8,female_z=2.)
    pair=threaded_pair(spec);cq=_cq()
    nr=3.75
    wire=cq.Wire.makePolygon([(nr*cos(k*pi/3),nr*sin(k*pi/3),2.) for k in range(6)],close=True)
    nut=Solid(cq.Solid.extrudeLinear(wire,[],(0,0,3.8)).cut(pair.female_cutter.shape))
    return {'spec':spec,'pair':pair,'bolt':socket_bolt(spec,grip=h.grip,head_radius=3.7,head_height=2.4,socket_flat=2.6),
        'nut':nut,'washer':washer(3.8,2.2,.6)}


def _clevis_stock(e,h,x,z,surface_x):
    """Two rounded ears and a welded bridge own real through/seat cutters."""
    cq=_cq();half=h.ear_outer;inner=h.ear_inner;r=8.6
    far=surface_x+6.
    ears=[]
    for yy in (-half,inner):
        disk=_cylinder(r,h.ear,(x,yy,z),(0,1,0))
        web=cq.Solid.makeBox(far-x,h.ear,2*r,(x,yy,z-r))
        ears.append(disk.fuse(web))
    bridge=cq.Solid.makeBox(12.,2*half,19.,(far-12.,-half,z-9.5))
    stock=ears[0].fuse(ears[1],bridge)
    bore=_cylinder(2.2,2*half+1,(x,-half-.5,z),(0,1,0))
    nearseat=_cylinder(4.15,h.counterbore_depth+.10,(x,-half-.1,z),(0,1,0))
    farseat=_cylinder(4.15,h.counterbore_depth+.15,(x,h.washer_seat,z),(0,1,0))
    return stock.cut(bore,nearseat,farseat)


@lru_cache(maxsize=32)
def vessel_geometry(e=VesselEnvelope(),wall=.9,outlet=OutletSpec(),handle=HandleSpec()):
    w=_Work(20);tick=perf_counter();cq=_cq();forms=vessel_forms(e,wall)
    brackets=w.call('native owned clevis stocks and shared receiving bores',
        lambda:[_clevis_stock(e,handle,*station) for station in handle_stations(e)])
    # Each bridge extends six mm into the exterior blank before the common
    # interior is removed. These are actual fused weldments, not tangent pads.
    outer=w.call('vessel and two positively joined clevis bridges',
        lambda:forms['outer'].shape.fuse(*brackets))
    shell=w.call('open vessel interior through welded stock',lambda:outer.cut(forms['inner'].shape))
    torus_outer=cq.Solid.makeTorus(e.rim_center_radius,1.25,(0,0,e.height))
    torus_void=cq.Solid.makeTorus(e.rim_center_radius,.35,(0,0,e.height))
    rolled=w.call('rolled hollow mouth joined to formed wall',lambda:shell.fuse(torus_outer).cut(torus_void))
    origin=outlet_frame(e);bore=_cylinder(outlet.inlet_outer,37.*e.radial_scale,
        (origin[0]-3,0,origin[2]),(1,0,0))
    body=w.call('shared full penetration inlet receiving aperture',lambda:Solid(rolled.cut(bore)))
    rs=e.radial_scale
    base=w.call('turned underside base and standing ring',lambda:Solid(_revolve_poly([
        (0,1.2),(46*rs,1.2),(46*rs,0),(49*rs,0),(49*rs,1.2),
        (51.5*rs,1.2),(52*rs,1.7),(52*rs,3.6),(0,3.6)])))
    core=w.call('conductive base interlayer with exposed fine edge',lambda:Solid(_cylinder(51.8*rs,.5,(0,0,3.6))))
    top=w.call('base closing disc seated against vessel floor',lambda:Solid(_cylinder(51.9*rs,5*e.axial_scale-4.1,(0,0,4.1))))
    return {'vessel':body,'base':base,'base_interlayer':core,'base_closure':top,'evidence':{
        **w.evidence(),'native_complete_seconds':perf_counter()-tick,'wall_mm':wall,
        'mouth_clear_radius_mm':e.mouth_clear_radius,'rolled_lip_outer_minor_radius_mm':1.25,
        'rolled_lip_void_minor_radius_mm':.35,'inlet_outer_radius_mm':outlet.inlet_outer,
        'inlet_axis_origin_mm':origin,'inlet_axis':[1,0,0],'profile':forms['evidence'],
        'welded_mounts':'Two native fused clevis bridges; common cavity removes any internal projection',
        'external_boundary':'Vessel for externally supplied water; no heater, stove interface or thermal qualification',
        'base_stack':'Geometric contact stack; metallurgical bonding and heat transfer unqualified'}}


@lru_cache(maxsize=24)
def outlet_geometry(e=VesselEnvelope(),s=OutletSpec()):
    w=_Work(24);tick=perf_counter();cq=_cq();rs=e.radial_scale;hs=e.axial_scale
    start=outlet_frame(e);join=(91*rs,0,start[2])
    pts=[join,(104*rs,0,47*hs),(115*rs,0,66*hs),(125*rs,0,96*hs),
        (143*rs,0,126*hs),(164*rs,0,137*hs),(182*rs,0,132*hs),(191*rs,0,126*hs)]
    path=w.call('graceful gooseneck centerline with axial end tangents',
        lambda:cq.Edge.makeSpline([cq.Vector(*p) for p in pts],
            tangents=(cq.Vector(1,0,0),cq.Vector(.82,0,-.57))))
    count=13
    outer_w=[];inner_w=[]
    for k in range(count):
        t=k/(count-1);p=path.positionAt(t);normal=path.tangentAt(t)
        # Smooth easing preserves full inlet diameter at the collar and turns
        # progressively to the thin delivery lip.
        f=t*t*(3-2*t);ri=s.inlet_bore+(s.exit_bore-s.inlet_bore)*f
        outer_w.append(cq.Wire.makeCircle(ri+s.tube_wall,p,normal))
        inner_w.append(cq.Wire.makeCircle(ri,p,normal))
    outer=w.call('native tapered gooseneck exterior loft',lambda:cq.Solid.makeLoft(outer_w,ruled=False))
    inner=w.call('native tapered delivery void from same centerline',lambda:cq.Solid.makeLoft(inner_w,ruled=False))
    inlet_outer=_cylinder(s.inlet_outer,join[0]-start[0],start,(1,0,0))
    inlet_inner=_cylinder(s.inlet_bore,join[0]-start[0],start,(1,0,0))
    spout=w.call('continuous open inlet and gooseneck wall',
        lambda:Solid(outer.fuse(inlet_outer).cut(inner.fuse(inlet_inner)).clean()))
    # Saddle is cut with the exact native vessel exterior. Its annular socket
    # and vessel's full penetration cut share inlet_outer, so there is no wall
    # across the continuous route.
    collar_blank=_cylinder(s.inlet_outer+4.4,24*rs,(start[0]-3,0,start[2]),(1,0,0))
    collar_bore=_cylinder(s.inlet_outer,25*rs,(start[0]-3.3,0,start[2]),(1,0,0))
    collar=w.call('outlet collar with exact vessel saddle and shared socket',lambda:Solid(
        collar_blank.cut(vessel_forms(e,.9)['outer'].shape,collar_bore)))
    # The inlet screen sits against the tube's own end annulus. A returned
    # capture lip wraps its edge; its center aperture leaves the holes open.
    screen_x=start[0]-.55
    holes=[];centers=[]
    for row in range(-4,5):
        for col in range(-4,5):
            yy=(col+.5*(row%2))*s.screen_pitch;zz=row*s.screen_pitch*sqrt(3)/2
            if yy*yy+zz*zz <= (s.inlet_bore-1.25-s.screen_hole)**2:
                holes.append(cq.Wire.makeCircle(s.screen_hole,(screen_x,yy,start[2]+zz),(1,0,0)))
                centers.append([yy,zz])
    screen=w.call('native perforated inlet screen with inner hole wires',lambda:Solid(
        cq.Solid.extrudeLinear(cq.Wire.makeCircle(s.inlet_outer,(screen_x,0,start[2]),(1,0,0)),holes,(.55,0,0))))
    capture_profile=[(s.inlet_bore-1.1,-.9),(s.inlet_outer+.35,-.9),
        (s.inlet_outer+.35,2.1),(s.inlet_outer,2.1),(s.inlet_outer,-.55),(s.inlet_bore-1.1,-.55)]
    capture=w.call('formed screen capture return and overlapping sleeve',lambda:Solid(
        _frame(_revolve_poly(capture_profile),start,(1,0,0),(0,1,0))))
    spout=w.call('native welded screen-capture return joined into tube',
        lambda:Solid(spout.shape.fuse(capture.shape).clean()))
    return {'spout':spout,'collar':collar,'screen':screen,'evidence':{
        **w.evidence(),'native_complete_seconds':perf_counter()-tick,'inlet_bore_radius_mm':s.inlet_bore,
        'inlet_outer_radius_mm':s.inlet_outer,'exit_bore_radius_mm':s.exit_bore,
        'tube_radial_wall_mm':s.tube_wall,'screen_hole_radius_mm':s.screen_hole,
        'screen_holes':len(holes),'screen_hole_centers_yz_mm':centers,
        'screen_thickness_mm':.55,'screen_rim_capture_mm':.35,'screen_return_retention':'Capture return natively fused into inlet tube',
        'shared_path_stations_mm':pts,'native_circular_profiles_per_wall':count,
        'wall_strategy':'Paired circle lofts on one native centerline; radial profile separation, not constant normal shell thickness',
        'receiving_authority':'Body cut, straight tube, saddle socket and screen rim use the same inlet_outer',
        'open_flow_boundary':'Perforated vessel inlet through hollow gooseneck to atmospheric tip',
        'not_qualified':['flow coefficient','pour behaviour','weld leakage','forming strain']}}


@lru_cache(maxsize=16)
def handle_geometry(e=VesselEnvelope(),h=HandleSpec()):
    w=_Work(30);tick=perf_counter();cq=_cq();rs=e.radial_scale;hs=e.axial_scale
    out=[(-94,126),(-117,143),(-140,134),(-151,108),(-145,77),(-124,47),(-96,31),(-85,32)]
    inside=[(-106,52),(-126,76),(-135,101),(-129,122),(-116,130),(-102,119),(-88,97)]
    scale=lambda p:(p[0]*rs,p[1]*hs)
    contour=cq.Workplane('XZ',origin=(0,h.width/2,0)).moveTo(*scale((-77,98))).spline([scale(p) for p in out],includeCurrent=True)
    contour=contour.threePointArc(scale((-82,37)),scale((-87,44))).spline([scale(p) for p in inside],includeCurrent=True)
    contour=contour.threePointArc(scale((-82,94)),scale((-77,98))).close()
    blank=w.call('native bent grip closed spline profile',lambda:contour.extrude(h.width).val())
    # The radius belongs to the native manufactured edge, not a render bevel.
    rounded=w.call('grip side edge rounding',lambda:cq.Workplane(obj=blank).edges('%BSPLINE').fillet(1.6).val())
    bores=[_cylinder(3.35,h.width+.6,(x,-h.width/2-.3,z),(0,1,0)) for x,z,_ in handle_stations(e)]
    wood=w.call('grip receiving holes at authoritative mount stations',lambda:Solid(rounded.cut(*bores)))
    parts={'grip':wood};fast=handle_fastener(h)
    bushing=_ring(3.35,2.2,h.width,-h.width/2).fuse(_ring(4.4,2.2,.4,-h.width/2-.4),_ring(4.4,2.2,.4,h.width/2))
    bush=Solid(bushing)
    spacer_top=_ring(7.,2.2,h.spacer,h.width/2).cut(_cylinder(4.45,.4,(0,0,h.width/2)))
    spacer_bottom=_ring(7.,2.2,h.spacer,-h.width/2-h.spacer).cut(_cylinder(4.45,.4,(0,0,-h.width/2-.4)))
    for index,(x,z,_) in enumerate(handle_stations(e)):
        prefix='upper' if index==0 else 'lower'
        origin=(x,h.bolt_origin_y,z)
        parts[prefix+'_bolt']=Solid(_frame(fast['bolt'].shape,origin,(0,-1,0)))
        parts[prefix+'_nut']=Solid(_frame(fast['nut'].shape,origin,(0,-1,0)))
        parts[prefix+'_bushing']=Solid(_frame(bush.shape,(x,0,z),(0,1,0)))
        parts[prefix+'_spacer_front']=Solid(_frame(spacer_bottom,(x,0,z),(0,1,0)))
        parts[prefix+'_spacer_rear']=Solid(_frame(spacer_top,(x,0,z),(0,1,0)))
        parts[prefix+'_washer_front']=Solid(_frame(fast['washer'].shape,(x,-h.washer_seat-.6,z),(0,1,0)))
        parts[prefix+'_washer_rear']=Solid(_frame(fast['washer'].shape,(x,h.washer_seat,z),(0,1,0)))
    parts['evidence']={**w.evidence(),'native_complete_seconds':perf_counter()-tick,
        'mount_stations_xz_mm':[[x,z] for x,z,_ in handle_stations(e)],
        'grip_width_mm':h.width,'spacer_thickness_each_mm':h.spacer,
        'native_edge_radius_mm':1.6,'wood_receiving_bore_radius_mm':3.35,
        'bushing_bore_radius_mm':2.2,'bushing_flange_capture_mm':.4,
        'washer_seat_y_mm':h.washer_seat,'bolt_smooth_grip_mm':h.grip,
        'fastening':fast['pair'].evidence,'construction':'Actual clamped clevis stack, thread nut, washers, flanged bushing and relieved spacer seats',
        'clearance_scope':'Dedicated head and nut counterbores; axial tool approach outside handle cheeks',
        'not_qualified':['handle load','fastener preload','wood movement','touch temperature','thermal insulation']}
    return parts


@lru_cache(maxsize=16)
def lid_geometry(e=VesselEnvelope()):
    w=_Work(26);tick=perf_counter();cq=_cq();rs=e.radial_scale;top=e.seat_z
    def p(r,dz):return (r*rs,top+dz)
    # Fitted skirt and actual supporting annulus share the rolled-mouth datum.
    skirt=e.mouth_clear_radius-.35
    points=[p(0,6.75),p(9,6.75),p(22,5.55),p(38,2.55),p(46.5,.9),p(47.1,.5),p(47.1,0),
        (skirt,top),(skirt,top-4.65),(skirt-.8,top-4.65),(skirt-.8,top+.25),
        p(38,1.6),p(22,4.6),p(9,5.8),p(0,5.8)]
    blank=w.call('native domed lid, gravity seat and fitted skirt',lambda:_revolve_poly(points))
    vent_x=25*rs
    through=_cylinder(2.2,15,(0,0,top-5))
    vent=_cylinder(1.15,15,(vent_x,0,top-5))
    lid=w.call('lid fastener bore and separate open steam vent',lambda:Solid(blank.cut(through,vent)))
    # Knob bolt is inserted from below. A real outer helical thread anchors
    # its internally threaded insert in wood. Heights derive from lid center.
    lid_top=top+6.75;lid_under=top+5.8;knob_bottom=lid_top+1.8
    bolt_origin=lid_top+7.
    ts=ThreadSpec(4.,.7,6.,.06,wall=1.10,female_length=5.,female_z=.5)
    pair=threaded_pair(ts)
    washer_seat=lid_under-.6
    grip=bolt_origin-ts.length-washer_seat
    bolt=socket_bolt(ts,grip=grip,head_radius=3.7,head_height=2.35,socket_flat=2.6)
    knob_outer=w.call('turned walnut lift knob with rounded crown',lambda:_revolve_poly([
        (0,knob_bottom),(8.6,knob_bottom),(11.7,knob_bottom+2.3),(12.1,knob_bottom+8.),
        (10.2,knob_bottom+15.7),(7.2,knob_bottom+18.),(0,knob_bottom+18.)]))
    insert_origin=(0,0,bolt_origin)
    outer_spec=ThreadSpec(8.,1.,5.,.07,wall=1.4)
    outer_pair=threaded_pair(outer_spec)
    insert_native=outer_pair.male.shape.translate((0,0,.5)).cut(pair.female_cutter.shape)
    insert=w.call('dual-thread insert with real outer retention thread',lambda:Solid(_frame(insert_native,insert_origin,(0,0,-1))))
    receiver=_frame(outer_pair.female_cutter.shape.translate((0,0,.5)),insert_origin,(0,0,-1))
    tip=_cylinder(2.2,bolt_origin+.3-knob_bottom,(0,0,knob_bottom))
    knob=w.call('wood receiving external insert thread and bolt-tip clearance',lambda:Solid(knob_outer.cut(receiver,tip)))
    foot=w.call('turned knob foot with insert clearance',lambda:Solid(_ring(8.4,outer_spec.major_radius+.15,1.8,lid_top)))
    screw=w.call('shared knob screw fitted from lid underside',lambda:Solid(_frame(bolt.shape,insert_origin,(0,0,-1))))
    under=w.call('knob screw washer seated beneath lid',lambda:Solid(_ring(4.5,2.2,.6,washer_seat)))
    # The turned walnut crown remains integral; there is no decorative cap.
    return {'lid':lid,'knob':knob,'knob_foot':foot,'knob_insert':insert,'knob_screw':screw,'knob_washer':under,
        'evidence':{**w.evidence(),'native_complete_seconds':perf_counter()-tick,
        'gravity_seat_z_mm':top,'mouth_clear_radius_mm':e.mouth_clear_radius,
        'lid_skirt_radius_mm':skirt,'skirt_radial_clearance_mm':.35,'skirt_depth_mm':4.65,
        'steam_vent_radius_mm':1.15,'steam_vent_x_mm':vent_x,
        'knob_insert_thread':pair.evidence,'knob_bolt_grip_mm':grip,
        'knob_insert_outer_thread':outer_pair.evidence,'knob_insert_major_radius_mm':outer_spec.major_radius,
        'retention':'Knob bolt clamps under-lid washer, lid, foot and dual-thread insert engaging actual wood receiver; lid itself remains gravity seated',
        'external_boundary':'Atmospheric vented lid; no pressure seal or latch',
        'not_qualified':['steam release rate','spill safety','thermal touch temperature','wood/insert pull-out']}}


def native_section(solid:Solid,plane_y=.035):
    """Remove viewer-facing negative Y from the actual native source member."""
    if not isinstance(solid,Solid) or not isfinite(plane_y) or abs(plane_y)>.2:
        raise ValueError('Native section requires a CYBR solid and admitted Y plane')
    cutter=_cq().Solid.makeBox(800,400+plane_y,500,(-400,-400,-100))
    return Solid(solid.shape.cut(cutter))
