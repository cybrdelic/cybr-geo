"""PLUVIA: native gores and relationship-owned open umbrella mechanism.

The family represents a fully deployed manufactured state. Its cloth shape is
an authored supported form, not a cloth simulation or a folding trajectory.
"""
from dataclasses import dataclass, asdict
from functools import lru_cache
from math import pi,cos,sin,sqrt,isfinite
from cybrgeo.solid import Solid,_cq
from cybrgeo.detail_features import ThreadSpec,threaded_pair,_Work


@dataclass(frozen=True)
class UmbrellaSpec:
    ribs:int=8
    rib_radius:float=2.
    stretcher_length:float=266.
    runner_radius:float=18.
    panel_start:float=.04
    def admitted(self):
        return (self.ribs==8 and self.rib_radius==2. and self.stretcher_length==266.
                and self.runner_radius==18. and self.panel_start==.04)
    def __post_init__(self):
        if not self.admitted():raise ValueError('Qualified eight-rib open umbrella family required')


@dataclass(frozen=True)
class GoreSpec:
    fullness:float=4.
    scallop:float=.035
    thickness:float=.32
    def admitted(self):
        return (all(isfinite(x) for x in (self.fullness,self.scallop,self.thickness))
                and 2.<=self.fullness<=7. and .02<=self.scallop<=.05 and self.thickness==.32)
    def __post_init__(self):
        if not self.admitted():raise ValueError('Gore fullness2..7mm, scallop.02...05 and thickness.32mm')


@dataclass(frozen=True)
class SeamSpec:
    thickness:float=.5
    def admitted(self):return isfinite(self.thickness) and .35<=self.thickness<=.75
    def __post_init__(self):
        if not self.admitted():raise ValueError('Raised seal thickness.35...75mm')


@dataclass(frozen=True)
class GripSpec:
    radius:float=14.
    def admitted(self):return isfinite(self.radius) and 13.<=self.radius<=16.
    def __post_init__(self):
        if not self.admitted():raise ValueError('Hook grip radius13..16mm')


def cyl(r,h,p=(0,0,0),axis=(0,0,1)):
    return _cq().Solid.makeCylinder(r,h,p,axis)


def ring(ro,ri,h,z):
    cq=_cq();return cq.Solid.extrudeLinear(cq.Wire.makeCircle(ro,(0,0,z),(0,0,1)),
        [cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))],(0,0,h))


def revolve(points):
    return _cq().Workplane('XZ').polyline(points).close().revolve(360,(0,0),(0,1)).val()


def frame(shape,p,axis,radial=(1,0,0)):
    return shape.moved(_cq().Plane(origin=p,xDir=radial,normal=axis).location)


def pipe(edge,r):
    cq=_cq();p=edge.positionAt(0);t=edge.tangentAt(0)
    return cq.Solid.sweep(cq.Wire.makeCircle(r,p,t),[],edge,makeSolid=True,isFrenet=False)


@lru_cache(maxsize=4)
def meridian(s=UmbrellaSpec()):
    cq=_cq()
    return cq.Edge.makeSpline([cq.Vector(*p) for p in [(22,0,724),(75,0,731),(175,0,714),
        (285,0,685),(390,0,647),(475,0,610),(515,0,590)]],
        tangents=(cq.Vector(1,0,.08),cq.Vector(.9,0,-.43)))


def support(s,f):
    edge=meridian(s);p=edge.positionAt(f);t=edge.tangentAt(f);n=(-t.z,0,t.x)
    return (p.x+s.rib_radius*n[0],p.y,p.z+s.rib_radius*n[2])


@lru_cache(maxsize=4)
def layout(s=UmbrellaSpec()):
    e=meridian(s);b=e.positionAt(.43);dx=b.x-s.runner_radius
    if not 0<dx<s.stretcher_length:raise ValueError('Stretcher cannot close on runner authority')
    rz=b.z-sqrt(s.stretcher_length**2-dx**2)
    inner=support(s,s.panel_start)
    return {'root':(22.,0.,724.),'rib_link':(b.x,0.,b.z),'runner_link':(s.runner_radius,0.,rz),
        'runner_z':rz,'inner_radius':inner[0],'inner_under_z':inner[2],
        'cap_seat_z':inner[2]+.32,'canopy_clamp_radius':inner[0]+2.2,
        'shaft_top':inner[2]+.32,'latch_top':rz-8.,'tip':support(s,.96)}


def gore_point(s,g,f,u,upper):
    # Shared rib-edge support is exact at every authored station. Interior gore
    # fullness is a geometric formation law, not a membrane equilibrium solve.
    f=s.panel_start+(1-s.panel_start)*f
    r,_,z=support(s,f)
    a=u*pi/8
    r*=1-g.scallop*(f**9)*(1-u*u)
    z+=g.fullness*sin(pi*(f-s.panel_start)/(1-s.panel_start))*(1-u*u)
    return (r*cos(a),r*sin(a),z+g.thickness if upper else z)



@lru_cache(maxsize=12)
def gore_surface(s=UmbrellaSpec(),g=GoreSpec()):
    cq=_cq();us=[-1+i*.125 for i in range(17)];fs=[i/12 for i in range(13)]
    return cq.Face.makeSplineApprox([[cq.Vector(*gore_point(s,g,f,u,False)) for u in us] for f in fs],tol=.005,minDeg=3,maxDeg=5)


@lru_cache(maxsize=12)
def gore_contact_tools(s=UmbrellaSpec(),g=GoreSpec()):
    """Actual bottom and top surfaces form receiving clamps on both sides.

    A 50 mm vertical prism is a local forming tool, not a clearance claim.
    The reinforced outside hem is outside both clamp domains.
    """
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Vec
    cq=_cq();face=gore_surface(s,g)
    above=cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped,gp_Vec(0,0,50.),True).Shape())
    below=cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped,gp_Vec(0,0,-50.),True).Shape()).translate((0,0,g.thickness))
    return above,below


@lru_cache(maxsize=12)
def gore_geometry(s=UmbrellaSpec(),g=GoreSpec()):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Vec
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.BRepTools import BRepTools
    w=_Work(8);cq=_cq();face=gore_surface(s,g)
    blank=cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped,gp_Vec(0,0,g.thickness),True).Shape())
    u0,u1,v0,v1=BRepTools.UVBounds_s(face.wrapped)
    strip=cq.Face(BRepBuilderAPI_MakeFace(face._geomAdaptor(),u0+.97*(u1-u0),u1,v0,v1,.000001).Face())
    hem=cq.Shape.cast(BRepPrimAPI_MakePrism(strip.wrapped,gp_Vec(0,0,.65),True).Shape()).translate((0,0,g.thickness))
    tools=[tip_authority(s)['cut_tool'].rotate((0,0,0),(0,0,1),a) for a in (-22.5,22.5)]
    body=w.call('native spline-face prism with reinforced hem and tip receivers',lambda:Solid(blank.fuse(hem).cut(*tools)))
    return {'gore':body,'evidence':{**w.evidence(),'gore':asdict(g),'station_count':13,
        'radial_angular_stations':17,'thickness_strategy':'One native spline face extruded vertically.32mm; exact-surface outer3% trim carries.65mm reinforced hem',
        'formation':'Native shared surface with closed prism boundary; unsupported cloth dynamics are not claimed'}}


@lru_cache(maxsize=12)
def seam_geometry(s=UmbrellaSpec(),g=GoreSpec(),seal=SeamSpec()):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Vec
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.BRepTools import BRepTools
    cq=_cq();w=_Work(8);face=gore_surface(s,g);u0,u1,v0,v1=BRepTools.UVBounds_s(face.wrapped)
    spans=[(v0+.994*(v1-v0),v1,0.),(v0,v0+.006*(v1-v0),45.)];pieces=[]
    for va,vb,angle in spans:
        strip=cq.Face(BRepBuilderAPI_MakeFace(face._geomAdaptor(),u0+.015*(u1-u0),u0+.92*(u1-u0),va,vb,.000001).Face())
        shape=cq.Shape.cast(BRepPrimAPI_MakePrism(strip.wrapped,gp_Vec(0,0,seal.thickness),True).Shape())
        pieces.append(shape.translate((0,0,g.thickness)).rotate((0,0,0),(0,0,1),angle))
    seam=w.call('two actual gore-surface trims joined as one raised seam seal',lambda:Solid(pieces[0].fuse(pieces[1])))
    return {'seam':seam,'evidence':{**w.evidence(),'seal_thickness_mm':seal.thickness,'seal_parameter_interval':[.015,.92],
        'attachment':'Exact trimmed native gore surfaces support both halves of the joined radial seal; process bond strength unqualified'}}


def eye(x,z,thickness=3.,outer=4.8,bore=1.1):
    return cyl(outer,thickness,(x,-thickness/2,z),(0,1,0)).cut(cyl(bore,thickness+.4,(x,-thickness/2-.2,z),(0,1,0)))


@lru_cache(maxsize=4)
def rib_geometry(s=UmbrellaSpec()):
    cq=_cq();w=_Work(10);edge=meridian(s);b=layout(s)['rib_link'];root=layout(s)['root']
    stock=w.call('curved native round rib and owned hinge eyes',lambda:pipe(edge,s.rib_radius).fuse(
        eye(root[0],root[2]),eye(b[0],b[2],thickness=3.,outer=4.2)))
    tools=[cyl(1.1,4.,(p[0],-2,p[2]),(0,1,0)) for p in (root,b)]
    tools.append(tip_authority(s)['thread_cutter'])
    rib=w.call('shared transverse receiving holes through actual rib stock',lambda:Solid(stock.cut(*tools)))
    return {'rib':rib,'evidence':{**w.evidence(),'root':root,'stretcher_joint':b,
        'radius_mm':s.rib_radius,'pivot_bore_mm':1.1,'open_state':'Rigid open rib with .43 native arclength joint station'}}


def rivet_shape(width,stem=1.,head=1.8):
    return cyl(stem,width,(0,-width/2,0),(0,1,0)).fuse(
        cyl(head,.6,(0,-width/2-.6,0),(0,1,0)),cyl(head,.6,(0,width/2,0),(0,1,0)))


@lru_cache(maxsize=4)
def rivet_geometry(width=7.):
    return Solid(rivet_shape(width))


@lru_cache(maxsize=4)
def stretcher_geometry(s=UmbrellaSpec()):
    cq=_cq();w=_Work(10);d=layout(s);a=cq.Vector(*d['runner_link']);b=cq.Vector(*d['rib_link']);v=b-a
    # Centre plate is received between both clevis pairs; shaft-axis eye and
    # rib eye share the same link length rather than two independent positions.
    tangent=v.normalized();side=cq.Vector(-tangent.z,0,tangent.x)
    aa=a+side*2.;bb=b+side*2.;cc=b-side*2.;dd=a-side*2.
    wire=cq.Wire.makePolygon([cq.Vector(p.x,-1.2,p.z) for p in (aa,bb,cc,dd)],close=True)
    blank=cq.Solid.extrudeLinear(wire,[],(0,2.4,0))
    # The outer joint has a fork, receiving the rib's owned centre eye.
    fork=[]
    for y in (-3.5,1.8):
        fork.append(cyl(4.8,1.7,(b.x,y,b.z),(0,1,0)))
        center=b-tangent*9
        pts=[center+side*2.2,b+side*2.2,b-side*2.2,center-side*2.2]
        ww=cq.Wire.makePolygon([cq.Vector(p.x,y,p.z) for p in pts],close=True)
        fork.append(cq.Solid.extrudeLinear(ww,[],(0,1.7,0)))
    centre=b-tangent*7.5
    bridge_points=[centre+tangent*1.5+side*2.2,centre-tangent*1.5+side*2.2,
                   centre-tangent*1.5-side*2.2,centre+tangent*1.5-side*2.2]
    bridge_wire=cq.Wire.makePolygon([cq.Vector(p.x,-3.5,p.z) for p in bridge_points],close=True)
    fork.append(cq.Solid.extrudeLinear(bridge_wire,[],(0,7.,0)))
    # Remove the central plate from the final nine mm so the fork truly receives
    # the rib eye instead of intersecting it.
    receive=cyl(5.2,3.6,(b.x,-1.8,b.z),(0,1,0))
    stock=blank.fuse(eye(a.x,a.z,2.4,4.6),*fork).cut(receive,pipe(meridian(s),s.rib_radius+.15))
    body=w.call('received fork-ended stretcher with common pin centres',lambda:Solid(stock.cut(
        cyl(1.1,9,(a.x,-4.5,a.z),(0,1,0)),cyl(1.1,9,(b.x,-4.5,b.z),(0,1,0)))))
    return {'stretcher':body,'evidence':{**w.evidence(),'centres':[a.toTuple(),b.toTuple()],
        'actual_centre_distance_mm':v.Length,'declared_length_mm':s.stretcher_length,
        'outer_fork_gap_mm':3.6,'rib_eye_thickness_mm':3.,
        'round_rib_receiving_radius_mm':s.rib_radius+.15}}


def fork_stock(x,z,inner=1.8,outer=3.5,rootx=11.):
    cq=_cq();pieces=[]
    for y in (-outer,inner):
        disc=cyl(4.8,outer-inner,(x,y,z),(0,1,0))
        web=cq.Solid.makeBox(x-rootx,outer-inner,9.6,(rootx,y,z-4.8))
        pieces.append(disc.fuse(web))
    return pieces[0].fuse(pieces[1]).cut(cyl(1.1,2*outer+.4,(x,-outer-.2,z),(0,1,0)))


@lru_cache(maxsize=4)
def shaft_threads():
    return threaded_pair(ThreadSpec(12.,1.,6.,.08,wall=2.)),threaded_pair(ThreadSpec(12.,1.,8.,.08,wall=2.))


@lru_cache(maxsize=4)
def crown_geometry(s=UmbrellaSpec(),g=GoreSpec()):
    cq=_cq();w=_Work(16);d=layout(s);z=d['inner_under_z'];r=d['canopy_clamp_radius']
    core=cyl(16.,z-.8-714.,(0,0,714.))
    plate=ring(r,7.55,2.8,z-.8)
    forks=[fork_stock(22.,724.).rotate((0,0,0),(0,0,1),i*45.) for i in range(8)]
    stock=core.fuse(plate,*forks).cut(cyl(7.55,30,(0,0,713)))
    # The exact radius-expanded rib curve opens actual supporting channels in
    # the lower clamping plate; its interior annulus remains connected.
    tool=pipe(meridian(s),s.rib_radius+.10)
    channels=[tool.rotate((0,0,0),(0,0,1),i*45.) for i in range(8)]
    above,below=gore_contact_tools(s,g)
    clip=cyl(r+.1,100.,(0,0,z-50.))
    upper_tool=above.intersect(clip);lower_tool=below.intersect(clip)
    panel_receivers=[upper_tool.rotate((0,0,0),(0,0,1),22.5+i*45.) for i in range(8)]
    crown=w.call('native crown forks and actual gore-surface receiving clamp plate',lambda:Solid(stock.cut(*channels,*panel_receivers)))
    tp,_=shaft_threads();zz=d['cap_seat_z']
    capblank=revolve([(0,zz),(r,zz),(r,zz+3),(r-1.,zz+3.8),(13.,zz+9.),(9.,zz+18.),(5.,zz+23.),(0,zz+24.)])
    cap_receivers=[lower_tool.rotate((0,0,0),(0,0,1),22.5+i*45.) for i in range(8)]
    cap=w.call('profiled top clamp received on actual gore tops with matching helical receiver',lambda:Solid(capblank.cut(
        tp.female_cutter.shape.translate((0,0,zz)),*cap_receivers,
        crown.shape,crown.shape.translate((0,0,g.thickness)))))
    return {'crown':crown,'finial':cap,'evidence':{**w.evidence(),'panel_lower_contact_z_mm':z,
        'panel_upper_contact_z_mm':zz,'clamp_radius_mm':r,'radial_crown_forks':8,
        'crown_receiver_radius_mm':7.55,'retention':'Shaft shoulder below crown and common-phase threaded upper finial capture actual native gore surfaces at inner boundary',
        'contact_formation':'Lower seat cut by upward native gore prisms; upper seat by downward top prisms; actual crown and its vertical thickness displacement form inner finial receiving envelope',
        'top_thread':tp.evidence}}


@lru_cache(maxsize=4)
def runner_geometry(s=UmbrellaSpec()):
    cq=_cq();w=_Work(16);d=layout(s);z=d['runner_z']
    stock=ring(12.,7.7,24,z-12).fuse(ring(14.8,7.7,3,z-12))
    forks=[fork_stock(s.runner_radius,z,inner=1.5,outer=3.2,rootx=10.).rotate((0,0,0),(0,0,1),i*45.) for i in range(8)]
    # Captured fully-open runner seats over a real spring-tongue ledge.
    pocket=cq.Solid.makeBox(6.4,8.0,8.0,(6.7,-4.,d['latch_top']-8.))
    body=w.call('runner sliding bore receiving forks and latch pocket',lambda:Solid(stock.fuse(*forks).cut(pocket)))
    # Open installed spring leaf: root captured inside the shaft by transverse
    # pin, formed upper return passes its shaft window and supports runner.
    profile=[(4.8,d['latch_top']-35),(5.4,d['latch_top']-35),(5.4,d['latch_top']-13),
        (11.8,d['latch_top']-.7),(11.8,d['latch_top']),(10.8,d['latch_top']),
        (4.8,d['latch_top']-12.8)]
    spring=(cq.Workplane('XZ',origin=(0,2.4,0)).polyline(profile).close().extrude(4.8).val())
    spring=w.call('formed received spring latch and captive root bore',lambda:Solid(spring.cut(
        cyl(.85,2.,(4.2,0,d['latch_top']-31),(1,0,0)))))
    return {'runner':body,'latch_leaf':spring,'latch_pin':Solid(rivet_shape(15.4,.75,1.3).rotate((0,0,0),(0,0,1),-90.).translate((0,0,d['latch_top']-31))),
        'evidence':{**w.evidence(),'runner_z_mm':z,'sliding_bore_radius_mm':7.7,
        'shaft_radius_mm':7.5,'latch_ledge_z_mm':d['latch_top'],
        'supported_state':'Fully deployed installed latch; elastic actuation force and folded cloth are unqualified'}}


@lru_cache(maxsize=4)
def shaft_geometry(s=UmbrellaSpec()):
    cq=_cq();w=_Work(14);d=layout(s);top,bottom=shaft_threads();z=d['shaft_top']
    stock=cyl(7.5,z-115,(0,0,115)).fuse(cyl(11.,4.,(0,0,710.)),cyl(11.5,2.,(0,0,117.)),
        top.male.shape.translate((0,0,z)),bottom.male.shape.translate((0,0,105.)),cyl(6.,2.,(0,0,113.)))
    cavity=cyl(6.2,z-130,(0,0,126))
    window=cq.Solid.makeBox(9.,5.2,25.,(3.8,-2.6,d['latch_top']-24.))
    root_bore=cyl(.85,16.,(-8.,0,d['latch_top']-31),(1,0,0))
    shaft=w.call('hollow shaft with owned threads shoulder and actual latch receiving window',lambda:Solid(stock.cut(cavity,window,root_bore)))
    return {'shaft':shaft,'evidence':{**w.evidence(),'outer_radius_mm':7.5,'bore_radius_mm':6.2,
        'top_thread':top.evidence,'handle_thread':bottom.evidence,'crown_shoulder_top_mm':714.,
        'latch_window':'Actual side opening and root-pin bores from same latch heights'}}


@lru_cache(maxsize=8)
def grip_geometry(g=GripSpec()):
    cq=_cq();w=_Work(12);_,pair=shaft_threads()
    edge=cq.Edge.makeSpline([cq.Vector(*p) for p in [(0,0,115),(0,0,75),(0,0,34),(-12,0,7),
        (-36,0,-1),(-57,0,12),(-62,0,35),(-60,0,55)]],
        tangents=(cq.Vector(0,0,-1),cq.Vector(.08,0,1)))
    wires=[]
    for k in range(15):
        f=k/14;rr=g.radius*(.94+.09*sin(pi*f));wires.append(cq.Wire.makeCircle(rr,edge.positionAt(f),edge.tangentAt(f)))
    blank=w.call('sculpted native hook grip from continuous centerline and shaped sections',lambda:cq.Solid.makeLoft(wires,ruled=False))
    tool=pair.female_cutter.shape.translate((0,0,105.))
    grip=w.call('hook grip matching native shaft receiver and entry relief',lambda:Solid(blank.cut(tool,cyl(6.2,2.2,(0,0,113.)))))
    ferrule=w.call('turned receiving ferrule seated around actual handle neck',lambda:Solid(ring(g.radius+.4,7.55,2.,115.)))
    return {'grip':grip,'ferrule':ferrule,'evidence':{**w.evidence(),'radius_mm':g.radius,
        'attachment':'Common-phase female thread in actual hook stock; shouldered shaft and neck ferrule',
        'handle_thread':pair.evidence,'not_qualified':['wood strength','torque or preload','wet grip behavior']}}


@lru_cache(maxsize=4)
def tip_authority(s=UmbrellaSpec()):
    cq=_cq();edge=meridian(s);p=edge.positionAt(.96);t=edge.tangentAt(.96)
    seat=cq.Vector(*support(s,.96));origin=seat+cq.Vector(0,0,.32)
    pair=threaded_pair(ThreadSpec(2.5,.45,1.4,.045,wall=.65))
    return {'point':p,'tangent':t,'seat':seat,'origin':origin,'pair':pair,
        'thread_cutter':frame(pair.female_cutter.shape,origin.toTuple(),(0,0,-1)),
        'cut_tool':cyl(1.35,8.,(origin.x,0,origin.z-4.))}


@lru_cache(maxsize=12)
def tip_geometry(s=UmbrellaSpec(),g=GoreSpec()):
    cq=_cq();w=_Work(14);edge=meridian(s);a=tip_authority(s)
    p=a['point'];t=a['tangent'];origin=a['origin'];pair=a['pair']
    # The sleeve is received on the real rib then formed against the actual
    # underside of both adjacent gores. No cylindrical stock crosses the cloth.
    blank=frame(cyl(3.8,42.,(0,0,-21.)),p.toTuple(),t.toTuple(),(0,1,0))
    receiver=pipe(edge,2.08);rib=pipe(edge,2.)
    above,below=gore_contact_tools(s,g)
    upper_tools=[above.rotate((0,0,0),(0,0,1),v) for v in (-22.5,22.5)]
    lower_tools=[below.rotate((0,0,0),(0,0,1),v) for v in (-22.5,22.5)]
    shell=blank.cut(receiver,a['thread_cutter'],*upper_tools)
    bond=receiver.cut(rib).intersect(blank).cut(a['thread_cutter'],*upper_tools)
    # Native vertical thickness and the vertical screw share one axis. The
    # underside of the button follows actual fabric tops rather than a tangent
    # plane. A neck inside the received fabric hole joins the thread to the cap.
    head=cyl(3.8,6.,(origin.x,0,origin.z-3.)).cut(*lower_tools)
    # The outer edge of this button reaches the reinforced hem. Consume the
    # actual received gore solid as well as the base forming surface so that
    # its real additional thickness forms the corresponding button relief.
    cloth=gore_geometry(s,g)['gore'].shape
    head=head.cut(*[cloth.rotate((0,0,0),(0,0,1),v) for v in (-22.5,22.5)])
    stem=frame(pair.male.shape,origin.toTuple(),(0,0,-1))
    neck=cyl(1.25,.4,(origin.x,0,origin.z))
    # The threaded button requires an accessible driver. The slot stops well
    # above the cloth-facing receiver and leaves the actual threaded stem intact.
    slot=cq.Solid.makeBox(6.2,.9,1.15,(origin.x-3.1,-.45,origin.z+2.0))
    button=head.fuse(stem,neck).cut(slot)
    return {'ferrule':w.call('rib-received ferrule formed below both actual canopy surfaces',lambda:Solid(shell)),
        'bond':w.call('actual cured tip bond received below both canopy surfaces',lambda:Solid(bond)),
        'button':w.call('vertical threaded retaining button received on actual canopy tops',lambda:Solid(button)),
        'evidence':{**w.evidence(),'joint_station':.96,'receiving_radius_mm':2.08,'rib_radius_mm':2.,
            'bond_radial_thickness_mm':.08,'tip_thread':pair.evidence,'screw_axis':[0,0,-1],
            'button_driver_slot_mm':{'length':6.2,'width':.9,'depth':1.0,'floor_above_thread_origin':2.0},
            'contact_formation':'Both adjacent actual gore faces form lower ferrule; actual gore solids including reinforced hems form upper button; vertical thickness sets stud origin',
            'retention':'Actual common-thread clamp and geometric bond layer; adhesive strength unqualified'}}


def section_native(solid,kind='shaft'):
    cq=_cq()
    if kind=='shaft':tool=cq.Solid.makeBox(120,90,900,(-60,-90.035,-40))
    else:raise ValueError('Only named central shaft section supported')
    return Solid(solid.shape.cut(tool))
