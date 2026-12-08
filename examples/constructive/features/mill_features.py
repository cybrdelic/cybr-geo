"""ATLAS 640: original native machine construction and its shared interfaces.

Dimensions are millimetres. This is an installed nominal geometry study: the
raceways, screw seats, clamp receivers and cable carrier are actual solids.
No claim of preload, cutting forces, lubrication, motor power or production
interchangeability follows from these authored families.
"""
from dataclasses import dataclass
from functools import lru_cache
from math import sin, cos, pi, sqrt, asin, isfinite, atan2
import numpy as np
from cybrgeo.solid import Solid, _cq
from cybrgeo.presentation import Part, Bundle, translation, rotation
from cybrgeo.detail_features import ThreadSpec, threaded_pair


@dataclass(frozen=True)
class MillSpec:
    rail_length_y:float=430.
    rail_length_x:float=570.
    rail_length_z:float=450.
    truck_pitch:float=160.
    ball_radius:float=1.8
    race_tool_radius:float=1.95
    race_half_length:float=20.
    race_return_radius:float=5.
    balls_per_circuit:int=26
    def admitted(self):
        return self==MillSpec.__new_default__()
    @staticmethod
    def __new_default__():
        return MillSpec()


def cyl(r,h,p=(0,0,0),axis=(0,0,1)):
    return _cq().Solid.makeCylinder(float(r),float(h),p,axis)


def box(x,y,z,p=(0,0,0)):
    return _cq().Solid.makeBox(x,y,z,p)


def rounded_box(x,y,z,r,p=(0,0,0),axis="Z"):
    return _cq().Workplane('XY').box(x,y,z,centered=(False,False,False)).edges("|"+axis).fillet(r).val().translate(p)


def ring(ro,ri,h,z=0):
    cq=_cq()
    return cq.Solid.extrudeLinear(cq.Wire.makeCircle(ro,(0,0,z),(0,0,1)),
        [cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))],(0,0,h))


def cut_many(shape, tools):
    return shape.cut(*tools) if tools else shape


def revolve(points):
    return _cq().Workplane('XZ').polyline(points).close().revolve(360,(0,0),(0,1)).val()


def circle_torus(R,r,z=0):
    cq=_cq()
    return cq.Solid.makeTorus(R,r,(0,0,z),(0,0,1))


def pipe(edge,r):
    cq=_cq();p=edge.positionAt(0);t=edge.tangentAt(0)
    return cq.Solid.sweep(cq.Wire.makeCircle(r,p,t),[],edge,makeSolid=True,isFrenet=False)


def section_profile(points, depth, plane='XZ'):
    return _cq().Workplane(plane).polyline(points).close().extrude(depth).val()


@lru_cache(maxsize=64)
def sphere(radius):
    return Solid(_cq().Solid.makeSphere(radius,angleDegrees1=-90,angleDegrees2=90,angleDegrees3=360))


@lru_cache(maxsize=64)
def annulus(ro,ri,h):
    return Solid(ring(ro,ri,h))


@lru_cache(maxsize=64)
def socket_bolt(d=5., length=12.):
    """Actual short shared native threaded tail; shoulder and hexagonal socket."""
    cq=_cq();pitch=.8 if d<=5 else 1.
    tail=min(8.,length)
    pair=threaded_pair(ThreadSpec(d,pitch,tail,clearance=.07,wall=1.8))
    grip=cyl(d/2,length-tail,(0,0,tail)) if length>tail else None
    head=cyl(d*.85,d*.65,(0,0,length))
    tool=cq.Workplane('XY',origin=(0,0,length+d*.28)).polygon(6,d*.82).extrude(d).val()
    stock=head.fuse(pair.male.shape)
    if grip is not None:stock=stock.fuse(grip)
    return Solid(stock.cut(tool)),pair


@lru_cache(maxsize=64)
def plain_socket_bolt(d=5., length=16.):
    # Kept for received through-bolts with separate native nuts. This constructor
    # always includes its actual threaded tail; it is not a decorative cylinder.
    return socket_bolt(d,length)[0]


@lru_cache(maxsize=32)
def lock_washer(d=5.):
    return Solid(ring(d*.95,d*.54,1.))


@lru_cache(maxsize=16)
def rail_geometry(length):
    """Native rectangular profiled rail with four longitudinal ball grooves.

    Nominal groove clearance is geometric; no industrial contact-angle or
    preload class is asserted. All truck circuits consume these same centers.
    """
    cq=_cq();profile=[(-10,0),(10,0),(10,4),(8.5,6),(10,8),(10,17),
                      (8.3,19),(-8.3,19),(-10,17),(-10,8),(-8.5,6),(-10,4)]
    # XZ workplane extrudes toward -Y. Move it so the rail spans y=0..length.
    rail=section_profile(profile,length).translate((0,length,0))
    grooves=[cyl(1.95,length+.4,(side*10,-.2,z),(0,1,0)) for side in (-1,1) for z in (9.,16.)]
    stations=rail_stations(length)
    holes=[cyl(2.75,22,(0,y,-1)) for y in stations]
    holes += [cyl(4.5,7.8,(0,y,12.2)) for y in stations]
    return Solid(rail.cut(*grooves,*holes))


def rail_stations(length):
    if length==570.:return tuple(5.+40*i for i in range(15))
    count=int((length-34)//40)+1
    start=(length-(count-1)*40)/2
    return tuple(start+40*i for i in range(count))


def race_point(s, side, z, fraction):
    """Arc-length parameterization of the actual four closed raceway axes."""
    straight=2*s.race_half_length;arc=pi*s.race_return_radius
    q=(fraction%1.)*(2*straight+2*arc)
    a=10.;b=20.;h=s.race_half_length;r=s.race_return_radius
    if q<straight:return (side*a,-h+q,z)
    q-=straight
    if q<arc:
        t=pi-q/r
        return (side*(15+r*cos(t)),h+r*sin(t),z)
    q-=arc
    if q<straight:return (side*b,h-q,z)
    q-=straight;t=q/r
    return (side*(15+r*cos(t)),-h-r*sin(t),z)


@lru_cache(maxsize=8)
def truck_geometry(s=MillSpec()):
    cq=_cq()
    # Four pairs of straight loaded/return channels, split along actual body and
    # molded end-cap boundaries. The receiving rail prism opens the underside.
    body=rounded_box(66,40,40,3,(-33,-20,4))
    receiver=box(20.6,80,21.5,(-10.3,-40,-1))
    grooves=[cyl(s.race_tool_radius,42,(side*x,-21,z),(0,1,0))
             for side in (-1,1) for x in (10.,20.) for z in (9.,16.)]
    mount=[cyl(2.8,45,(x,y,2)) for x in (-27,27) for y in (-12,12)]
    inserts=[cyl(4.45,6.2,(x,y,26)) for x in (-27,27) for y in (-12,12)]+[cyl(6.1,2.1,(x,y,23.9)) for x in (-27,27) for y in (-12,12)]
    body_stock=body.cut(receiver,*grooves,*mount,*inserts)
    cap_pair=threaded_pair(ThreadSpec(3.,.8,8.,clearance=.07,wall=1.8))
    for side in (-1,1):
        for x in (-24,24):
            for z in (8,33):
                tool=cap_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),-90*side).translate((x,side*16,z))
                body_stock=body_stock.cut(tool)
    body=Solid(body_stock)
    caps=[]
    for sign in (-1,1):
        cap=rounded_box(66,12,37,3,(-33,sign*26-6,4),axis="Y")
        # Torus center is midway between the loaded and return tracks. The
        # corresponding half lies in this cap and meets the body's channels.
        tools=[circle_torus(5,s.race_tool_radius,z).translate((side*15,sign*20,0))
               for side in (-1,1) for z in (9.,16.)]
        cap=cap.cut(receiver,*tools)
        cap=cap.cut(*[cyl(1.6,14,(x,sign*26-7,z),(0,1,0)) for x in (-24,24) for z in (8,33)])
        caps.append(Solid(cap))
    # Four native wipers conform to the rail-receiving opening; outside caps.
    wiper=rounded_box(66,1.2,37,2.5,(-33,-.6,4),axis="Y").cut(receiver,*[cyl(1.6,2,(x,-1,z),(0,1,0)) for x in (-24,24) for z in (8,33)])
    return {'body':body,'cap_front':caps[0],'cap_rear':caps[1],'wiper':Solid(wiper)}


@lru_cache(maxsize=4)
def casting_geometry():
    cq=_cq()
    # Stepped/chamfered eight-corner profiles form a flared ribbed casting.
    def outline(w,d,c,z):
        return cq.Wire.makePolygon([(x,y,z) for x,y in [(-w/2+c,-d/2),(w/2-c,-d/2),(w/2,-d/2+c),
          (w/2,d/2-c),(w/2-c,d/2),(-w/2+c,d/2),(-w/2,d/2-c),(-w/2,-d/2+c)]],close=True)
    base=cq.Solid.makeLoft([outline(790,630,30,48),outline(790,630,30,68),
        outline(728,586,26,135),outline(700,560,23,170)],ruled=False)
    envelope=base
    # Bottom cores leave a continuous rib lattice and real wall thickness.
    cores=[rounded_box(185,180,105,18,(x,y,38)) for x in (-305,-92,121) for y in (-230,3)]
    base=base.cut(*cores)
    # Y rail seats and mounting apertures are the same rail pattern authority.
    pads=[box(45,454,10,(x-22.5,-272,170)) for x in (-118,118)]
    base=base.fuse(box(80,40,10,(300,-280,160)),*pads,*[box(35,40,4,((390 if side>0 else-425),y-20,58)) for side in (-1,1) for y in (-180,180)])
    holes=[cyl(3.,90,(x,-260+y,100)) for x in (-118,118) for y in rail_stations(430)]
    holes += [cyl(4.45,6.1,(x,-260+y,174)) for x in (-118,118) for y in rail_stations(430)]
    holes += [cyl(6.1,2.1,(x,-260+y,171.9)) for x in (-118,118) for y in rail_stations(430)]
    base=base.cut(*holes,*[cyl(10.2,11,(x,y,47.5)) for x in (-325,325) for y in (-255,255)])
    base_pair=threaded_pair(ThreadSpec(5.,.8,8.,clearance=.07,wall=1.8))
    for x in (325,365):base=base.cut(base_pair.female_cutter.shape.translate((x,-260,162)))
    column_pair=threaded_pair(ThreadSpec(8.,1.,8.,clearance=.07,wall=1.8))
    for x in (-170,170):
        for y in (155,205,260):base=base.cut(column_pair.female_cutter.shape.translate((x,y,162)))
    # Column: tapered outer shell, open back core and actual forward rail lands.
    outer=cq.Solid.makeLoft([outline(310,220,20,170).translate((0,225,0)),
        outline(300,204,20,510).translate((0,250,0)),
        outline(265,188,18,925).translate((0,270,0))],ruled=False)
    core=rounded_box(216,210,680,18,(-108,220,210))
    column=outer.cut(core)
    # Integral rear core bridges join both side walls and the front web while
    # preserving open rear windows and the separate forward Z-drive bay.
    for z in (340.,535.,755.):
        web=box(270,151,18,(-135,211,z)).intersect(outer)
        window=rounded_box(148,133,22,12,(-74,244,z-2))
        column=column.fuse(web.cut(window))
    # Rail mounting land front face y=190, no independent visual alignment.
    lands=[box(38,55,470,(x-19,190,390)) for x in (-85,85)]
    column=column.fuse(*lands,box(11,64,36,(130,228,842)))
    for y in (240,280):column=column.cut(base_pair.female_cutter.shape.rotate((0,0,0),(0,1,0),90).translate((133,y,860)))
    zholes=[cyl(3.,70,(x,185,400+y),(0,1,0)) for x in (-85,85) for y in rail_stations(450)]
    zholes += [cyl(4.45,6.1,(x,190,400+y),(0,1,0)) for x in (-85,85) for y in rail_stations(450)]
    zholes += [cyl(6.1,2.1,(x,196,400+y),(0,1,0)) for x in (-85,85) for y in rail_stations(450)]
    column=column.cut(*zholes,cyl(8.3,454,(0,170,398)),box(71,67,52,(-35.5,136.5,607)),
        box(92,94,165,(-46,123,237)),box(66,70,26,(-33,135,848)))
    # Bolted column flange and bed are co-seated at z=170.
    flange=rounded_box(360,245,25,16,(-180,130,170))
    flangeholes=[cyl(4.5,29,(x,y,168)) for x in (-170,170) for y in (155,205,260)]
    flange=flange.cut(*flangeholes)
    return {'bed':Solid(base),'column':Solid(column.fuse(flange)),'bed_envelope':Solid(envelope)}


@lru_cache(maxsize=4)
def saddle_geometry():
    # Mount seats at the four Y truck top planes, then X rail authority above.
    saddle=rounded_box(610,278,30,12,(-305,-189,224))
    saddle=saddle.fuse(box(120,63,11.5,(-420,-79,238)),box(120,63,11.5,(300,-79,238)),box(44,125,6,(-322,60,248)))
    carrier_pair=threaded_pair(ThreadSpec(5.,.8,8.,clearance=.07,wall=1.8))
    for x,y,z in ((272,-174,246),(288,-174,246),(-300,130,246),(-300,170,246)):
        saddle=saddle.cut(carrier_pair.female_cutter.shape.translate((x,y,z)),cyl(2.8,2,(x,y,z+8)))
    saddle=saddle.cut(*[rounded_box(125,165,18,8,(x,-134,222)) for x in (-250,-60,130)])
    # Y-truck actual bolt receivers: default y stations -130 and30.
    holes=[cyl(2.8,34,(rx+dx,cy+dy,222)) for rx in (-118,118) for cy in (-130,30)
           for dx in (-27,27) for dy in (-12,12)]
    holes += [cyl(5.,7,(rx+dx,cy+dy,248)) for rx in (-118,118) for cy in (-130,30) for dx in (-27,27) for dy in (-12,12)]
    # X rails run x=-285..285, their local x cross direction maps to -Y.
    holes += [cyl(3.,34,(-285+t,ry,222)) for ry in (-138,38) for t in rail_stations(570)]
    holes += [cyl(2.8,17,(x,y,239)) for x in (-27,27) for y in (-65,-45)]
    holes += [cyl(4.45,6.1,(-285+t,ry,248)) for ry in (-138,38) for t in rail_stations(570)]
    holes += [cyl(6.1,2.1,(-285+t,ry,245.9)) for ry in (-138,38) for t in rail_stations(570)]
    return Solid(saddle.cut(*holes,box(72,68,8,(-54,-84,247))))


@lru_cache(maxsize=4)
def table_geometry():
    table=rounded_box(680,300,40,8,(-340,-200,298))
    slots=[]
    for y in (-155,-85,-15,55):
        slots += [box(684,12,24,(-342,y-6,316)),box(684,24,10,(-342,y-12,307))]
    # Actual X-truck upper mounting pattern, counterbored below slot mouths.
    holes=[cyl(2.8,44,(cx+dy,ry-dx,296)) for cx in (-145,135) for ry in (-138,38)
           for dx in (-27,27) for dy in (-12,12)]
    holes += [cyl(4.5,6,(cx+dy,ry-dx,332)) for cx in (-145,135) for ry in (-138,38)
           for dx in (-27,27) for dy in (-12,12)]
    holes += [cyl(2.8,25,(x,y,314)) for x in (-35,-10) for y in (-70,-30)]
    carrier_pair=threaded_pair(ThreadSpec(5.,.8,8.,clearance=.07,wall=1.8))
    table=table.cut(*[carrier_pair.female_cutter.shape.translate((x,80,330)) for x in (-316,-284)])
    return Solid(table.cut(*slots,*holes,box(72,68,18,(-54,-84,297))))


@lru_cache(maxsize=4)
def head_geometry():
    cq=_cq()
    # Front narrowing loft and rounded rear webs provide a readable cast form.
    profiles=[]
    for z,w,front in [(505,190,-103),(535,250,-123),(715,265,-123),(753,230,-105)]:
        pts=[(-w/2+16,front),(w/2-16,front),(w/2,front+16),(w/2,125),(w/2-16,141),
             (-w/2+16,141),(-w/2,125),(-w/2,front+16)]
        profiles.append(cq.Wire.makePolygon([(x,y,z) for x,y in pts],close=True))
    shell=cq.Solid.makeLoft(profiles,ruled=False)
    shell=shell.cut(cyl(60.2,270,(0,-42,495)))
    # Rear pocket and side windows leave actual connected structural webs.
    shell=shell.cut(rounded_box(170,115,175,15,(-85,12,548)))
    # Mounting land joins at truck top face y=146.
    plate=rounded_box(234,12,280,8,(-117,134,505),axis="Y")
    holes=[cyl(2.8,25,(rx+dx,130,cz+dy),(0,1,0)) for rx in (-85,85) for cz in (545,720)
           for dx in (-27,27) for dy in (-12,12)]
    plate=plate.cut(*holes)
    shell=shell.fuse(plate).cut(*holes,cyl(30.2,6.2,(0,170,600.9)))
    shell=shell.cut(*[cyl(2.8,14,(x,133,z),(0,1,0)) for x in (-27,27) for z in (620,644)])
    shell=shell.cut(*[cyl(5.,264,(x,-130,z),(0,1,0)) for x in (-27,27) for z in (620,644)])
    shell=shell.cut(*[cyl(5.,270,(rx+dx,-130,cz+dy),(0,1,0)) for rx in (-85,85) for cz in (545,720) for dx in (-27,27) for dy in (-12,12)])
    mount_pair=threaded_pair(ThreadSpec(5.,.8,8.,clearance=.07,wall=1.8))
    for x in (-49.5,49.5):
        for y in (-91.5,7.5):
            shell=shell.cut(mount_pair.female_cutter.shape.translate((x,y,742)),cyl(2.8,5,(x,y,750)))
    shell=shell.cut(rounded_box(132.4,104.4,6.2,8.2,(-66.2,32.8,747)),cyl(8.2,17,(0,85,738)))
    for x in (-33,33):
        for y in (52,118):shell=shell.cut(cyl(6.2,8.1,(x,y,738.9)))
    for x in (-55,55):
        for y in (45,125):shell=shell.cut(mount_pair.female_cutter.shape.translate((x,y,740)),cyl(2.8,7,(x,y,748)))
    for y in (110,125):shell=shell.cut(mount_pair.female_cutter.shape.translate((100,y,745)))
    cover=rounded_box(230,2.5,142,9,(-115,-126,564),axis="Y")
    cover=cover.cut(*[cyl(2.8,5,(x,-128,z),(0,1,0)) for x in (-99,99) for z in (579,691)])
    # The common planar cover interface cuts an actual perimeter seat and
    # service aperture into the curved casting; it never lies buried in it.
    shell=shell.cut(rounded_box(230.4,30,142.4,9.2,(-115.2,-153.5,563.8),axis='Y'),
                   rounded_box(180,30,104,8.,(-90,-124,583),axis='Y'))
    for x in (-99,99):
        for z in (579,691):
            shell=shell.cut(mount_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),90).translate((x,-112,z)),
                           cyl(2.8,8,(x,-128,z),(0,1,0)))
    return {'head_casting':Solid(shell),'front_cover':Solid(cover)}


@lru_cache(maxsize=8)
def foot_geometry():
    rubber=Solid(revolve([(0,0),(40,0),(44,5),(44,12),(38,18),(0,18)]))
    shoe=Solid(ring(34,7,8,18))
    pair=threaded_pair(ThreadSpec(12.,1.5,16.,clearance=.1,wall=4.,female_length=8.,female_z=8.))
    stem=Solid(cyl(6,14,(0,0,26)).fuse(cyl(12,5,(0,0,26)),pair.male.shape.translate((0,0,40))))
    insert=Solid(pair.female.shape.translate((0,0,40)).fuse(ring(12,6.2,2,46)))
    return {'pad':rubber,'shoe':shoe,'stem':stem,'received_insert':insert}


@lru_cache(maxsize=8)
def bearing_geometry(inner=18.,outer=40.,ball_r=4.,count=20):
    center=(inner+outer)/2-2
    torus=circle_torus(center,ball_r+.1)
    outside=Solid(ring(outer,center+2,10,-5).cut(torus))
    inside=Solid(ring(center-2,inner+.1,10,-5).cut(torus))
    cage=ring(center+ball_r+2,center-ball_r-2,2,-1)
    holes=[cyl(ball_r+.1,4,((center*cos(2*pi*i/count)),center*sin(2*pi*i/count),-2)) for i in range(count)]
    cage=Solid(cage.cut(*holes))
    return {'outer':outside,'inner':inside,'cage':cage,'radius':center,'ball':sphere(ball_r),'count':count}


@lru_cache(maxsize=4)
def spindle_geometry():
    # Shared axial authorities: housing/shaft bearing faces and an actually
    # captured slotted collet with its threaded retaining nut.
    housing_stock=revolve([(40.1,480),(48,480),(60,495),(60,720),(51,745),(40.1,745)])
    flange=ring(78,59.8,10,703)
    flange=flange.cut(*[cyl(2.8,12,(x,y,702)) for x in (-49.5,49.5) for y in (-49.5,49.5)])
    # Both bearing packs enter from the open top, above the integral lower
    # shoulder. The removable upper sleeve is retained by the bolted cover.
    housing_stock=housing_stock.fuse(flange,ring(40.2,32.5,6,544))
    cover_pair=threaded_pair(ThreadSpec(4.,.8,8.,clearance=.07,wall=1.8))
    for x,y in ((45,0),(-45,0),(0,45),(0,-45)):
        housing_stock=housing_stock.cut(cover_pair.female_cutter.shape.translate((x,y,739)))
    nose_pair=threaded_pair(ThreadSpec(3.,.8,8.,clearance=.07,wall=1.8))
    for x,y in ((44,0),(-44,0),(0,44),(0,-44)):
        housing_stock=housing_stock.cut(nose_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),180).translate((x,y,488)))
    housing=Solid(housing_stock)
    shaft_stock=revolve([(4.1,465),(18,465),(18,548),(22,548),(22,550),(18,550),(18,695),
                          (18,735),(4.1,735)])
    pair=threaded_pair(ThreadSpec(24.,1.,12.,clearance=.07,wall=3.))
    # Parent-owned band removal preserves every native thread valley.
    shaft_stock=shaft_stock.cut(ring(18.1,pair.spec.root_radius,12,465))
    shaft_stock=shaft_stock.fuse(pair.male.shape.translate((0,0,465)))
    shaft_stock=shaft_stock.cut(cyl(8.15,13,(0,0,465)),cyl(4.1,272,(0,0,464)))
    shaft_stock=shaft_stock.fuse(cyl(8,101,(0,0,735)),cyl(12,2,(0,0,814)))
    shaft_stock=shaft_stock.cut(box(3.2,3,12,(6.5,-1.5,816)),ring(8.1,6.8,1.5,832),
                               ring(18.1,16.8,1.5,695))
    shaft=Solid(shaft_stock)
    outer_spacer=Solid(ring(40.,32.5,125,560))
    inner_spacer=Solid(ring(22.,18.1,125,560))
    upperseat=Solid(ring(40.,32.5,50,695))
    shaft_clip=Solid(ring(21,17,1.3,695.1).cut(box(23,5,3,(0,-2.5,694))))
    top_stock=revolve([(18.2,745),(51,745),(51,752),(50,753),(18.2,753)])
    top=Solid(top_stock.cut(*[cyl(2.3,10,(x,y,744)) for x,y in ((45,0),(-45,0),(0,45),(0,-45))]))
    bottom_stock=revolve([(20.3,465),(38,465),(48,470),(48,480),(20.3,480)])
    bottom=Solid(bottom_stock.cut(*[cyl(1.7,12,(x,y,469)) for x,y in ((44,0),(-44,0),(0,44),(0,-44))],
        *[cyl(3.1,7,(x,y,468)) for x,y in ((44,0),(-44,0),(0,44),(0,-44))]))
    collet=Solid(revolve([(4.,447),(6.5,447),(8,460),(8,478),(4.,478)]).cut(
        *[box(.65,20,26,(-.325,-10,446)).rotate((0,0,0),(0,0,1),a) for a in (0,60,120)]))
    nutstock=revolve([(6.4,442),(16,442),(20,449),(20,483),(18.3,488),(18.2,488),
        (18.2,477),(11.4,477),(11.4,465),(8.2,460),(6.65,447),(6.4,447)])
    nut=Solid(nutstock.cut(pair.female_cutter.shape.translate((0,0,465)),
        *[box(6,7,11,(16,-3.5,450)).rotate((0,0,0),(0,0,1),a) for a in range(0,360,60)]))
    return {'housing':housing,'shaft':shaft,'outer_spacer':outer_spacer,'inner_spacer':inner_spacer,'upperseat':upperseat,'shaft_clip':shaft_clip,
            'top_cover':top,'nose':bottom,'collet':collet,'collet_nut':nut}


@lru_cache(maxsize=8)
def cutter_geometry(diameter=8.,stickout=44.):
    if diameter!=8. or not 34<=stickout<=58:raise ValueError('8mm collet family and stickout34..58mm required')
    tip=COLLET_GRIP[0]-stickout
    if tip+SPINDLE_RAISE<=VISE_TOP+15:raise ValueError('Installed rest tip requires15mm fixture clearance')
    cq=_cq();r=diameter/2
    stock=cyl(r,COLLET_GRIP[1]+17-tip,(0,0,tip))
    tools=[]
    for a in (0,90,180,270):
        helix=cq.Wire.makeHelix(40,28,r*.88).rotate((0,0,0),(0,0,1),a).translate((0,0,tip))
        p=helix.positionAt(0);t=helix.tangentAt(0)
        tools.append(cq.Solid.sweep(cq.Wire.makeCircle(r*.38,p,t),[],helix,makeSolid=True,isFrenet=True))
    return Solid(stock.cut(*tools))


@lru_cache(maxsize=16)
def motor_geometry(length=94.,shaft_extension=15.):
    if length!=94. or shaft_extension not in (15.,32.):
        raise ValueError('Installed motor family requires a94mm body and15/32mm front shaft extension')
    if shaft_extension==32.:
        # The spindle's longer rotor does not duplicate its identical case,
        # end caps, bush seats, winding loop, key or stator definitions.
        shared=motor_geometry(length,15.)
        rotor=cyl(19,length-20,(0,0,10)).fuse(cyl(8,length+shaft_extension+15,(0,0,-15)),cyl(12,2,(0,0,103)))
        rotor=rotor.cut(box(3.2,3,12,(6.5,-1.5,105)),ring(8.1,6.8,1.5,121))
        return {**shared,'rotor':Solid(rotor)}
    cq=_cq()
    body=rounded_box(88,88,length,7,(-44,-44,0))
    cavity=cyl(35,length+2,(0,0,-1))
    # Fin channels are actual longitudinal receiving cuts into the extrusion.
    fins=[]
    for a in (0,90,180,270):
        for x in (-29,-19,-9,1,11,21):
            fins.append(box(5,9,length-8,(x,38,4)).rotate((0,0,0),(0,0,1),a))
    mounting=[cyl(2.8,length+4,(x,y,-2)) for x in (-33,33) for y in (-33,33)]
    keyway=box(3.2,4.2,length+2,(33.4,-2.1,-1))
    body=Solid(body.cut(cavity,*fins,*mounting,keyway))
    end=rounded_box(88,88,8,7,(-44,-44,0)).cut(cyl(12,10,(0,0,-1)),
        *[cyl(2.8,10,(x,y,-1)) for x in (-33,33) for y in (-33,33)])
    stator=Solid(ring(35,20,length-16,8).cut(keyway,*[cyl(4.2,length-18,(28*cos(2*pi*i/16),28*sin(2*pi*i/16),9)) for i in range(16)]))
    rotor_stock=cyl(19,length-20,(0,0,10)).fuse(cyl(8,length+shaft_extension+15,(0,0,-15)))
    rotor_stock=rotor_stock.cut(cyl(1.6,2,(6.8,0,106),(1,0,0)))
    rotor=Solid(rotor_stock)
    # One native conductor loop per stator tooth, actually received in reserved
    # annular space. Electrical winding count/commutation are not qualified.
    edge=cq.Workplane('XZ').ellipse(3.,(length-28)/2).wire().val().translate((28,0,length/2))
    winding=Solid(pipe(edge,.85))
    # Cap, rotor and stator planes construct a received support stack. Bronze
    # bushes use nominal press seats and0.1mm radial running clearance. The
    # two thrust sleeves bound the rotor when the end caps are bolted closed.
    return {'case':body,'end':Solid(end),'stator':stator,'rotor':rotor,'winding':winding,
            'shaft_bush':Solid(ring(12,8.1,8)),
            'rotor_thrust':Solid(ring(11,8.1,10)),
            'stator_spacer':Solid(ring(35,20.5,8)),
            'stator_key':Solid(box(3.,4.,length-16.2,(33.5,-2.,8.1)))}


@dataclass(frozen=True)
class ChainSpec:
    pitch:float=20.
    straight_links:int=9
    bend_links:int=8
    def __post_init__(self):
        if self.pitch!=20 or self.straight_links!=9 or self.bend_links!=8:raise ValueError('Authored26link carrier family')
    @property
    def bend_radius(self):return self.pitch/(2*sin(pi/(2*self.bend_links)))
    @property
    def count(self):return 2*self.straight_links+self.bend_links


def chain_points(s=ChainSpec()):
    a=s.straight_links*s.pitch;r=s.bend_radius
    pts=[(i*s.pitch,0,0) for i in range(s.straight_links+1)]
    for i in range(1,s.bend_links+1):
        t=pi*i/s.bend_links
        pts.append((a+r*sin(t),0,r*(1-cos(t))))
    pts.extend((a-i*s.pitch,0,2*r) for i in range(1,s.straight_links+1))
    return pts


@lru_cache(maxsize=4)
def chain_link_geometry(parity=0):
    cq=_cq();s=ChainSpec();p=s.pitch
    # Alternating lateral layers let adjacent link ears occupy their received
    # clevis gaps. Identical coplanar overlapping disks are not used.
    side_y=23.5 if parity==0 else 19.7
    side=cq.Workplane('XZ').moveTo(0,-7).lineTo(p,-7).threePointArc((p+7,0),(p,7)).lineTo(0,7).threePointArc((-7,0),(0,-7)).close().extrude(3.).val()
    side=side.cut(cyl(2.1,5,(0,-4,0),(0,1,0)),cyl(2.1,5,(p,-4,0),(0,1,0)))
    # Crossbars seat in actual shallow pockets on the inside of side plates.
    side=side.cut(box(6,1.2,3,(7,-1.2,4)),box(6,1.2,3,(7,-1.2,-7)))
    bar=Solid(box(6,2*side_y+1.6,3,(7,-side_y-.8,4)))
    low=Solid(box(6,2*side_y+1.6,3,(7,-side_y-.8,-7)))
    pin=Solid(cyl(2,53,(0,-26.5,0),(0,1,0)).fuse(cyl(3.1,1.2,(0,-27.7,0),(0,1,0)),cyl(3.1,1.2,(0,26.5,0),(0,1,0))))
    return {'side':Solid(side),'bar':bar,'low':low,'pin':pin,'side_y':side_y}


@lru_cache(maxsize=8)
def chain_cable_geometry(offset=0.,radius=2.6):
    cq=_cq();points=chain_points();r=ChainSpec().bend_radius;L=180.
    pts=[cq.Vector(0,offset,0),cq.Vector(L/2,offset,0),cq.Vector(L,offset,0)]
    for i in range(1,17):
        t=pi*i/16;pts.append(cq.Vector(L+r*sin(t),offset,r*(1-cos(t))))
    pts.extend([cq.Vector(L/2,offset,2*r),cq.Vector(0,offset,2*r)])
    edge=cq.Edge.makeSpline(pts,tangents=(cq.Vector(1,0,0),cq.Vector(-1,0,0)))
    return Solid(pipe(edge,radius))


@lru_cache(maxsize=16)
def screw_drive(length=360.,diameter=16.):
    # A continuous native screw with bounded40turn family; its helical flank is
    # authored once per axis length. The matching nut uses the same phase.
    pitch=length/48.
    cq=_cq();r=diameter/2;root=r-1.2
    wire=cq.Wire.makeHelix(pitch,length,r-1.2)
    profile=cq.Wire.makePolygon([(root-.1,0,-.85),(r,0,-.35),(r,0,.35),(root-.1,0,.85)],close=True)
    ridge=cq.Solid.sweep(profile,[],wire,makeSolid=True,isFrenet=True)
    core=cyl(root,length)
    screw=Solid(core.fuse(ridge))
    # Outside the threaded working span, explicit end journals and drive flats.
    journal=Solid(cyl(6,22,(0,0,-22)))
    return {'screw':screw,'journal':journal,'pitch':pitch}


@lru_cache(maxsize=8)
def vise_geometry():
    base=rounded_box(240,166,20,7,(-120,-83,338))
    # Four heel holes line up with actual table T-slot nuts (y=-85,+55 global).
    for x in (-96,96):
        for y in (-35,35):base=base.cut(cyl(4.3,24,(x,y,336)))
    fixed=rounded_box(212,32,65,5,(-106,-66,358))
    guide=box(150,102,13,(-75,-34,358))
    fixed=fixed.fuse(guide).cut(cyl(7,150,(0,-70,382),(0,1,0)))
    jaw=box(210,8,25,(-105,-34,398))
    jaw=jaw.cut(*[cyl(3.3,11,(x,-36,410),(0,1,0)) for x in (-75,75)],
                *[cyl(5.8,7,(x,-32,410),(0,1,0)) for x in (-75,75)])
    jaw_pair=threaded_pair(ThreadSpec(6.,1.,8.,clearance=.07,wall=1.8))
    for x in (-75,75):
        fixed=fixed.cut(jaw_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),-90).translate((x,-42,410)))
    moving=rounded_box(208,28,57,5,(-104,0,366)).cut(box(150.4,31,13.2,(-75.2,-1,365.8)))
    moving=moving.cut(cyl(7,31,(0,-1,382),(0,1,0)),cyl(9.2,12,(0,0,382),(0,1,0)))
    ret_pair=threaded_pair(ThreadSpec(3.,.8,8.,clearance=.07,wall=1.8))
    for x in (-12,12):
        moving=moving.cut(ret_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),90).translate((x,6,382)))
    movingjaw=box(210,8,25,(-105,-8,398)).cut(*[cyl(3.3,11,(x,-9,410),(0,1,0)) for x in (-75,75)],
                *[cyl(5.8,7,(x,-9,410),(0,1,0)) for x in (-75,75)])
    for x in (-75,75):
        moving=moving.cut(jaw_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),90).translate((x,8,410)))
    return {'base':Solid(base),'fixed':Solid(fixed),'fixed_jaw':Solid(jaw),'moving':Solid(moving),'moving_jaw':Solid(movingjaw)}


@lru_cache(maxsize=4)
def chip_pan():
    # Four native formed walls join the drained tray; real rim thickness.
    outer=rounded_box(880,740,34,30,(-440,-390,62))
    inner=rounded_box(867,727,35,25,(-433.5,-383.5,68))
    return Solid(outer.cut(inner).cut(casting_geometry()['bed_envelope'].shape).cut(cyl(10,10,(415,270,60))))


@lru_cache(maxsize=4)
def side_cover(side=1):
    # Constant-thickness folded-looking side panel with actual ventilation slots.
    panel=rounded_box(2.2,135,440,12.,(side*152,231,400),axis="X")
    cuts=[rounded_box(8,60,5,2.,(side*152-3,260,460+i*16)) for i in range(18)]
    return Solid(panel.cut(*cuts))


@lru_cache(maxsize=4)
def control_geometry():
    body=rounded_box(175,45,230,12,(-87.5,-22.5,-115),axis="Y")
    bezel=rounded_box(150,4,155,6,(-75,-26.5,-65),axis="Y")
    screen=rounded_box(136,2,141,4,(-68,-28.5,-58),axis="Y")
    body=body.cut(rounded_box(140,38,185,8,(-70,-25,-90),axis="Y"))
    return {'housing':Solid(body),'bezel':Solid(bezel),'screen':Solid(screen)}

# A single spindle/fixture authority fixes these assembly planes. Tool geometry
# uses the same collet grip interval; the installed rest tip clears the vise.
SPINDLE_RAISE=50.
COLLET_GRIP=(447.,478.)
VISE_TOP=423.


@lru_cache(maxsize=8)
def mount_insert(d=5.,length=8.):
    pair=threaded_pair(ThreadSpec(d,.8 if d<=5 else 1.,length,clearance=.07,wall=1.8))
    insert=Solid(pair.female.shape.fuse(ring(d*1.2,d*.54,2)))
    return insert,pair


@lru_cache(maxsize=8)
def t_slot_nut():
    pair=threaded_pair(ThreadSpec(8.,1.,8.,clearance=.07,wall=1.8))
    stock=rounded_box(22,20,8,2.,(-11,-10,0))
    return Solid(stock.cut(pair.female_cutter.shape))


@lru_cache(maxsize=8)
def coolant_nozzle():
    cq=_cq();edge=cq.Edge.makeSpline([cq.Vector(0,0,0),cq.Vector(8,0,-12),cq.Vector(18,0,-28),cq.Vector(24,0,-50)])
    return Solid(pipe(edge,4).cut(pipe(edge,2.4)))


@lru_cache(maxsize=8)
def native_label(text,size,width,height):
    """Single native engraved identification plate; characters are cuts."""
    cq=_cq();plate=rounded_box(width,2,height,2.,(-width/2,-1,-height/2),axis='Y')
    lettering=cq.Workplane('XZ',origin=(0,-.45,0)).text(text,size,.8,font='DejaVu Sans',kind='bold',halign='center',valign='center',combine=True).val()
    return Solid(plate.cut(lettering))


@lru_cache(maxsize=8)
def axis_drive(length=430.,station=169.,kind="y"):
    cq=_cq();pitch=length/48.;root=6.8;major=8.
    def helix_tool(extra):
        path=cq.Wire.makeHelix(pitch,length,root)
        profile=cq.Wire.makePolygon([(root-.1,0,-.85-extra),(major+extra,0,-.35-extra),
            (major+extra,0,.35+extra),(root-.1,0,.85+extra)],close=True)
        return cq.Solid.sweep(profile,[],path,makeSolid=True,isFrenet=True)
    male_ridge=helix_tool(0.)
    screw_stock=cyl(root,length).fuse(male_ridge,cyl(6,36,(0,0,-36)),cyl(6,24,(0,0,length)))
    screw_stock=screw_stock.cut(cyl(1.6,2,(4.8,0,-28),(1,0,0)))
    screw=Solid(screw_stock)
    receiver=cyl(root+.14,length+.5,(0,0,-.25)).fuse(helix_tool(.14))
    nutstock=cyl(22,42,(0,0,station)).fuse(cyl(30,6,(0,0,station)))
    boltcenters=[(26*cos(pi/4+i*pi/2),26*sin(pi/4+i*pi/2)) for i in range(4)]
    nut=Solid(nutstock.cut(receiver,*[cyl(2.8,8,(x,y,station-1)) for x,y in boltcenters]))
    # Flange support and actual receiving bore; the corresponding stock pockets
    # are emitted by the named parent constructors, never a post-build scan.
    cx0=-33. if kind=="x" else-35.
    cy0=-36. if kind=="y" else-24. if kind=="z" else-33.
    carrier=rounded_box(35-cx0,33-cy0,50,4.,(cx0,cy0,station+6))
    carrier=carrier.cut(cyl(22.2,52,(0,0,station+5)))
    pair=threaded_pair(ThreadSpec(5.,.8,8.,clearance=.07,wall=1.8))
    for x,y in boltcenters:
        carrier=carrier.cut(cyl(2.8,20,(x,y,station-1)),pair.female_cutter.shape.rotate((0,0,0),(1,0,0),180).translate((x,y,station+26)))
    # The parent seats and these local taps share the same mount authorities.
    if kind=='y':
        for x in (-27,27):
            for z in (195,215):carrier=carrier.cut(pair.female_cutter.shape.rotate((0,0,0),(1,0,0),90).translate((x,-28,z)))
    elif kind=='x':
        for y in (-20,20):
            for z in (355,380):carrier=carrier.cut(pair.female_cutter.shape.rotate((0,0,0),(0,1,0),-90).translate((-25,y,z)))
    else:
        for x in (-27,27):
            for z in (220,244):carrier=carrier.cut(pair.female_cutter.shape.rotate((0,0,0),(1,0,0),90).translate((x,-8,z)),cyl(2.8,8.2,(x,-24,z),(0,1,0)))
    endjournal=Solid(cyl(6,24,(0,0,-24)))
    coupler=Solid(cyl(15,25.7,(0,0,-49.7)).fuse(box(2,8,6,(13,-4,-49)),box(2,8,6,(13,-4,-31))).cut(cyl(8.15,12,(0,0,-50)),cyl(6.15,16,(0,0,-39)),
       box(1.2,35,12,(-.6,-17.5,-44))))
    coupling_stock=coupler.shape
    clamp_pair=threaded_pair(ThreadSpec(3.,.8,8.,clearance=.07,wall=1.8))
    for x,z in ((7.,-46.),(5.,-28.)):
        coupling_stock=coupling_stock.cut(clamp_pair.female_cutter.shape.rotate((0,0,0),(0,1,0),90).translate((x,0,z)),cyl(1.6,3,(13,0,z),(1,0,0)))
    coupler=Solid(coupling_stock)
    support_core=rounded_box(65,63,20,6.,(-32.5,-29,-18)).cut(cyl(6.2,22,(0,0,-19)),cyl(15.2,12,(0,0,-18)))
    cap=ring(21,6.2,5,-23)
    cap_pair=threaded_pair(ThreadSpec(3.,.8,8.,clearance=.07,wall=1.8))
    for x,y in ((18,0),(-18,0),(0,18),(0,-18)):
        cap=cap.cut(cyl(1.6,7,(x,y,-24)))
        support_core=support_core.cut(cap_pair.female_cutter.shape.rotate((0,0,0),(1,0,0),180).translate((x,y,-7)),cyl(1.6,4,(x,y,-19)))
    motor_flange=rounded_box(90,90,6,6.,(-45,-45,-50)).cut(cyl(16.1,8,(0,0,-51)),*[cyl(2.8,8,(x,y,-51)) for x in (-33,33) for y in (-33,33)])
    ribs=[box(8,8,26,(x,y,-44)) for x in (-30,22) for y in (-28,20)]
    support=Solid(support_core.fuse(motor_flange,*ribs))
    bearing=Solid(ring(15,6.1,12,-18))
    return {'screw':screw,'nut':nut,'carrier':Solid(carrier),'journal':endjournal,
            'coupling':coupler,'support':support,'support_cap':Solid(cap),'free_support':Solid(support_core),'end_bearing':bearing,'bolt_centers':boltcenters,
            'pitch':pitch,'station':station,'receiver':receiver}


@lru_cache(maxsize=4)
def spindle_drive_geometry():
    # Both pulleys use one positive key and one received split retaining clip.
    wheel=revolve([(8.15,866),(33,866),(33,868),(30,868),(30,880),(33,880),(33,882),(8.15,882)])
    wheel=wheel.cut(box(3.2,3.0,12,(6.5,-1.5,866)))
    key=Solid(box(2.8,2.8,10,(6.6,-1.4,867)))
    clip=ring(11,7,1.2,882.15).cut(box(13,5,3,(0,-2.5,881)))
    cq=_cq()
    def capsule(r):
        return cq.Workplane('XY').moveTo(-r,-42).lineTo(-r,85).threePointArc((0,85+r),(r,85)).lineTo(r,-42).threePointArc((0,-42-r),(-r,-42)).close().wire().val()
    belt=Solid(cq.Solid.extrudeLinear(capsule(32),[capsule(30)],(0,0,12)).translate((0,0,868)))
    return {'pulley':Solid(wheel),'key':key,'clip':Solid(clip),'belt':belt}


@lru_cache(maxsize=4)
def vise_drive_geometry():
    cq=_cq();pair=threaded_pair(ThreadSpec(12.,2.,80.,clearance=.1,wall=3.,female_length=12.,female_z=42.))
    # Family axis is local+Y, atz382. The working thread spansy0..80.
    journal=cyl(6,110,(0,0,-110)).fuse(cyl(9,4,(0,0,-72)),cyl(9,2,(0,0,-89)))
    journal=journal.cut(ring(6.1,5.2,1.5,-32))
    # Handwheel has actual spoke openings, a receivedkey and journal bore.
    wheel=ring(34,25,6,-100).fuse(cyl(13,16,(0,0,-105)))
    spokes=[box(28,5,6,(0,-2.5,-100)).rotate((0,0,0),(0,0,1),a) for a in (0,120,240)]
    wheel=wheel.fuse(*spokes).cut(cyl(6.1,18,(0,0,-106)))
    keyway=box(2.5,2.5,10,(4.8,-1.25,-103))
    wheel=wheel.cut(keyway);journal=journal.cut(keyway)
    key=Solid(box(2.3,2.3,9.6,(4.9,-1.15,-102.8)))
    # Explicit journal crosspin retains the keyed wheel against axial departure.
    pinhole=cyl(1.4,30,(-15,0,-107),(1,0,0));journal=journal.cut(pinhole)
    pin=Solid(cyl(1.3,15,(-7.5,0,-107),(1,0,0)).fuse(cyl(2,1,(-8.5,0,-107),(1,0,0)),cyl(2,1,(7.5,0,-107),(1,0,0))))
    knob=Solid(cyl(5,24,(27,0,-124)).fuse(cyl(3,6,(27,0,-100)),cyl(4,1,(27,0,-94))))
    wheel=wheel.cut(cyl(3.1,8,(27,0,-101)))
    clip=Solid(ring(8.5,5.4,1.3,-31.9).cut(box(10,3,3,(0,-1.5,-33))))
    bushfront=Solid(ring(7,6.1,8,-66).fuse(ring(10,6.1,2,-68)))
    bushback=Solid(ring(7,6.1,8,-42).fuse(ring(10,6.1,2,-34)))
    nut=pair.female.shape.fuse(ring(12,6.2,2,40))
    nut=nut.cut(*[cyl(1.7,3,(x,0,39.5)) for x in (-12,12)])
    retainer=ring(15,6.2,3,37).cut(*[cyl(1.6,5,(x,0,36)) for x in (-12,12)])
    return {'lead_screw':Solid(journal.fuse(pair.male.shape)),'wheel':Solid(wheel),'wheel_key':key,'wheel_pin':pin,'knob':knob,
            'shaft_clip':clip,'bush_front':bushfront,'bush_back':bushback,'nut':Solid(nut),'retainer':Solid(retainer),
            'axis_frame':translation_axis_y(382.),'pitch':2.}


def translation_axis_y(z):
    return translation(0,0,z)@rotation((1,0,0),-90)


@lru_cache(maxsize=4)
def spindle_adapter():
    plate=rounded_box(132,104,6,8.,(-66,33,747))
    tools=[cyl(8.2,8,(0,85,746))]
    tools += [cyl(2.8,8,(x,y,746)) for x in (-33,33) for y in (52,118)]
    tools += [cyl(2.8,8,(x,y,746)) for x in (-55,55) for y in (45,125)]
    return Solid(plate.cut(*tools))


@lru_cache(maxsize=4)
def carrier_bridges():
    """The three moving terminal mounts share the carrier's actual pin datums."""
    rise=2*ChainSpec().bend_radius
    pair=threaded_pair(ThreadSpec(5.,.8,8.,clearance=.07,wall=1.8))
    # Y terminal: anchored to the saddle's front right corner.
    top=187+rise-17
    yb=box(40,30,6,(260,-189,254)).fuse(box(10,100,top-260,(285,-274,260)),box(95,36,6,(285,-278,top-6)))
    yb=yb.cut(*[cyl(2.8,8,(x,-174,253)) for x in (272,288)])
    yb=yb.cut(*[pair.female_cutter.shape.translate((x,-260,187+rise-25)) for x in (325,365)])
    # X terminal: a short bracket on the table's rear left shoulder.
    top=271+rise-17
    xb=box(60,30,6,(-330,65,338)).fuse(box(10,70,top-344,(-305,80,344)),box(44,64,6,(-322,118,top-6)))
    xb=xb.cut(*[cyl(2.8,8,(x,80,337)) for x in (-316,-284)])
    xb=xb.cut(*[pair.female_cutter.shape.translate((-300,y,271+rise-25)) for y in (130,170)])
    # Z terminal: an L route outside the column, with the terminal's normal-X
    # seat on a vertical head-mounted mast. No bridge passes through the column.
    face=158+rise-17
    zb=box(35,30,6,(90,105,753)).fuse(box(face-120,20,6,(120,120,753)),
        box(8,172,6,(face-8,120,753)),box(8,64,125,(face-8,228,753)))
    zb=zb.cut(*[cyl(2.8,8,(100,y,752)) for y in (110,125)])
    zb=zb.cut(*[pair.female_cutter.shape.rotate((0,0,0),(0,1,0),90).translate((158+rise-25,y,860)) for y in (240,280)])
    return {'y':Solid(yb),'x':Solid(xb),'z':Solid(zb)}
