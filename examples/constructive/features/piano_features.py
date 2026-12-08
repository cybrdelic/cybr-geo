"""CANTOR88: original received piano case, key/action and string families.

The authored state is a regulated-at-rest geometric study. Musical tuning,
escapement over its trajectory and loaded elastic behavior are not inferred
from these constructed native components. Millimetres throughout.
"""
from dataclasses import dataclass
from functools import lru_cache
from math import cos,sin,pi,sqrt,atan2,degrees,isfinite,tan
import numpy as np
from cybrgeo.solid import Solid,_cq
from cybrgeo.presentation import Part,Bundle,translation,rotation
from cybrgeo.detail_features import ThreadSpec,threaded_pair


@dataclass(frozen=True)
class PianoSpec:
    keys:int=88
    white_pitch:float=23.5
    action_pitch:float=14.
    string_z:float=867.
    def __post_init__(self):
        if (self.keys,self.white_pitch,self.action_pitch,self.string_z)!=(88,23.5,14.,867.):
            raise ValueError('This family admits the explicit88-note concert layout')


@dataclass(frozen=True)
class HammerSpec:
    felt:float=2.2
    def __post_init__(self):
        if not isfinite(self.felt) or not 1.8<=self.felt<=2.8:
            raise ValueError('Hammer felt radial formation thickness1.8..2.8mm')


@dataclass(frozen=True)
class CasterInterface:
    """Shared wheel envelope, thrust seats and received lift-retention axis."""
    wheel_radius:float=25.
    wheel_axis_z:float=12.
    wheel_clearance:float=3.5
    fork_top:float=55.
    leg_bottom:float=85.
    stem_base:float=54.
    stem_length:float=43.
    stem_radius:float=8.9
    stem_bore:float=9.
    stem_head_radius:float=15.
    stem_head_height:float=3.
    retention_z:float=92.
    retention_radius:float=1.5
    ferrule_width:float=64.
    thrust_radius:float=11.8

    def __post_init__(self):
        if not self.leg_bottom+2<self.retention_z<self.stem_base+self.stem_length-2:
            raise ValueError('Caster retention axis must lie inside actual stem/leg overlap')
        if not self.wheel_axis_z+self.wheel_radius+self.wheel_clearance<self.fork_top<self.leg_bottom:
            raise ValueError('Wheel envelope, fork roof and leg thrust seat must remain ordered')

    @property
    def beam_bottom(self):return self.wheel_axis_z+self.wheel_radius+self.wheel_clearance


CASTER=CasterInterface()


@dataclass(frozen=True)
class StringBankInterface:
    """One authority for wire lanes, anchor ordering and received bridge pins."""
    unison_pitch:float=3.
    axial_stagger:float=8.
    pin_radius:float=3.3
    bridge_pin_radius:float=.95
    hitch_x_offset:float=70.
    minimum_bridge_lane_clearance:float=.15

    def __post_init__(self):
        if (self.unison_pitch,self.axial_stagger,self.pin_radius,self.bridge_pin_radius,
            self.hitch_x_offset,self.minimum_bridge_lane_clearance)!=(3.,8.,3.3,.95,70.,.15):
            raise ValueError('This interface admits only the explicitly qualified CANTOR string bank')
        if self.unison_pitch-2*.46-2*self.bridge_pin_radius<self.minimum_bridge_lane_clearance:
            raise ValueError('The largest unison wire must clear the neighboring bridge pin')
        if sqrt(self.unison_pitch**2+self.axial_stagger**2)<=2*(self.pin_radius+2*.46):
            raise ValueError('The largest unison wrap envelopes must remain separated')


STRING_BANK=StringBankInterface()


def cyl(r,h,p=(0,0,0),axis=(0,0,1)):
    return _cq().Solid.makeCylinder(float(r),float(h),p,axis)


def box(x,y,z,p=(0,0,0)):
    return _cq().Solid.makeBox(x,y,z,p)


def ring(ro,ri,h,p=(0,0,0),axis=(0,0,1)):
    cq=_cq();outer=cq.Wire.makeCircle(ro,p,axis);inner=cq.Wire.makeCircle(ri,p,axis)
    return cq.Solid.extrudeLinear(outer,[inner],tuple(h*v for v in axis))


def polygon(points,height,z=0.):
    cq=_cq();wire=cq.Wire.makePolygon([(x,y,z) for x,y in points],close=True)
    return cq.Solid.extrudeLinear(wire,[],(0,0,height))


def yz_polygon(points,width,x=0.):
    cq=_cq();wire=cq.Wire.makePolygon([(x-width/2,y,z) for y,z in points],close=True)
    return cq.Solid.extrudeLinear(wire,[],(width,0,0))


def yz_ellipse(ry,rz,width,center):
    x,y,z=center;cq=_cq();w=cq.Wire.makeEllipse(ry,rz,(x-width/2,y,z),(1,0,0),(0,1,0))
    return cq.Solid.extrudeLinear(w,[],(width,0,0))


def native(shape):
    result=Solid(shape)
    if result.solid_count!=1:
        raise ValueError('One physical piano member must construct one connected native solid')
    return result


def rounded(shape,radius):
    return _cq().Workplane('XY').newObject([shape]).edges().fillet(radius).val()


@lru_cache(maxsize=256)
def pin(radius,length,head_radius=0.,head_length=1.2):
    body=cyl(radius,length)
    if head_radius>radius:
        body=body.fuse(cyl(head_radius,head_length,(0,0,-head_length)))
    return native(body)


@lru_cache(maxsize=256)
def annulus(ro,ri,height):return native(ring(ro,ri,height))


@lru_cache(maxsize=128)
def screw(radius,length,head_radius):
    pair=threaded_pair(ThreadSpec(2*radius,.5,length,clearance=.05,wall=1.3))
    head=cyl(head_radius,2.5,(0,0,length))
    slot=box(2*head_radius+1,.75,1.1,(-head_radius-.5,-.375,length+1.5))
    return native(pair.male.shape.fuse(head.cut(slot)).clean())


@lru_cache(maxsize=1)
def capstan_pair():
    return threaded_pair(ThreadSpec(3.,.5,7.,clearance=.05,wall=1.3))


@lru_cache(maxsize=1)
def capstan():
    head=cyl(3,7,(0,0,7)).cut(box(7,.75,1.2,(-3.5,-.375,12.8)))
    return native(capstan_pair().male.shape.fuse(head).clean())


@lru_cache(maxsize=12)
def retained_cross_pin(width,r=1.,head=2.):
    return native(cyl(r,width,(-width/2,0,0),(1,0,0)).fuse(
        cyl(head,1.1,(-width/2-1.1,0,0),(1,0,0)),cyl(head,1.1,(width/2,0,0),(1,0,0))))


@lru_cache(maxsize=128)
def rod_between(a,b,r):
    a=np.asarray(a,float);b=np.asarray(b,float);v=b-a;length=float(np.linalg.norm(v))
    return native(cyl(r,length,tuple(a),tuple(v/length)))


def placed(prefix,solid,material,group,role,matrix=None):
    return Part(prefix,solid,material,matrix,group,role)


def axis_pose(origin,axis):
    v=np.asarray(axis,float);v/=np.linalg.norm(v)
    x=np.cross((0.,0.,1.),v)
    if np.linalg.norm(x)<.1:x=np.cross((0.,1.,0.),v)
    x/=np.linalg.norm(x);y=np.cross(v,x)
    m=np.eye(4);m[:3,:3]=np.column_stack((x,y,v));m[:3,3]=origin
    return m


@lru_cache(maxsize=1)
def outline():
    cq=_cq();V=cq.Vector
    front=cq.Edge.makeLine(V(-760,-60,0),V(760,-60,0))
    cheek=cq.Edge.makeLine(V(760,-60,0),V(760,650,0))
    curves=[[(760,650),(760,850),(555,1060),(455,1280)],
            [(455,1280),(355,1500),(130,1870),(-240,1960)],
            [(-240,1960),(-710,2100),(-760,1760),(-760,1450)]]
    edges=[cq.Edge.makeBezier([V(x,y,0) for x,y in points]) for points in curves]
    back=cq.Edge.makeLine(V(-760,1450,0),V(-760,-60,0))
    return cq.Wire.assembleEdges([front,cheek,*edges,back])


@lru_cache(maxsize=16)
def planar_case(inset,thickness,z):
    cq=_cq();w=outline() if inset==0 else outline().offset2D(-inset)[0]
    return cq.Solid.extrudeLinear(w,[],(0,0,thickness)).translate((0,0,z))


def beveled_plate(inset,thickness,z,bevel):
    cq=_cq();w=outline() if inset==0 else outline().offset2D(-inset)[0]
    top=outline().offset2D(-(inset+bevel))[0]
    body=cq.Solid.extrudeLinear(w,[],(0,0,thickness-bevel)).translate((0,0,z))
    crown=cq.Solid.makeLoft([w.translate((0,0,z+thickness-bevel)),top.translate((0,0,z+thickness))],True)
    return body.fuse(crown).clean()


@lru_cache(maxsize=1)
def case_geometry():
    cq=_cq();outer=outline();inner=outer.offset2D(-39)[0]
    rim=beveled_plate(0,230,665,2.2).cut(cq.Solid.extrudeLinear(inner,[],(0,0,232)).translate((0,0,664)))
    # Actual keyboard/action insertion opening through the straight front rim.
    rim=rim.cut(box(1290,110,103,(-645,-90,697)),*rim_hinge_receivers(),fallboard().shape)
    inner_liner=cq.Solid.extrudeLinear(outer.offset2D(-39)[0],[outer.offset2D(-48)[0]],(0,0,184)).translate((0,0,704))
    inner_liner=inner_liner.cut(box(1290,125,109,(-645,-90,696)),*brace_shapes(),fallboard().shape)
    soundboard=planar_case(48,9,810).cut(box(1600,700,40,(-800,-80,800)),*damper_receivers())
    # Genuine transverse spruce ribs stop at the common soundboard boundary.
    ribs=[]
    for i,y in enumerate([685,820,955,1090,1225,1360,1495,1630,1765,1875]):
        blank=box(1500,18,35,(-750,y-9,775))
        ribs.append(native(blank.intersect(planar_case(54,35,775))))
    bed=box(1300,386,22,(-650,-386,675)).fuse(box(1300,695,22,(-650,0,675)).intersect(planar_case(39,22,675)))
    bed=bed.cut(box(1180,630,6,(-590,-320,691)))
    for x in (-625,625):bed=bed.cut(box(20.2,20.2,16.1,(x-10.1,-250.1,675)))
    bed=bed.cut(*key_rail_stocks().values(),*pedal_receivers())
    keyslip=box(1300,30,30,(-650,-390,697))
    cheekleft=box(100,340,100,(-750,-390,697))
    cheekright=box(100,340,100,(650,-390,697))
    # Shared-offset native loft crowns form real perimeter chamfers.
    keyslip=rounded(keyslip,4.5)
    cheekleft=rounded(cheekleft,7.);cheekright=rounded(cheekright,7.)
    return {'rim':native(rim),'liner':native(inner_liner),'soundboard':native(soundboard),
            'bed':native(bed),'keyslip':native(keyslip),'cheek_left':native(cheekleft),
            'cheek_right':native(cheekright),'ribs':tuple(ribs)}


@lru_cache(maxsize=1)
def lid_geometry():
    cq=_cq();base=beveled_plate(-5,22,-5,3.2)
    # Raised panel and actual chamfered continuous perimeter are authored solids.
    panel=beveled_plate(30,3,17,1.1)
    # The hinge line on the straight bass-side rim is shared with the open placement.
    base=base.cut(*lid_hinge_receivers(),*prop_upper_receivers())
    return native(base),native(panel)


def lid_pose(degrees_open=57.):
    return translation(-760,0,900)@rotation((0,1,0),-degrees_open)@translation(760,0,0)


@lru_cache(maxsize=1)
def hinge_leaf():
    cq=_cq();plate=box(30,80,3,(-15,-40,0))
    for y in (-25,25):plate=plate.cut(cyl(2.1,4,(0,y,-.5)))
    knuckles=[]
    for y in (-40,-8,24):knuckles.append(ring(5,2.1,16,(15,y,3),(0,1,0)))
    return native(plate.fuse(*knuckles))


@lru_cache(maxsize=1)
def case_frame():
    cq=_cq();outer=outline().offset2D(-70)[0];inner=outline().offset2D(-98)[0]
    frame=cq.Solid.extrudeLinear(outer,[inner],(0,0,25)).translate((0,0,827))
    frame=frame.cut(box(1600,350,60,(-800,-80,810)))
    # Ribs are one casting with the perimeter; speaking-string bays stay open.
    ribs=[]
    for a,b in [((-640,430,827),(-590,1710,827)),((-200,390,827),(-295,1830,827)),
                ((270,385,827),(200,1480,827)),((610,390,827),(505,1000,827))]:
        d=np.array(b)-a;L=np.linalg.norm(d);r=box(26,L,25,(-13,0,0))
        angle=-degrees(atan2(d[0],d[1]));r=r.rotate((0,0,0),(0,0,1),angle).translate(a)
        ribs.append(r)
    front=box(1450,110,35,(-725,350,817)).cut(box(1400.2,90.2,30.2,(-700.1,354.9,822)))
    support_tab=box(70,40,25,(575,480,827))
    return native(frame.fuse(front,*ribs,hitch_casting(),support_tab).cut(bridge_reservation(),*prop_lower_receivers()).clean())


@lru_cache(maxsize=1)
def key_layout():
    white_classes={0,2,4,5,7,9,11};rows=[];wi=0
    whites=[m for m in range(21,109) if m%12 in white_classes]
    mapping={m:(j-25.5)*23.5 for j,m in enumerate(whites)}
    for i,m in enumerate(range(21,109)):
        black=m%12 not in white_classes
        x=(mapping[m-1]+mapping[m+1])/2 if black else mapping[m]
        ax=(i-43.5)*14.
        rows.append({'index':i,'midi':m,'black':black,'front_x':x,'action_x':ax,
                     'balance_x':x+(ax-x)*(200-(-145 if not black else 20))/(430-(-145 if not black else 20)),
                     'front_pin_y':-85. if black else -265.})
    return tuple(rows)


@lru_cache(maxsize=96)
def key_geometry(index):
    q=key_layout()[index];x=q['front_x'];ax=q['action_x'];black=q['black']
    width=12.5 if black else 23.05;front=-270 if black else -350;shoulder=20 if black else -145
    shank=[(x-5.25,shoulder),(x+5.25,shoulder),(ax+5.25,430),(ax-5.25,430)]
    body=polygon(shank,24,704).fuse(box(width,shoulder-front,24,(x-width/2,front,704)))
    if not black:
        if q['midi']>21 and (q['midi']-1)%12 not in {0,2,4,5,7,9,11}:body=body.cut(box(6.3,126,28,(x-width/2-.1,-270,702)))
        if q['midi']<108 and (q['midi']+1)%12 not in {0,2,4,5,7,9,11}:body=body.cut(box(6.3,126,28,(x+width/2-6.2,-270,702)))
    for xx,yy in [(q['balance_x'],200),(x,q['front_pin_y'])]:body=body.cut(cyl(2.2,30,(xx,yy,701)))
    # Key weights are actual bored inserts; two per key in the broad foresection.
    weights=[]
    for y in ((-130,-105) if black else(-305,-280)):
        body=body.cut(cyl(3.5,width+2,(x-width/2-1,y,716),(1,0,0)))
        weights.append((x,y,716,width))
    if black:
        cap=_cq().Workplane('XY').box(13.5,125,14,centered=(True,True,False)).edges('|Z').fillet(1.3).val().translate((x,-207.5,728))
    else:
        cap=box(width,205,2.5,(x-width/2,-350,728))
        if q['midi']>21 and (q['midi']-1)%12 not in {0,2,4,5,7,9,11}:cap=cap.cut(box(6.8,126,5,(x-width/2-.1,-270,727)))
        if q['midi']<108 and (q['midi']+1)%12 not in {0,2,4,5,7,9,11}:cap=cap.cut(box(6.8,126,5,(x+width/2-6.7,-270,727)))
        cap=_cq().Workplane('XY').newObject([cap]).edges('|Z').fillet(.35).val()
    # Capstan stem receives a real blind hole at the key tail.
    body=body.cut(capstan_pair().female_cutter.shape.translate((ax,419,721)))
    L=sqrt(36**2+69**2);body=body.cut(cyl(.96,13,(ax,428,722),(0,36/L,69/L)))
    return native(body.clean()),native(cap),tuple(weights)


@lru_cache(maxsize=1)
def keyframe_geometry():
    cq=_cq();out={}
    for role,y,depth in KEY_RAIL_STATIONS:
        blank=key_rail_stocks()[role]
        holes=[]
        for q in key_layout():
            if role=='balance':holes.append(cyl(1.5,14,(q['balance_x'],y,689)))
            elif role=='front_white' and not q['black']:holes.append(cyl(1.5,14,(q['front_x'],y,689)))
            elif role=='front_black' and q['black']:holes.append(cyl(1.5,14,(q['front_x'],y,689)))
        if holes:blank=blank.cut(*holes)
        out[role]=native(blank)
    # Action rails receive their actual flange screws.
    for role,y,z in [('wippen',550,733.5),('hammer',585,773.5),('regulation',510,824)]:
        blank=box(1256,27,14,(-628,y-13.5,z));holes=[cyl(1.55,18,(q['action_x'],y,z-2)) for q in key_layout()]
        out[role]=native(blank.cut(*holes))
    return out


@lru_cache(maxsize=8)
def fork_block(y,z,width=10.,bore=1.1):
    blank=box(width,19,19,(-width/2,y-9.5,z-9.5))
    blank=blank.cut(box(5.4,20,13,(-2.7,y-10,z-3.5)))
    blank=blank.cut(cyl(bore,width+2,(-width/2-1,y,z+3),(1,0,0)))
    blank=blank.cut(cyl(1.55,10,(0,y,z-10)))
    return native(blank)


@lru_cache(maxsize=1)
def action_common():
    cq=_cq();out={}
    # Shared pin centers are used both by wood receiving bores and installed pins.
    wippen=yz_polygon([(412,737),(427,737),(551,754),(554,762),(546,769),(424,750),(412,746)],5.)
    wippen=wippen.cut(cyl(1.1,7,(-3.5,550,760),(1,0,0)))
    # Jack fork formed in the real wippen stock at the common jack pin.
    boss=box(11.2,12,13,(-5.6,484,750)).cut(box(5.4,13,13,(-2.7,483.5,754)))
    repstand=box(11.2,12,17,(-5.6,487,758)).cut(box(8.8,14,20,(-4.4,486,757)))
    wippen=wippen.fuse(boss,repstand).cut(cyl(1.1,14,(-7,490,756),(1,0,0)),cyl(1.1,14,(-7,493,768),(1,0,0)))
    out['wippen']=native(wippen.clean())
    out['wippen_flange']=fork_block(550,757)
    jack=yz_polygon([(486,753),(494,753),(524,801),(522,804),(517,804),(490,764)],4.8)
    jack=jack.cut(cyl(1.1,6.8,(-3.4,490,756),(1,0,0)))
    out['jack']=native(jack)
    # Repetition fork surrounds the jack without occupying its travel lane.
    left=yz_polygon([(490,765),(495,765),(530,804),(526,807)],1.4,x=-3.5)
    right=left.translate((7,0,0));bridge=box(8.4,8,8,(-4.2,489,764))
    out['repetition']=native(left.fuse(right,bridge).cut(cyl(1.1,11,(-5.5,493,768),(1,0,0))).clean())
    out['hammer_flange']=fork_block(585,797)
    # Hammer shank includes a genuine bored hinged eye.
    shank=cyl(2.2,sqrt(125**2+32**2),(0,585,800),(0,-125/sqrt(16649),32/sqrt(16649)))
    eye=cyl(4.8,5,(-2.5,585,800),(1,0,0)).cut(cyl(1.1,7,(-3.5,585,800),(1,0,0)))
    out['hammer_shank']=native(shank.fuse(eye).clean())
    out['knuckle_core']=native(cyl(4.2,9,(-4.5,520,810),(1,0,0)).fuse(box(5,5,4,(-2.5,517.5,812))))
    out['knuckle_cover']=native(ring(6,4.2,9,(-4.5,520,810),(1,0,0)).cut(box(5.15,5.15,5,(-2.575,517.425,811.95))))
    out['backcheck_wire']=rod_between((0,428,722),(0,464,791),.9)
    L=sqrt(36**2+69**2);v=np.array([0.,36/L,69/L]);end=np.array([0.,464.,791.])
    out['backcheck_block']=native(yz_polygon([(458,783),(470,783),(470,796),(458,798)],8).cut(cyl(.96,10.1,tuple(end-v*10),tuple(v))))
    out['backcheck_felt']=native(yz_polygon([(458,798),(470,796),(470,799),(458,801)],8))
    out['heel_felt']=native(box(5,14,2,(-2.5,410,735)))
    # A real spring wire with its receiving anchor ends; not a graphic curve.
    e=cq.Edge.makeSpline([cq.Vector(*p) for p in [(4.5,487,759),(4.5,483,767),(4.5,495,779),(4.5,510,788),(4.5,523,797)]])
    out['spring']=native(cq.Solid.sweep(cq.Wire.makeCircle(.27,e.positionAt(0),e.tangentAt(0)),[],e,True))
    return out


@lru_cache(maxsize=128)
def hammer_geometry(index,felt=2.2):
    if not 0<=index<88:raise ValueError('Piano key index0..87')
    h=HammerSpec(felt)
    # Hammer size grades continuously across the keyboard, so these are actual
    # different native felt/core definitions rather than88 counted placements.
    ry=11.8-4.0*index/87;rz=18.4-5.6*index/87;width=12.6-1.0*index/87
    outer=yz_ellipse(ry,rz,width,(0,460,832))
    core=yz_ellipse(ry-h.felt,rz-h.felt,width,(0,460,832))
    bore=cyl(2.23,35,(0,480,826.88),(0,-125/sqrt(16649),32/sqrt(16649)))
    core=core.cut(bore)
    shell=outer.cut(yz_ellipse(ry-h.felt,rz-h.felt,width+2,(0,460,832)))
    return native(core),native(shell)


@lru_cache(maxsize=1)
def string_layout():
    rows=[]
    # Basses retain longer speaking lengths. Original uncrossed string layout
    # makes the action and bridge relationships directly inspectable.
    for i,q in enumerate(key_layout()):
        n=1 if i<12 else 2 if i<28 else 3
        ax=q['action_x'];y0=385.+(i%3)*12.
        y1=1840.-i*12.5
        endx=ax+STRING_BANK.hitch_x_offset
        frontx=ax+(endx-ax)*(y0-460.)/(y1-460.)
        r=.65 if i<12 else .46 if i<28 else .34 if i<52 else .27
        rows.append({'index':i,'count':n,'radius':r,'start':(frontx,y0,867.),
                     'end':(endx,y1,867.),'bridge_fraction':.86,
                     'family':'Plain steel geometric strings; tensile tuning and bass winding are not qualified'})
    return tuple(rows)


@lru_cache(maxsize=4)
def string_anchor_path(radius):
    """Tangent native tail/coil/exit path and its actual pin receiving route.

    The former tangent-cap Boolean could return a valid small coil while losing
    the requested span and inserted tail. One continuous sweep avoids that
    operation entirely. Both transition curves share the helix's actual native
    endpoint tangents; the entry bend also drives the pin's curved exit relief.
    """
    cq=_cq();r=radius;rr=STRING_BANK.pin_radius+r;pitch=2*r+.12;bend=2.4*r
    theta=bend/rr
    coil=cq.Wire.makeHelix(pitch,(2-theta/(2*pi))*pitch,rr).translate((0,0,-2*pitch))
    first=np.array(coil.startPoint().toTuple());first_tangent=np.array(coil.tangentAt(0).toTuple())
    last=np.array(coil.endPoint().toTuple());last_tangent=np.array(coil.tangentAt(1).toTuple())
    lead=.5522847498*bend;control=first-lead*first_tangent
    entry_start=np.array([rr-bend,-bend,control[2]])
    entry=cq.Edge.makeBezier([cq.Vector(*p) for p in
        (entry_start,entry_start+np.array([lead,0,0]),control,first)])
    insertion=cq.Edge.makeLine((-2,-bend,entry_start[2]),tuple(entry_start))
    target=np.array([rr,0.,0.]);exit_lead=4*rr*tan(theta/4)/3
    exit_edge=cq.Edge.makeBezier([cq.Vector(*p) for p in
        (last,last+exit_lead*last_tangent,target-np.array([0,exit_lead,0]),target)])
    receiving_line=cq.Edge.makeLine((-4.5,-bend,entry_start[2]),tuple(entry_start))
    receiver=cq.Wire.assembleEdges([receiving_line,entry])
    return {'prefix':(insertion,entry,*coil.Edges(),exit_edge),
            'receiver':receiver,'receiver_start':receiving_line.startPoint(),
            'tail_probe':(0.,-bend,float(entry_start[2])),
            'coil_probes':tuple(coil.positionAt(t).toTuple() for t in (.125,.375,.625,.875)),
            'transition_probes':(entry.positionAt(.5).toTuple(),exit_edge.positionAt(.5).toTuple()),
            'coil_radius':rr,'pitch':pitch,'entry_bend_radius':bend}


@lru_cache(maxsize=4)
def hitch_anchor_path(radius):
    """Short C1 return enters an actual received hole in the headed hitch pin."""
    cq=_cq();rr=STRING_BANK.pin_radius+radius;bend=2.4*radius;lead=.5522847498*bend
    controls=((rr,0.,0.),(rr,-lead,0.),(rr-bend+lead,-bend,0.),(rr-bend,-bend,0.))
    entry=cq.Edge.makeBezier([cq.Vector(*p) for p in reversed(controls)])
    receiving_line=cq.Edge.makeLine((-4.5,-bend,0.),controls[-1])
    return {'controls':controls,'tail_end':(-2.,-bend,0.),'tail_probe':(0.,-bend,0.),
            'receiver':cq.Wire.assembleEdges([receiving_line,entry]),
            'receiver_start':receiving_line.startPoint(),'bend':bend}


@lru_cache(maxsize=128)
def string_path(index):
    q=string_layout()[index];a=np.array(q['start']);b=np.array(q['end']);v=b-a;L=float(np.linalg.norm(v));v/=L
    radial=np.array([v[1],-v[0],0.]);r=q['radius'];anchor=string_anchor_path(r);rr=anchor['coil_radius'];cq=_cq()
    speaking=cq.Edge.makeLine((rr,0,0),(rr,L,0))
    # The hitch return is on the opposite side of the speaking line from the
    # tuning coil. Together with upstream anchor staggering this reserves the
    # actual neighboring string and pin lanes.
    loop=cq.Edge.makeThreePointArc((rr,L,0),(2*rr,L+rr,0),(3*rr,L,0))
    hitch=hitch_anchor_path(r);hitch_center=np.array([2*rr,L,0.])
    controls=[tuple(hitch_center+np.array(p)) for p in hitch['controls']]
    return_bend=cq.Edge.makeBezier([cq.Vector(*p) for p in controls])
    return_edge=cq.Edge.makeLine(controls[-1],tuple(hitch_center+np.array(hitch['tail_end'])))
    path=cq.Wire.assembleEdges([*anchor['prefix'],speaking,loop,return_bend,return_edge])
    return path,anchor,a,b,v,radial,L


@lru_cache(maxsize=128)
def speaking_string(index):
    path,anchor,a,b,v,radial,L=string_path(index);q=string_layout()[index];cq=_cq()
    insertion=anchor['prefix'][0]
    profile=cq.Wire.makeCircle(q['radius'],insertion.startPoint(),insertion.tangentAt(0))
    shape=cq.Solid.sweep(profile,[],path,True,False,transitionMode='round')
    center=a-radial*anchor['coil_radius'];center_end=b+radial*anchor['coil_radius']
    phase=degrees(atan2(radial[1],radial[0]))
    shape=shape.rotate((0,0,0),(0,0,1),phase).translate(tuple(center))
    return native(shape),tuple(center),tuple(center_end)


def string_offset(q,j):
    a=np.array(q['start']);b=np.array(q['end']);v=b-a;v/=np.linalg.norm(v)
    radial=np.array([v[1],-v[0],0.]);u=j-(q['count']-1)/2
    return u*(radial*STRING_BANK.unison_pitch-v*STRING_BANK.axial_stagger)


@lru_cache(maxsize=8)
def tuning_pin(radius):
    cq=_cq();r=STRING_BANK.pin_radius
    shaft=cyl(r,42,(0,0,-35))
    # Square tuning head, transverse entry and the actual curved exit relief
    # follow the same native lead-in route as the received wire.
    head=box(5.0,5.0,6,(-2.5,-2.5,7))
    route=string_anchor_path(radius)
    profile=cq.Wire.makeCircle(radius+.08,route['receiver_start'],(1,0,0))
    receiver=cq.Solid.sweep(profile,[],route['receiver'],True,False,transitionMode='round')
    stem=shaft.fuse(head).cut(receiver)
    return native(stem)


@lru_cache(maxsize=4)
def hitch_pin(radius):
    cq=_cq();route=hitch_anchor_path(radius)
    profile=cq.Wire.makeCircle(radius+.08,route['receiver_start'],(1,0,0))
    receiver=cq.Solid.sweep(profile,[],route['receiver'],True,False,transitionMode='round')
    body=cyl(STRING_BANK.pin_radius,24,(0,0,-17)).fuse(cyl(4.4,2.0,(0,0,7)))
    return native(body.cut(receiver))


@lru_cache(maxsize=1)
def string_blocks():
    cq=_cq();front=box(1400,90,30,(-700,355,822));rear_tools=[];front_tools=[]
    for _,_,_,_,_,_,_,center,_ in string_instances():
        front_tools.append(cyl(STRING_BANK.pin_radius,30,(center[0],center[1],822)))
    front=front.cut(*front_tools)
    return native(front)


@lru_cache(maxsize=128)
def bridge_geometry(index):
    q=string_layout()[index];a=np.array(q['start']);b=np.array(q['end']);v=b-a;v/=np.linalg.norm(v);radial=np.array([v[1],-v[0],0.]);rr=3.3+q['radius']
    t=a+q['bridge_fraction']*(b-a);width=q['count']*STRING_BANK.unison_pitch+8
    # Individual received bridge saddle belongs to a continuous shared bridge
    # support. Its native string grooves follow the same speaking-line law.
    blank=box(width,20,17,(-width/2,-10,0));holes=[]
    for j in range(q['count']):
        dx=(j-(q['count']-1)/2)*STRING_BANK.unison_pitch
        holes.append(cyl(q['radius']+.02,35,(dx,-17.5,17),(0,1,0)))
    blank=blank.cut(*holes)
    receiver=box(width+5,23,16,(-width/2-2.5,-11.5,-16))
    receiver=receiver.cut(box(width+.15,20.15,7,(-width/2-.075,-10.075,-.01)))
    return native(blank),native(receiver),tuple(t)


@lru_cache(maxsize=1)
def damper_common():
    head=box(10.7,35,10,(-5.35,-17.5,0)).cut(cyl(.85,10,(0,0,0)))
    # Felt is split into two true pads, leaving speaking-wire lanes.
    return native(head),native(box(3.7,33,3,(-1.85,-16.5,0))),native(cyl(.8,126,(0,0,-126))),native(ring(2.2,.85,7)),native(cyl(3.5,15))


@lru_cache(maxsize=1)
def leg_geometry():
    cq=_cq();c=CASTER;wires=[]
    for z,s in [(c.leg_bottom,55),(120,46),(520,70),(662,95)]:
        w=cq.Wire.makePolygon([(-s/2,-s/2,z),(s/2,-s/2,z),(s/2,s/2,z),(-s/2,s/2,z)],close=True);wires.append(w)
    leg=cq.Solid.makeLoft(wires,True).fuse(box(20,20,16,(-10,-10,662)))
    stem_receiver=cyl(c.stem_bore,c.stem_base+c.stem_length+2-(c.leg_bottom-5),(0,0,c.leg_bottom-5))
    cross_receiver=caster_retention_receiver()
    # Cut the ferrule from the unperforated leg envelope, then receive both
    # actual axes. Subtracting an already bored member would leave ghost stock.
    ferrule=rounded(box(c.ferrule_width,c.ferrule_width,33,(-c.ferrule_width/2,-c.ferrule_width/2,c.leg_bottom)),3.).cut(leg)
    leg=leg.cut(stem_receiver,cross_receiver)
    ferrule=ferrule.cut(cyl(c.stem_bore,35.,(0,0,c.leg_bottom-1)),cross_receiver)
    return native(leg),native(ferrule)


@lru_cache(maxsize=1)
def caster_retention_receiver():
    c=CASTER
    return cyl(c.retention_radius+.05,c.ferrule_width+2,(-c.ferrule_width/2-1,0,c.retention_z),(1,0,0))


@lru_cache(maxsize=1)
def caster_stem():
    c=CASTER
    blank=pin(c.stem_radius,c.stem_length,c.stem_head_radius,c.stem_head_height).shape.translate((0,0,c.stem_base))
    return native(blank.cut(caster_retention_receiver()))


@lru_cache(maxsize=1)
def caster_thrust():
    c=CASTER
    return native(ring(c.thrust_radius,c.stem_bore+.05,c.leg_bottom-c.fork_top,(0,0,c.fork_top)))


@lru_cache(maxsize=1)
def caster_geometry():
    cq=_cq();c=CASTER;bottom=c.beam_bottom
    fork=box(66,24,c.fork_top-bottom,(-33,-12,bottom)).fuse(box(7,24,bottom+5,(-33,-12,0)),box(7,24,bottom+5,(26,-12,0)))
    fork=fork.cut(cyl(4,72,(-36,0,c.wheel_axis_z),(1,0,0)),
        cyl(c.stem_bore,c.fork_top-c.stem_base+2,(0,0,c.stem_base-1)),
        cyl(c.stem_head_radius+.1,c.stem_base-bottom,(0,0,bottom)))
    wheel=cyl(c.wheel_radius,45,(-22.5,0,c.wheel_axis_z),(1,0,0)).cut(cyl(4.1,47,(-23.5,0,c.wheel_axis_z),(1,0,0)))
    wheel=_cq().Workplane('XY').newObject([wheel]).edges('%CIRCLE').fillet(2.2).val()
    return native(fork),native(wheel),pin(3.95,72,6,2)


@lru_cache(maxsize=1)
def pedal_geometry():
    cq=_cq();wire=cq.Wire.makeEllipse(24,72,(0,0,0),(0,0,1),(1,0,0))
    pedal=cq.Solid.extrudeLinear(wire,[],(0,0,12))
    return native(pedal),native(box(17,225,13,(-8.5,-20,8))),native(ring(6,3.1,17,(-8.5,135,14),(1,0,0)))


def section_shape(solid,x=0.):
    bounds=solid.shape.BoundingBox()
    cutter=box(max(100.,bounds.xlen+10),max(100.,bounds.ylen+10),max(100.,bounds.zlen+10),(x,bounds.ymin-5,bounds.zmin-5))
    cut=solid.shape.cut(cutter)
    return None if not cut.Solids() else native(cut)


def string_instances():
    """One authority for all wire and receiver placement, including unisons."""
    for q in string_layout():
        a=np.array(q['start']);b=np.array(q['end']);v=b-a;v/=np.linalg.norm(v)
        radial=np.array([v[1],-v[0],0.]);rr=STRING_BANK.pin_radius+q['radius']
        for j in range(q['count']):
            offset=string_offset(q,j)
            yield q,j,a,b,v,radial,offset,a-radial*rr+offset,b+radial*rr+offset


def bridge_points():
    return [tuple(np.array(q['start'])+.86*(np.array(q['end'])-q['start'])) for q in string_layout()]


def strip(points,half_depth,height,z):
    xy=[(p[0],p[1]) for p in points]
    return polygon([(x,y-half_depth) for x,y in xy]+[(x,y+half_depth) for x,y in reversed(xy)],height,z)


@lru_cache(maxsize=1)
def bridge_reservation():return strip(bridge_points(),14.2,54,817)


@lru_cache(maxsize=1)
def hitch_casting():
    q=string_layout();points=[row['end'] for row in q]
    body=strip(points,27.,37.,827)
    tools=[cyl(STRING_BANK.pin_radius,17,(h[0],h[1],849)) for _,_,_,_,_,_,_,_,h in string_instances()]
    return body.cut(*tools)


@lru_cache(maxsize=1)
def bridge_full():
    points=bridge_points();base=strip(points,14.,45.,819);cap=strip(points,14.,3.,864)
    pin_tools=[];string_tools=[];pins=[]
    for q,j,a,b,v,radial,offset,_,_ in string_instances():
        u=j-(q['count']-1)/2;t=a+q['bridge_fraction']*(b-a)+radial*STRING_BANK.unison_pitch*u
        string_tools.append(cyl(q['radius'],80,tuple(t-v*40),tuple(v)))
        for side in (-1,1):
            p=t+radial*(q['radius']+STRING_BANK.bridge_pin_radius)*side+v*(3*side)
            pin_tools.append(cyl(STRING_BANK.bridge_pin_radius,17,(p[0],p[1],854)))
            pins.append((q['index'],j,side,(p[0],p[1],855.)))
    base=base.cut(*pin_tools);cap=cap.cut(*pin_tools,*string_tools)
    return native(base),native(cap),tuple(pins)


@lru_cache(maxsize=1)
def fallboard():
    cq=_cq();V=cq.Vector
    a=cq.Edge.makeBezier([V(-640,y,z) for y,z in [(-143,745),(-135,775),(-15,817),(57,805)]])
    b=cq.Edge.makeLine(a.endPoint(),V(-640,57,793))
    c=cq.Edge.makeBezier([V(-640,y,z) for y,z in [(57,793),(-15,805),(-135,763),(-143,733)]])
    d=cq.Edge.makeLine(c.endPoint(),a.startPoint())
    return native(cq.Solid.extrudeLinear(cq.Wire.assembleEdges([a,b,c,d]),[],(1280,0,0)))


@lru_cache(maxsize=1)
def brace_shapes():
    out=[]
    for y in (730,1200,1680):
        b=box(1500,62,50,(-750,y-31,675)).intersect(planar_case(39,50,675))
        if y==1680:b=b.cut(box(20.2,20.2,16.1,(-300.1,1669.9,675)))
        out.append(b)
    return tuple(out)


@lru_cache(maxsize=1)
def hinge_pair():
    """Shared Y-axis, complementary knuckles and double-headed installed pin."""
    cq=_cq();axis=(0,1,0);outer=5.;bore=2.15;length=90.
    # LeafA owns three knuckles; LeafB owns the two real intervening spaces.
    A=box(26,90,3,(-26,-45,-5));B=box(26,90,3,(0,-45,-5))
    for y in (-45,-9,27):A=A.fuse(ring(outer,bore,18,(0,y,0),axis))
    for y in (-26.7,9.3):B=B.fuse(ring(outer,bore,17.4,(0,y,0),axis))
    A=A.cut(cyl(bore,92,(0,-46,0),axis));B=B.cut(cyl(bore,92,(0,-46,0),axis))
    holes=[]
    for x in (-17,17):
        for y in (-30,30):holes.append(cyl(1.55,6,(x,y,-7)))
    A=A.cut(*holes);B=B.cut(*holes)
    rivet=cyl(2.0,92,(0,-46,0),axis).fuse(cyl(3.2,1.4,(0,-47.4,0),axis),cyl(3.2,1.4,(0,46,0),axis))
    return native(A.clean()),native(B.clean()),native(rivet)


@lru_cache(maxsize=1)
def lid_support():
    # Base attaches to the real casting rib. Top pin is on the same lid transform
    # as the received lid cheek; opening the lid without this relation is disallowed.
    bottom=np.array([626.,500.,888.]);point=np.array([540.,500.,-24.,1.]);top=(lid_pose(38.)@point)[:3]
    v=top-bottom;L=np.linalg.norm(v);v/=L
    cross=np.array([v[2],0.,-v[0]])
    section=_cq().Wire.makeEllipse(10.5,6.4,tuple(bottom),tuple(v),tuple(cross))
    bar=_cq().Solid.extrudeLinear(section,[],tuple(v*L))
    # Each received eye is native stock joined to the same prop member.
    for p in (bottom,top):bar=bar.fuse(cyl(13,13,(p[0],p[1]-6.5,p[2]),(0,1,0)))
    for p in (bottom,top):bar=bar.cut(cyl(3.1,17,(p[0],p[1]-8.5,p[2]),(0,1,0)))
    # Bottom fork is cast as its own bolted support with a full received slot.
    bf=box(33,29,45,(bottom[0]-16.5,bottom[1]-14.5,852))
    bf=bf.cut(box(34,13.5,34,(bottom[0]-17,bottom[1]-6.75,865)))
    bf=bf.cut(cyl(3.1,33,(bottom[0],bottom[1]-16.5,bottom[2]),(0,1,0)))
    for x in (-10.,10.):bf=bf.cut(cyl(1.55,15,(bottom[0]+x,bottom[1],851)))
    # Top fork constructed in the lid's local frame then placed identically.
    tf=box(33,29,40,(540-16.5,500-14.5,-45))
    tf=tf.cut(box(34,13.5,36,(540-17,500-6.75,-45)))
    tf=tf.cut(cyl(3.1,33,(540,500-16.5,-24),(0,1,0)))
    for x in (-10.,10.):tf=tf.cut(cyl(1.55,6,(540+x,500,-10)))
    return native(bar.clean()),native(bf),native(tf),tuple(bottom),tuple(top)


@lru_cache(maxsize=1)
def lyre():
    # Turned foot and matching separated posts support the three real pedals.
    body=rounded(box(290,120,50,(-145,-180,145)),12.)
    holes=[]
    for x in (-70,0,70):holes.append(cyl(3.1,300,(-150,-105,170),(1,0,0)))
    body=body.cut(*holes)
    posts=tuple(rod_between((x,-130,195),(x,-30,675),15.) for x in (-115,115))
    return native(body),posts


HINGE_STATIONS=(100.,600.,1100.)


def hinge_cut_thread():
    return threaded_pair(ThreadSpec(3.,.5,6.,clearance=.05,wall=1.3)).female_cutter.shape


@lru_cache(maxsize=1)
def rim_hinge_receivers():
    tools=[]
    for y in HINGE_STATIONS:
        plate=box(26.1,90.1,3.1,(-26.05,-45.05,-5.05))
        tools.append(plate.rotate((0,0,0),(0,1,0),-90).translate((-760,y,900)))
        for yy in (-30.,30.):
            c=hinge_cut_thread().translate((-17,yy,-8)).rotate((0,0,0),(0,1,0),-90).translate((-760,y,900))
            tools.append(c)
            tools.append(cyl(3.15,3.1,(-17,yy,-2.05)).rotate((0,0,0),(0,1,0),-90).translate((-760,y,900)))
    return tuple(tools)


@lru_cache(maxsize=1)
def lid_hinge_receivers():
    tools=[]
    for y in HINGE_STATIONS:
        tools.append(box(26.1,90.1,3.1,(-760-.05,y-45.05,-5.05)))
        tools.append(cyl(5.1,90.2,(-760,y-45.1,0),(0,1,0)))
        for yy in (-30.,30.):
            tools.append(hinge_cut_thread().rotate((0,0,0),(1,0,0),180).translate((-743,y+yy,1)))
    return tuple(tools)


@lru_cache(maxsize=1)
def tenon_bond():
    return native(box(20.2,20.2,16.1,(-10.1,-10.1,662)).cut(box(20,20,16,(-10,-10,662))))


@lru_cache(maxsize=1)
def action_supports():
    parts=[]
    for x in (-626.,626.):
        side=yz_polygon([(435,697),(618,697),(618,804),(553,855),(478,855),(435,790)],18.,x=x)
        for name in ('wippen','hammer','regulation'):
            side=side.cut(keyframe_geometry()[name].shape)
        side=side.cut(key_rail_stocks()['back'])
        # Two genuine lightening openings leave a continuous receiving frame.
        side=side.cut(yz_polygon([(453,718),(595,718),(595,747),(453,747)],22.,x=x),
                      yz_polygon([(458,771),(476,771),(516,822),(493,822)],22.,x=x))
        parts.append(native(side))
    return tuple(parts)


def damper_layout(index):
    q=string_layout()[index];a=np.array(q['start']);b=np.array(q['end']);v=b-a;v/=np.linalg.norm(v)
    radial=np.array([v[1],-v[0],0.]);y=635.;x=a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1])
    stem=damper_stem_offset(q['count']);origin=np.array([x,y,867.]);stemxy=origin+stem*radial
    return q,origin,v,radial,stem,stemxy


def damper_stem_offset(count):
    return 2. if count==1 else 0. if count==2 else STRING_BANK.unison_pitch/2


@lru_cache(maxsize=3)
def damper_stem_members(stem):
    wire=cyl(.8,134,(stem,0,-126))
    weight=cyl(3.5,15,(stem,0,-138)).cut(cyl(.85,3.2,(stem,0,-126)))
    return native(wire),native(weight)


@lru_cache(maxsize=4)
def damper_members(count,radius):
    # Four actual gauge/course families share native local definitions. The
    # felt sidewall is derived from its outer wire lane, reserving separation
    # within the compressed upper-course pitch rather than adding generic width.
    stem=damper_stem_offset(count);width=max(8.,(count-1)*STRING_BANK.unison_pitch+2*radius+1.6)
    felt=box(width,34,3.5,(-width/2,-17,0));tools=[]
    for j in range(count):tools.append(cyl(radius,36,((j-(count-1)/2)*STRING_BANK.unison_pitch,-18,0),(0,1,0)))
    felt=felt.cut(*tools,cyl(.85,5,(stem,0,-.5)))
    head=rounded(box(width,35,9,(-width/2,-17.5,3.5)),.6).cut(cyl(.85,10,(stem,0,2.5)))
    wire,weight=damper_stem_members(stem)
    return native(head),native(felt),wire,weight


@lru_cache(maxsize=80)
def damper_geometry(index):
    q,origin,v,radial,stem,stemxy=damper_layout(index)
    head,felt,wire,weight=damper_members(q['count'],q['radius'])
    pose=np.eye(4);pose[:3,:3]=np.column_stack((radial,v,[0.,0.,1.]));pose[:3,3]=origin
    return head,felt,wire,weight,pose,tuple(stemxy)


@lru_cache(maxsize=1)
def damper_receivers():
    tools=[]
    for i in range(68):
        _,_,_,_,_,p=damper_layout(i)
        tools.extend((cyl(.95,16,(p[0],p[1],806)),cyl(2.25,7.2,(p[0],p[1],805.9))))
    return tuple(tools)


KEY_RAIL_STATIONS=(('balance',200.,36.),('front_white',-265.,24.),('front_black',-85.,24.),('back',422.,32.))


@lru_cache(maxsize=1)
def key_rail_stocks():
    return {name:box(1260,depth,20,(-630,y-depth/2,682)) for name,y,depth in KEY_RAIL_STATIONS}


@lru_cache(maxsize=1)
def prop_lower_receivers():
    cut=threaded_pair(ThreadSpec(3.,.5,20.,clearance=.05,wall=1.3)).female_cutter.shape
    return tuple(cut.translate((626+x,500,845)) for x in (-10.,10.))


@lru_cache(maxsize=1)
def prop_upper_receivers():
    cut=threaded_pair(ThreadSpec(3.,.5,10.,clearance=.05,wall=1.3)).female_cutter.shape.rotate((0,0,0),(1,0,0),180)
    return tuple(cut.translate((540+x,500,1)) for x in (-10.,10.))


@lru_cache(maxsize=1)
def pedal_control_geometry():
    """Three received pedal controls terminate at explicit under-keybed cranks."""
    cq=_cq()
    housing=rounded(box(290,120,50,(-145,-180,95)),12.)
    for x in (-70.,0.,70.):housing=housing.cut(box(18.,122.,18.,(x-9,-181,112)))
    housing=housing.cut(cyl(3.1,292,(-146,-105,120),(1,0,0)))
    plate=cq.Solid.extrudeLinear(cq.Wire.makeEllipse(24,72,(0,0,0),(0,0,1),(1,0,0)),[],(0,0,12))
    plate=rounded(plate,2.5)
    arm=box(17,235,13,(-8.5,-20,8))
    hub=ring(6,3.1,17,(-8.5,135,14),(1,0,0))
    pedal=plate.fuse(arm,hub).cut(cyl(3.1,19,(-9.5,135,14),(1,0,0)),
        box(8.4,15,17,(-4.2,198,7)),cyl(2.1,19,(-9.5,205,16),(1,0,0)))
    # Rod and its eyes are one physical member, with bores through actual joined stock.
    rod=cyl(2.2,514,(0,-35,122))
    for z in (122.,636.):rod=rod.fuse(cyl(5,8,(-4,-35,z),(1,0,0)))
    for z in (122.,636.):rod=rod.cut(cyl(2.1,10,(-5,-35,z),(1,0,0)))
    crank=yz_polygon([(-41,632),(-29,632),(-28,659),(-35,664),(-42,659)],9.)
    fork=box(18,14,13,(-9,-42,629)).cut(box(8.4,16,13,(-4.2,-43,628)))
    crank=crank.fuse(fork).cut(box(8.4,16,14,(-4.2,-43,628)),cyl(2.1,20,(-10,-35,636),(1,0,0)),cyl(2.1,20,(-10,-35,659),(1,0,0)))
    carrier=box(34,34,10,(-17,-52,665)).fuse(box(22,16,19,(-11,-43,646)))
    carrier=carrier.cut(box(10.4,18,19,(-5.2,-44,646)),cyl(2.1,24,(-12,-35,659),(1,0,0)))
    for dy in (-10.,10.):carrier=carrier.cut(cyl(1.55,12,(0,-35+dy,664)))
    return native(housing),native(pedal.clean()),native(rod.clean()),native(crank.clean()),native(carrier.clean())


@lru_cache(maxsize=1)
def pedal_receivers():
    cutter=threaded_pair(ThreadSpec(3.,.5,20.,clearance=.05,wall=1.3)).female_cutter.shape.rotate((0,0,0),(1,0,0),180)
    return tuple(cutter.translate((x,-35+dy,685)) for x in (-70.,0.,70.) for dy in (-10.,10.))
