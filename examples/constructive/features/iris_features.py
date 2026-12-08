"""Native, relationship-owned stacked optical diaphragm constructors.

The unusual nine axial guide levels are intentional.  This is not a claim that
flat conventional iris blades can overlap cyclically without axial displacement.
The optical portion's continuous radial envelope and the outboard pin sectors
are authored before any member is emitted; no product-pair traversal is used.
"""
from dataclasses import dataclass, asdict
from functools import lru_cache
from math import atan2, asin, cos, sin, radians, degrees, hypot, isfinite, pi

from cybrgeo.solid import Solid, _cq
from cybrgeo.detail_features import ThreadSpec, threaded_pair, socket_bolt, _Work


def _cyl(radius, height, z=0., x=0., y=0.):
    return _cq().Solid.makeCylinder(radius,height,(x,y,z))


def _annulus(ro,ri,h,z=0.):
    cq=_cq()
    return cq.Solid.extrudeLinear(cq.Wire.makeCircle(ro,(0,0,z),(0,0,1)),
                                 [cq.Wire.makeCircle(ri,(0,0,z),(0,0,1))],(0,0,h))


def _capsule_y(a,b,r,h,z=0.):
    cq=_cq()
    return (cq.Workplane('XY',origin=(0,0,z)).moveTo(r,a).lineTo(r,b)
            .threePointArc((0,b+r),(-r,b)).lineTo(-r,a)
            .threePointArc((0,a-r),(r,a)).close().extrude(h).val())


def _sector(r0,r1,a,b,z,h):
    """Exact arc-bounded annular tool, angles in degrees, span <180."""
    cq=_cq();p=lambda r,t:(r*cos(radians(t)),r*sin(radians(t)))
    return (cq.Workplane('XY',origin=(0,0,z)).moveTo(*p(r0,a)).lineTo(*p(r1,a))
            .threePointArc(p(r1,(a+b)/2),p(r1,b)).lineTo(*p(r0,b))
            .threePointArc(p(r0,(a+b)/2),p(r0,a)).close().extrude(h).val())


@dataclass(frozen=True)
class IrisSpec:
    leaves:int=9
    pivot_radius:float=35.
    drive_radius:float=40.
    optical_envelope:float=30.5
    fixed_baffle_radius:float=19.
    theta_min:float=12.
    theta_max:float=34.
    leaf_thickness:float=.20
    layer_pitch:float=.45
    first_layer:float=5.05
    pivot_journal:float=.70
    pivot_clearance:float=.08
    drive_journal:float=.55
    slot_clearance:float=.10
    ring_bottom:float=2.85
    ring_top:float=4.05
    carrier_top:float=4.0
    cover_bottom:float=9.6
    outer_radius:float=49.

    def admitted(self):
        # These fixed interfaces are a qualified family, not unconstrained CAD.
        if self.leaves!=9 or self.pivot_radius!=35. or self.drive_radius!=40.:
            raise ValueError('Qualified nine-leaf R35/R40 pin family required')
        if (self.theta_min,self.theta_max)!=(12.,34.) or self.optical_envelope!=30.5 or self.fixed_baffle_radius!=19.:
            raise ValueError('Pin sectors and optical crop require the qualified interval')
        if not .16<=self.leaf_thickness<=.24 or self.layer_pitch<self.leaf_thickness+.20:
            raise ValueError('Each leaf requires its own axial level and 0.20 mm free spacing')
        if (self.first_layer,self.layer_pitch)!=(5.05,.45):
            raise ValueError('Qualified carrier/cover axial stack required')
        if (self.pivot_journal,self.pivot_clearance,self.drive_journal,self.slot_clearance)!=(.70,.08,.55,.10):
            raise ValueError('Pin journal and receiving-clearance family is fixed')
        if (self.ring_bottom,self.ring_top,self.carrier_top,self.cover_bottom,self.outer_radius)!=(2.85,4.05,4.0,9.6,49.):
            raise ValueError('Qualified race/capture/housing interface required')
        if self.layer_z(8)+self.leaf_thickness+.35>=self.cover_bottom:
            raise ValueError('Retained highest leaf exceeds cover reservation')
        return True

    def layer_z(self,i):
        if type(i) is not int or not 0<=i<self.leaves:raise ValueError('Leaf index outside declared stack')
        return self.first_layer+i*self.layer_pitch

    def state(self,theta):
        if not isfinite(theta) or not self.theta_min<=theta<=self.theta_max:
            raise ValueError('Ring angle outside physical stop interval')
        t=radians(theta);dx=self.drive_radius*cos(t)-self.pivot_radius;dy=self.drive_radius*sin(t)
        return {'theta_deg':float(theta),'leaf_angle_deg':degrees(atan2(dy,dx))-90.,
                'slot_coordinate_mm':hypot(dx,dy)}

    @property
    def slot_limits(self):
        return (self.state(self.theta_min)['slot_coordinate_mm']-.35,
                self.state(self.theta_max)['slot_coordinate_mm']+.35)

    @property
    def thumb_half_width(self):return 1.2

    @property
    def thumb_window_angles(self):
        da=degrees(asin(self.thumb_half_width/44.4))
        return self.theta_min-da,self.theta_max+da


@dataclass(frozen=True)
class LeafShape:
    crown:float=1.
    def admitted(self):
        if not isfinite(self.crown) or not .6<=self.crown<=2.0:
            raise ValueError('Curved aperture-edge crown is 0.6..2.0 mm')
        return True


@dataclass(frozen=True)
class RingWindows:
    count:int=9
    def admitted(self):
        if type(self.count) is not int or self.count not in (9,18):
            raise ValueError('Qualified ring window populations are nine or eighteen')
        return True


@dataclass(frozen=True)
class NativeProduct:
    parts:tuple
    evidence:dict


@lru_cache(maxsize=24)
def leaf_geometry(s:IrisSpec,shape:LeafShape):
    s.admitted();shape.admitted();cq=_cq();w=_Work(20);h=s.leaf_thickness
    # Inner and outer circular arcs create a genuine curved crescent footprint.
    profile=w.call('curved formed-leaf outline',lambda:(cq.Workplane('XY')
        .moveTo(-6.,-1.6).threePointArc((-22.,-shape.crown),(-40.,10.))
        .threePointArc((-26.,23.),(-6.,7.)).close().extrude(h).val()))
    # In this x<0 domain the radial maximum over the admitted angular interval
    # is at an endpoint.  Therefore these two exact circles reserve the entire
    # continuous motion envelope, not merely two sampled collision states.
    for theta in (s.theta_min,s.theta_max):
        b=radians(s.state(theta)['leaf_angle_deg'])
        cx=-s.pivot_radius*cos(b);cy=s.pivot_radius*sin(b)
        tool=_cyl(s.optical_envelope,h+.4,-.2,cx,cy)
        profile=w.call('continuous optical-envelope crop',lambda p=profile,t=tool:p.intersect(t))
    neck=cq.Solid.makeBox(8.,4.,h,(-8.,-1.5,0))
    pivot=_cyl(2.2,h)
    arm=_capsule_y(0.,24.0,1.6,h)
    body=w.call('owned neck pivot and drive arm union',lambda:profile.fuse(neck,pivot,arm))
    lo,hi=s.slot_limits
    slot=_capsule_y(lo,hi,s.drive_journal+s.slot_clearance,h+.4,-.2)
    bore=_cyl(s.pivot_journal+s.pivot_clearance,h+.4,-.2)
    leaf=w.call('actual pivot aperture and longitudinal receiving slot',lambda:Solid(body.cut(slot,bore)))
    return NativeProduct((('leaf',leaf),),{**w.evidence(),'constructor':'curved stacked diaphragm leaf',
        'shape':asdict(shape),'leaf_thickness_mm':h,'continuous_optical_radial_envelope_mm':s.optical_envelope,
        'optical_envelope_scope':'Curved optical portion only; neck and slotted arm have separate outboard sector reservation',
        'slot_end_centers_mm':[lo,hi],'slot_radius_mm':s.drive_journal+s.slot_clearance,
        'pivot_bore_radius_mm':s.pivot_journal+s.pivot_clearance,'native_leaf_solids':leaf.solid_count})


@lru_cache(maxsize=24)
def pivot_geometry(s:IrisSpec,index:int):
    s.admitted();z=s.layer_z(index);w=_Work(8);cq=_cq()
    # Double-headed installed rivet: lower head rests in a real counterbore;
    # shoulder seats the carrier, then supports the selected leaf guide level.
    stem=_cyl(s.pivot_journal,z+s.leaf_thickness+.07-1.,1.)
    foot=_cyl(1.25,.45,.55)
    shoulder=_cyl(1.55,z-.07-s.carrier_top,s.carrier_top)
    head=_cyl(1.18,.28,z+s.leaf_thickness+.07)
    pin=w.call('retained carrier rivet with axial guide shoulder',lambda:Solid(stem.fuse(foot,shoulder,head)))
    return NativeProduct((('pivot',pin),),{**w.evidence(),'journal_radius_mm':s.pivot_journal,
        'leaf_lower_clearance_mm':.07,'leaf_upper_clearance_mm':.07,
        'carrier_seat_z_mm':s.carrier_top,'leaf_level_z_mm':z,
        'retention':'Installed double-headed rivet; lower head captured in carrier counterbore, upper head upset after leaf assembly'})


@lru_cache(maxsize=24)
def drive_pin_geometry(s:IrisSpec,index:int):
    s.admitted();z=s.layer_z(index);w=_Work(8)
    stem=_cyl(s.drive_journal,z+s.leaf_thickness+.07-s.ring_bottom,s.ring_bottom)
    foot=_cyl(1.0,.30,s.ring_bottom-.30)
    shoulder=_cyl(.95,z-.07-s.ring_top,s.ring_top)
    head=_cyl(1.02,.28,z+s.leaf_thickness+.07)
    pin=w.call('captured ring pin and axial slot-guide shoulder',lambda:Solid(stem.fuse(foot,shoulder,head)))
    return NativeProduct((('drive_pin',pin),),{**w.evidence(),'journal_radius_mm':s.drive_journal,
        'ring_receiving_radius_mm':s.drive_journal+.05,'leaf_level_z_mm':z,
        'retention':'Installed double-headed pin; flange below ring, shoulder above ring, upset head above leaf slot'})


@lru_cache(maxsize=4)
def fastening_authority():
    spec=ThreadSpec(2.5,.45,2.2,.05,wall=1.)
    return spec,threaded_pair(spec),socket_bolt(spec,grip=2.4,head_radius=2.,head_height=1.1,socket_flat=1.5)


FASTENER_ANGLES=(0.,90.,180.,270.)
FASTENER_RADIUS=46.3
THREAD_Z=5.6


@lru_cache(maxsize=8)
def carrier_geometry(s:IrisSpec):
    s.admitted();w=_Work(32);cq=_cq()
    floor=_annulus(49.,s.fixed_baffle_radius,2.5)
    inner=_annulus(37.5,s.fixed_baffle_radius,s.carrier_top-2.5,2.5)
    outer=_annulus(49.,44.4,s.cover_bottom-2.5,2.5)
    stock=w.call('turned carrier floor and coaxial race walls',lambda:floor.fuse(inner,outer))
    tools=[]
    for i in range(s.leaves):
        a=radians(i*40.);x=s.pivot_radius*cos(a);y=s.pivot_radius*sin(a)
        tools.extend((_cyl(s.pivot_journal+.08,s.carrier_top+.4,-.2,x,y),_cyl(1.4,1.2,-.2,x,y)))
    # Real spring-retainer groove, continuously open from the ring insertion bore.
    tools.append(_annulus(44.9,43.8,.40,4.30))
    # Thumb slot ends supply the admitted rotation stops. Its angular expansion
    # is derived from the rectangular lug's half width at the inner wall.
    a0,a1=s.thumb_window_angles
    # This sector is open to the top so the integral thumb/ring can actually be
    # inserted. The removable cover owns the closing upper sleeve segment.
    tools.append(_sector(43.5,50.0,a0,a1,2.70,s.cover_bottom-2.70+.3))
    _,pair,_=fastening_authority()
    for a in FASTENER_ANGLES:
        t=radians(a);x=FASTENER_RADIUS*cos(t);y=FASTENER_RADIUS*sin(t)
        tools.append(pair.female_cutter.shape.translate((x,y,THREAD_Z)))
        tools.append(_cyl(1.38,s.cover_bottom-(THREAD_Z+2.2)+.3,THREAD_Z+2.2,x,y))
    body=w.call('carrier counterpart bores threads ring groove and stop slot',lambda:Solid(stock.cut(*tools)))
    return NativeProduct((('carrier',body),),{**w.evidence(),'outer_diameter_mm':98.,
        'optical_bore_diameter_mm':2*s.fixed_baffle_radius,'carrier_journal_seat_z_mm':s.carrier_top,
        'ring_radial_clearance_inner_mm':.15,'ring_radial_clearance_outer_mm':.20,
        'ring_lower_free_space_mm':s.ring_bottom-2.5,'drive_pin_foot_floor_clearance_mm':s.ring_bottom-.30-2.5,
        'thumb_stop_angles_deg':[s.theta_min,s.theta_max],
        'thumb_axial_insertion_window_angles_deg':[a0,a1],
        'receiver_authority':'Shared IrisSpec and common-phase ThreadPair',
        'pivot_counterbore_radius_mm':1.4,'pivot_counterbore_seat_z_mm':1.})


@lru_cache(maxsize=8)
def ring_geometry(s:IrisSpec,windows:RingWindows):
    s.admitted();windows.admitted();w=_Work(20);cq=_cq();h=s.ring_top-s.ring_bottom
    ann=_annulus(44.2,37.65,h,s.ring_bottom)
    lug=cq.Solid.makeBox(10.0,2*s.thumb_half_width,.90,(43.,-s.thumb_half_width,2.85))
    knob=_cyl(2.4,5.5,2.85,53.,0.)
    stock=w.call('control ring integral thumb stem and turned finger barrel',lambda:ann.fuse(lug,knob))
    tools=[]
    for i in range(s.leaves):
        a=radians(i*40.);tools.append(_cyl(s.drive_journal+.05,h+.4,s.ring_bottom-.2,s.drive_radius*cos(a),s.drive_radius*sin(a)))
    for i in range(windows.count):
        a=i*360./windows.count+20.
        oval=(cq.Workplane('XY',origin=(42.3,0,s.ring_bottom-.2)).ellipse(.9,.48).extrude(h+.4).val()
              .rotate((0,0,0),(0,0,1),a))
        tools.append(oval)
    for i in range(20):
        a=2*pi*i/20;tools.append(_cyl(.21,4.4,3.45,53.+2.38*cos(a),2.38*sin(a)))
    ring=w.call('pin receivers native through windows and twenty finger flutes',lambda:Solid(stock.cut(*tools)))
    return NativeProduct((('control_ring',ring),),{**w.evidence(),'window_count':windows.count,
        'pin_receiving_radius_mm':s.drive_journal+.05,'ring_inner_radius_mm':37.65,'ring_outer_radius_mm':44.2,
        'thumb_lug_width_mm':2*s.thumb_half_width,'thumb_axis_radius_mm':53.,'native_knurl_flutes':20})


@lru_cache(maxsize=8)
def race_retention_geometry(s:IrisSpec):
    s.admitted();w=_Work(12);cq=_cq()
    thrust=w.call('native ring axial capture washer',lambda:Solid(_annulus(44.30,43.,.25,4.08)))
    clip=_annulus(44.75,43.05,.35,4.33)
    opening=_sector(42.,46.,-6.,6.,4.10,.8)
    tools=[opening]
    for a in (-9.,9.):
        t=radians(a);tools.append(_cyl(.35,.8,4.1,43.9*cos(t),43.9*sin(t)))
    circlip=w.call('spring capture ring with native opening and plier receivers',lambda:Solid(clip.cut(*tools)))
    return NativeProduct((('thrust_washer',thrust),('capture_circlip',circlip)),{**w.evidence(),
        'ring_upper_clearance_mm':4.08-s.ring_top,'circlip_groove_axial_range_mm':[4.30,4.70],
        'ring_max_upward_float_mm':4.70-.35-.25-s.ring_top,
        'ring_max_downward_float_mm':s.ring_bottom-.30-2.5,
        'leaf_axial_clearance_each_side_mm':.07,
        'circlip_groove_radial_recess_mm':.5,'washer_overlap_ring_mm':1.2,
        'scope':'Installed spring clip geometry; elastic insertion force and fatigue are not qualified'})


@lru_cache(maxsize=8)
def cover_geometry(s:IrisSpec):
    s.admitted();w=_Work(20);cq=_cq()
    # Native revolved bevels are geometry at every representation scale.
    profile=[(s.fixed_baffle_radius,9.6),(49.,9.6),(49.,10.65),(48.35,11.3),
             (s.fixed_baffle_radius+2.,11.3),(s.fixed_baffle_radius,10.3)]
    stock=w.call('turned optical bezel with native edge breaks',lambda:(cq.Workplane('XZ').polyline(profile).close().revolve().val()))
    a0,a1=s.thumb_window_angles
    # This detachable sleeve closes the carrier's assembly gate. Its R45
    # interior passes the installed R44.75 circlip during axial insertion;
    # the remaining carrier groove supplies radial retention around the rest
    # of the circumference. Inset end faces give assembly clearance.
    sleeve=_sector(45.,49.,a0+.15,a1-.15,3.95,s.cover_bottom-3.95)
    stock=w.call('removable cover sleeve closing the ring insertion gate',lambda:stock.fuse(sleeve))
    tools=[]
    for a in FASTENER_ANGLES:
        t=radians(a);x=FASTENER_RADIUS*cos(t);y=FASTENER_RADIUS*sin(t)
        tools.extend((_cyl(1.38,2.2,9.4,x,y),_cyl(2.15,1.3,10.2,x,y)))
    # A real recessed index system follows the control interface; no texture decal.
    for i in range(12):
        a=12.+i*2.;r=40.4 if i%3==0 else 41.2
        cutter=cq.Solid.makeBox(43.-r,.20,.22,(r,-.10,11.13)).rotate((0,0,0),(0,0,1),a)
        tools.append(cutter)
    # Shallow native concentric tooling recesses provide a readable machined bezel.
    for r in (25.4,26.1):tools.append(_annulus(r+.10,r-.10,.20,11.18))
    cover=w.call('cover receiving bores head seats and engraved angular index',lambda:Solid(stock.cut(*tools)))
    return NativeProduct((('cover',cover),),{**w.evidence(),'cover_seat_z_mm':s.cover_bottom,
        'fixed_baffle_radius_mm':s.fixed_baffle_radius,
        'removable_sleeve_lower_z_mm':3.95,'sleeve_to_circlip_radial_clearance_mm':.25,
        'sleeve_gate_end_clearance_degrees':.15,
        'fastener_head_seat_z_mm':10.2,'counterbore_radius_mm':2.15,'native_index_marks':12,
        'engraving_depth_mm':.17,'cover_highest_rivet_clearance_mm':s.cover_bottom-(s.layer_z(8)+s.leaf_thickness+.35)})


@lru_cache(maxsize=4)
def fastener_geometry():
    spec,pair,bolt=fastening_authority()
    return NativeProduct((('cover_screw',bolt),),{'constructor':'qualified common-phase socket fastener',
        'thread_spec':asdict(spec),'thread_origin_z_mm':THREAD_Z,'head_seat_z_mm':10.2,
        'receiving_thread_in':'carrier','receiving_clearance_and_counterbore_in':'cover'})
