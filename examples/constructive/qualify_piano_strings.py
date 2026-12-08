"""Explicit CANTOR string-constructor regression, not an assembly audit.

Run: python -m examples.constructive.qualify_piano_strings --output PATH

The regression covers the actual 88 admitted wire definitions, four received
anchor families, and a finite list of named neighboring interfaces. It does not
enumerate assembly pairs, run during ordinary construction, or qualify loaded
strings/acoustics. Native validity alone did not catch the original Boolean loss.
"""
from __future__ import annotations

import argparse
from functools import lru_cache
import hashlib
import json
from math import atan2, degrees, pi
from pathlib import Path
import time

import numpy as np

from cybrgeo.detail_scene import DetailPolicy, native_arrays
from .features import piano_features as f


REPRESENTATIVES=(0,12,43,60)
NAMED_NEIGHBORS=(
    ((12,0),(12,1)),       # Largest two-string gauge.
    ((43,0),(43,1)),
    ((43,1),(43,2)),       # Within-course tuning and mirrored hitch order.
    ((27,1),(28,0)),       # Two/three-string transition.
    ((43,2),(44,0)),       # Reported neighboring-course obstruction.
    ((66,2),(67,0)),       # Upper damped-course boundary.
    ((86,2),(87,0)),       # Shortest speaking lengths and steepest course angle.
)


def require(condition,message):
    if not condition:
        raise AssertionError(message)


def native_bbox(shape):
    b=shape.BoundingBox()
    return [[b.xmin,b.ymin,b.zmin],[b.xmax,b.ymax,b.zmax]]


def world_point(point,center,radial,direction):
    x,y,z=point
    return np.asarray(center)+x*radial+y*direction+np.array([0.,0.,z])


def qualify_course(index):
    solid,center,hitch=f.speaking_string(index)
    path,anchor,a,b,direction,radial,length=f.string_path(index)
    radius=f.string_layout()[index]['radius'];rr=anchor['coil_radius']
    # These are intent witnesses from the owned pre-sweep curve and independent
    # speaking-line datums, not points inferred from the resulting native solid.
    local={
        'inserted_tail':anchor['tail_probe'],
        'speaking_start':(rr,0.,0.),
        'speaking_midpoint':(rr,length/2,0.),
        'bridge_contact':(rr,length*.86,0.),
        'hitch_arrival':(rr,length,0.),
        'hitch_crown':(2*rr,length+rr,0.),
        'received_hitch_tail':(2*rr,length-f.hitch_anchor_path(radius)['bend'],0.),
        'return_tail_end':(2*rr-1.5,length-f.hitch_anchor_path(radius)['bend'],0.),
    }
    local.update({f'coil_{i}':p for i,p in enumerate(anchor['coil_probes'])})
    local.update({f'tangent_transition_{i}':p for i,p in enumerate(anchor['transition_probes'])})
    body=solid.shape.Solids()[0]
    for name,point in local.items():
        p=world_point(point,center,radial,direction)
        require(body.isInside(f._cq().Vector(*p),1e-6),
                f'Course{index}: requested {name} is absent from the native solid')
    nominal=pi*radius**2*path.Length()
    relative=abs(solid.volume-nominal)/nominal
    require(relative<1e-4,f'Course{index}: native pipe volume lost material: {relative}')
    low,high=np.asarray(native_bbox(solid.shape))
    for name,p in [('speaking start',a),('speaking end',b),('hitch center',hitch)]:
        require(np.all(np.asarray(p)>=low-1e-4) and np.all(np.asarray(p)<=high+1e-4),
                f'Course{index}: requested {name} is outside the native envelope')
    return {'course':index,'wire_radius_mm':radius,'native_solids':solid.solid_count,
            'native_volume_mm3':solid.volume,'nominal_pipe_volume_mm3':nominal,
            'relative_volume_error':relative,'speaking_length_mm':length,
            'native_bbox_mm':[low.tolist(),high.tolist()],
            'contained_intent_witnesses':list(local)}


@lru_cache(maxsize=None)
def occurrence(index,unison,member):
    solid,tuning,hitch=f.speaking_string(index);q=f.string_layout()[index]
    offset=f.string_offset(q,unison)
    if member=='wire':return solid.shape.translate(tuple(offset))
    a=np.array(q['start']);b=np.array(q['end']);direction=b-a;direction/=np.linalg.norm(direction)
    radial=np.array([direction[1],-direction[0],0.])
    if member=='tuning':
        angle=degrees(atan2(radial[1],radial[0]))
        return f.tuning_pin(q['radius']).shape.rotate((0,0,0),(0,0,1),angle).translate(tuple(np.array(tuning)+offset))
    if member=='hitch':
        angle=degrees(atan2(radial[1],radial[0]))
        return f.hitch_pin(q['radius']).shape.rotate((0,0,0),(0,0,1),angle).translate(tuple(np.array(hitch)+offset))
    raise ValueError(member)


def measured_pair(name,left,right,*,minimum_distance=.02,nominal_contact=False):
    common=float(left.intersect(right).Volume());distance=float(left.distance(right))
    # Nominal tangent metal/wire contact can return sub-micrometre numerical
    # common-volume noise. This is not a waiver for finite overlap.
    require(common<1e-5,f'{name}: finite native common volume {common}mm3')
    if not nominal_contact:
        require(distance>=minimum_distance,f'{name}: native clearance {distance}mm below {minimum_distance}mm')
    return {'name':name,'common_volume_mm3':common,'distance_mm':distance,
            'minimum_required_distance_mm':0. if nominal_contact else minimum_distance}


def qualify_named_interfaces():
    records=[]
    for index in REPRESENTATIVES:
        wire=occurrence(index,0,'wire')
        for member in ('tuning','hitch'):
            records.append(measured_pair(f'course{index}.received_{member}',wire,
                occurrence(index,0,member),nominal_contact=True))
    for left,right in NAMED_NEIGHBORS[:3]+(NAMED_NEIGHBORS[4],):
        lname=f'{left[0]}.{left[1]}';rname=f'{right[0]}.{right[1]}'
        records.append(measured_pair(f'wire{lname}/wire{rname}',
            occurrence(*left,'wire'),occurrence(*right,'wire')))
    records.append(measured_pair('wire43.2/tuning44.0',occurrence(43,2,'wire'),occurrence(44,0,'tuning')))
    records.append(measured_pair('wire44.0/hitch43.2',occurrence(44,0,'wire'),occurrence(43,2,'hitch')))
    # The neighboring bridge pin is the actual native pin at the owned contact
    # datum. Cover both two-string and three-string radii explicitly.
    for index in (12,43):
        q=f.string_layout()[index];a=np.array(q['start']);b=np.array(q['end']);direction=b-a;direction/=np.linalg.norm(direction)
        radial=np.array([direction[1],-direction[0],0.]);u=1-(q['count']-1)/2
        t=a+q['bridge_fraction']*(b-a)+radial*f.STRING_BANK.unison_pitch*u
        p=t-radial*(q['radius']+f.STRING_BANK.bridge_pin_radius)-direction*3
        pin=f.pin(f.STRING_BANK.bridge_pin_radius,15.).shape.translate((p[0],p[1],855.))
        records.append(measured_pair(f'course{index}.wire0/neighbor_bridge_pin',
            occurrence(index,0,'wire'),pin,
            minimum_distance=f.STRING_BANK.minimum_bridge_lane_clearance))
    return records


def qualify_scalar_interfaces():
    """Exact line/disk bounds on explicitly named adjacent course boundaries."""
    rows=[]
    def frame(index,unison):
        q=f.string_layout()[index];a=np.array(q['start']);b=np.array(q['end']);v=b-a;v/=np.linalg.norm(v)
        n=np.array([v[1],-v[0],0.]);off=f.string_offset(q,unison);rr=f.STRING_BANK.pin_radius+q['radius']
        return q,a+off,b+off,v,n,rr
    def segment_distance(point,a,b):
        delta=b-a;t=np.clip((point-a)@delta/(delta@delta),0.,1.)
        return float(np.linalg.norm(point-a-t*delta))
    for left,right in NAMED_NEIGHBORS:
        if left[0]==right[0]:continue
        margins=[];disks=[]
        for first,second in ((left,right),(right,left)):
            qa,a,b,v,n,rr=frame(*first);qb,c,d,w,m,ss=frame(*second)
            margins.extend(segment_distance(p,a,b)-f.STRING_BANK.pin_radius-qa['radius']
                           for p in (c-m*ss,d+m*ss))
            # The complete compact return stays inside its hitch disk. This
            # bound is conservative for the neighboring finite speaking line.
            disks.append(abs(float(m@(b+n*rr-c)))-rr-qa['radius']-qb['radius'])
        require(min(margins)>.02,f'{left}/{right}: scalar straight/pin clearance failed')
        require(min(disks)>.02,f'{left}/{right}: scalar hitch-disk/line clearance failed')
        rows.append({'courses':[list(left),list(right)],'evidence':'Analytic finite line/pin and conservative hitch disk/infinite line bounds',
                     'minimum_straight_pin_clearance_mm':min(margins),'minimum_hitch_disk_line_clearance_mm':min(disks)})
    dampers=[]
    for index in REPRESENTATIVES:
        q=f.string_layout()[index];stem=f.damper_stem_offset(q['count'])
        lanes=[(j-(q['count']-1)/2)*f.STRING_BANK.unison_pitch for j in range(q['count'])]
        gap=min(abs(x-stem) for x in lanes)-q['radius']-.8
        require(gap>=.2,f'Course{index}: damper stem/playing-wire clearance below0.2mm')
        dampers.append({'course':index,'evidence':'Shared lane and stem radii/offsets','clearance_mm':gap})
    return {'named_course_bounds':rows,'damper_stem_bounds':dampers,
            'largest_unison_wrap_disk_clearance_mm':float(np.hypot(f.STRING_BANK.unison_pitch,f.STRING_BANK.axial_stagger)-2*(f.STRING_BANK.pin_radius+2*.46))}


def qualify_display():
    records=[]
    for index in REPRESENTATIVES:
        solid,_,_=f.speaking_string(index);q=f.string_layout()[index]
        vertices,triangles=native_arrays(solid,DetailPolicy(.1,.15));xyz=vertices[:,:3]
        a=np.array(q['start']);b=np.array(q['end']);direction=b-a;length=np.linalg.norm(direction);direction/=length
        span=(xyz-a)@direction
        require(span.min()<1. and span.max()>length-1.,
                f'Course{index}: native display omitted the requested speaking span')
        records.append({'course':index,'vertices':len(vertices),'triangles':len(triangles),
                        'display_axial_bounds_mm':[float(span.min()),float(span.max())],
                        'requested_speaking_length_mm':float(length)})
    return records


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,
        default=Path('build/constructive/piano_development/string_repair/qualification.json'))
    args=parser.parse_args();started=time.perf_counter();rows=[]
    source_paths=[Path(__file__),Path(f.__file__),Path(__file__).with_name('piano.py')]
    source_hashes={str(p.relative_to(Path.cwd())):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
    for index in range(88):
        rows.append(qualify_course(index))
        if index%16==15:print(f'Native path intent completed for{index+1} courses',flush=True)
    pairs=qualify_named_interfaces();scalar=qualify_scalar_interfaces();display=qualify_display()
    require(source_hashes=={str(p.relative_to(Path.cwd())):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths},'Fixture sources changed during execution')
    receipt={'scope':'Explicit88-course native constructor regression and named local interfaces; no assembly pair enumeration',
        'native_courses':rows,'named_interfaces':pairs,'scalar_interfaces':scalar,'native_display_representatives':display,
        'source_sha256':source_hashes,'sources_unchanged_at_completion':True,
        'elapsed_seconds':time.perf_counter()-started,
        'prior_failure':{'source_revision':'dbdd0ed39e8ce5b4301a95ee0a7eab79e6063755',
            'scene_sha256':'c34293f8705f08222cfaa4dc2d0a2280f7046b634651ff1eebf629d94b16b507',
            'affected_native_course_resources':72,'course43_native_volume_mm3':16.786841432478298,
            'course43_native_y_span_mm':7.959999898687042,
            'failure':'The multiway Boolean returned one valid coil while discarding the speaking span and received tail. Native validity/solid count alone did not detect missing requested geometry.'},
        'result':'passed'}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(receipt,indent=2)+'\n')
    print(json.dumps({'result':'passed','native_courses':len(rows),'named_interfaces':len(pairs),
        'display_representatives':len(display),'elapsed_seconds':receipt['elapsed_seconds'],
        'output':str(args.output)}),flush=True)


if __name__=='__main__':main()
