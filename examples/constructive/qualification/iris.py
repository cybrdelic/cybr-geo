"""Focused constructor-development fixtures. Never imported by product builds.

This deliberately names the pin/slot, rivet, race, stop, fastening and optical
interfaces. It is not a generic assembly pair enumerator or release finalizer.
"""
from pathlib import Path
import sys,json
from dataclasses import replace
from math import sin,cos,radians
from time import perf_counter
import numpy as np
from PIL import Image,ImageDraw
from scipy.ndimage import label
from ..iris import make_example,make_inspection
from ..features.iris_features import (IrisSpec,LeafShape,RingWindows,leaf_geometry,pivot_geometry,
 drive_pin_geometry,carrier_geometry,ring_geometry,race_retention_geometry,cover_geometry,
 fastening_authority,FASTENER_RADIUS,THREAD_Z)
from cybrgeo.solid import _cq
from cybrgeo.detail_features import native_work_snapshot


def _volume_overlap(a,b):
    return abs(a.intersect(b).Volume())


def qualify_assembly_access(s=None,carrier=None,ring=None,cover=None):
    s=s or IrisSpec()
    if carrier is None:carrier=carrier_geometry(s).parts[0][1].shape
    if ring is None:ring=ring_geometry(s,RingWindows()).parts[0][1].shape
    if cover is None:cover=cover_geometry(s).parts[0][1].shape
    rows=[]
    for a in (12.,24.,34.):
        for dz in (0.,3.,7.,12.):
            moving=ring.rotate((0,0,0),(0,0,1),a).translate((0,0,dz))
            v=_volume_overlap(carrier,moving);assert v<1e-8,(a,dz,v)
            rows.append({'ring_angle_deg':a,'axial_insertion_offset_mm':dz,'carrier_intersection_mm3':v})
    clip=race_retention_geometry(s).parts[1][1].shape
    for dz in (0.,1.,3.,7.):
        assert _volume_overlap(cover.translate((0,0,dz)),clip)<1e-8
    assert _volume_overlap(cover,carrier)<1e-8
    for a in (12.,24.,34.):
        assert _volume_overlap(cover,ring.rotate((0,0,0),(0,0,1),a))<1e-8
    return {'geometry_change':'Axially open carrier gate closed by removable native cover sleeve',
        'ring_insertion_samples':rows,'cover_sleeve_circlip_clearance_mm':.25,
        'scope':'Named axial access fixtures and constructive extruded gate, no swaging/process simulation'}


def qualify():
    start=perf_counter();s=IrisSpec();s.admitted();leaf=leaf_geometry(s,LeafShape()).parts[0][1]
    carrier=carrier_geometry(s).parts[0][1].shape
    ring=ring_geometry(s,RingWindows()).parts[0][1].shape
    cover=cover_geometry(s).parts[0][1].shape
    report={'scope':'Named IrisSpec development fixtures; no build-triggered or generic all-pairs audit',
            'native_validity':'Solid intrinsic validity remains active',
            'pin_slot':[],'negative_cases':[]}
    axis=_cq().Edge.makeLine((0,0,-10),(0,0,20))
    for angle in (12.,24.,34.):
        state=s.state(angle);shape=leaf.shape.rotate((0,0,0),(0,0,1),state['leaf_angle_deg']).translate((35.,0,s.layer_z(0)))
        pivot=pivot_geometry(s,0).parts[0][1].shape.translate((35.,0,0))
        a=radians(angle);pin=drive_pin_geometry(s,0).parts[0][1].shape.translate((40*cos(a),40*sin(a),0))
        op=_volume_overlap(shape,pivot);od=_volume_overlap(shape,pin)
        assert op<1e-8 and od<1e-8
        assert shape.distance(pivot)>.069 and shape.distance(pin)>.069
        # The complete lower leaf is compared only to its two nearest named
        # outboard pin corridors; continuous exclusion is derived separately.
        nextpivot=pivot_geometry(s,8).parts[0][1].shape.translate((35*cos(radians(40)),35*sin(radians(40)),0))
        previouspin=drive_pin_geometry(s,8).parts[0][1].shape.translate((40*cos(radians(angle-40)),40*sin(radians(angle-40)),0))
        assert _volume_overlap(shape,nextpivot)<1e-8 and _volume_overlap(shape,previouspin)<1e-8
        report['pin_slot'].append({**state,'own_pivot_overlap_mm3':op,'own_drive_overlap_mm3':od,
            'own_pivot_distance_mm':shape.distance(pivot),'own_drive_distance_mm':shape.distance(pin),
            'next_pivot_distance_mm':shape.distance(nextpivot),'previous_drive_distance_mm':shape.distance(previouspin),
            'clear_inscribed_aperture_diameter_mm':2*shape.distance(axis)})
    pivot=pivot_geometry(s,8).parts[0][1].shape.translate((35.,0,0))
    assert _volume_overlap(pivot,carrier)<1e-8
    pin=drive_pin_geometry(s,8).parts[0][1].shape.translate((40.,0,0))
    assert _volume_overlap(pin,ring)<1e-8
    report['installed_pins']={'carrier_rivet_overlap_mm3':_volume_overlap(pivot,carrier),
                              'ring_drive_pin_overlap_mm3':_volume_overlap(pin,ring)}
    retention=race_retention_geometry(s)
    for name,solid in retention.parts:
        assert _volume_overlap(solid.shape,carrier)<1e-8
    report['ring_capture']=retention.evidence
    report['assembly_access']=qualify_assembly_access(s,carrier,ring,cover)
    assert report['ring_capture']['ring_max_upward_float_mm']<.051
    assert report['ring_capture']['ring_max_downward_float_mm']<.051
    assert .07-max(report['ring_capture']['ring_max_upward_float_mm'],report['ring_capture']['ring_max_downward_float_mm'])>.019
    stop_rows=[]
    for angle in (11.75,12.,34.,34.25):
        moved=ring.rotate((0,0,0),(0,0,1),angle);v=_volume_overlap(moved,carrier)
        if angle in (12.,34.):assert v<1e-8
        else:assert v>1e-5
        stop_rows.append({'ring_angle_deg':angle,'thumb_stop_intersection_mm3':v})
    report['physical_stops']=stop_rows
    _,pair,bolt=fastening_authority();b=bolt.shape.translate((FASTENER_RADIUS,0,THREAD_Z))
    report['cover_fastening']={'bolt_carrier_overlap_mm3':_volume_overlap(b,carrier),
                              'bolt_cover_overlap_mm3':_volume_overlap(b,cover)}
    assert report['cover_fastening']['bolt_carrier_overlap_mm3']<1e-8
    assert report['cover_fastening']['bolt_cover_overlap_mm3']<1e-8
    # Native-derived optical projection is sampled development evidence.  It is
    # not a continuous diffraction/acceptance proof, nor a new runtime gate.
    vertices,triangles=leaf.shape.tessellate(.010,.08)
    xy=np.array([(v.x,v.y) for v in vertices]);pixel=.04;size=1001;mid=size//2
    coords=(np.arange(size)-mid)*pixel;rr=np.hypot(coords[:,None],coords[None,:])
    optical=[]
    for theta in (12.,15.,18.,21.,24.,27.,30.,32.,34.):
        canvas=Image.new('1',(size,size),0);draw=ImageDraw.Draw(canvas)
        beta=radians(s.state(theta)['leaf_angle_deg'])
        p=xy@np.array([[cos(beta),sin(beta)],[-sin(beta),cos(beta)]])+[35.,0.]
        for i in range(s.leaves):
            a=radians(i*40.);v=(p@np.array([[cos(a),sin(a)],[-sin(a),cos(a)]]))/pixel+mid
            for tri in triangles:draw.polygon([tuple(v[k]) for k in tri],fill=1)
        blocked=np.asarray(canvas);free=(~blocked)&(rr<s.fixed_baffle_radius)
        labels,n=label(free);center=labels[mid,mid];assert center>0
        leaks=free&(labels!=center);leak_area=float(leaks.sum()*pixel*pixel)
        assert leak_area==0.,(theta,leak_area)
        clear=labels==center
        optical.append({'theta_deg':theta,'clear_region_count':int(n),'unconnected_light_leak_area_mm2':leak_area,
                        'sampled_aperture_area_mm2':float(clear.sum()*pixel*pixel),
                        'sampled_outer_aperture_radius_mm':float(rr[clear].max())})
    report['optical_projection']={'source':'Actual native leaf tessellation; nine rigid instances; shared native baffle radius',
        'baffle_radius_mm':s.fixed_baffle_radius,'pixel_mm':pixel,'native_chord_mm':.010,'baseline_edge_crown_mm':1.,
        'scope':'Nine sampled ring states, axial projection only; no continuous optical or off-axis acceptance claim',
        'states':optical}
    # Continuous mechanical envelopes do not depend on a sampled whole product.
    beta_max=radians(s.state(34.)['leaf_angle_deg'])
    arm_min_x=35.-24.*sin(beta_max)-1.6
    report['continuous_mechanical_envelopes']={
        'optical_body_to_other_pivot_shoulders_mm':35.-1.55-30.5,
        'optical_body_to_drive_heads_mm':40.-1.02-30.5,
        'slotted_arm_to_other_pivot_x_separation_mm':arm_min_x-(35*cos(radians(40))+1.55),
        'slotted_arm_to_upper_half_other_drive_x_separation_mm':arm_min_x-(40*cos(radians(52))+1.02),
        'slotted_arm_to_lower_half_drive_y_separation_mm':-1.6-(40*sin(radians(-6))+1.02),
        'leaf_surface_to_next_level_surface_mm':s.layer_pitch-s.leaf_thickness,
        'scope':'Optical portion radial endpoint proof; arm capsule coordinate separation by upper/lower half plane; explicit axial strata'}
    assert all(v>0 for k,v in report['continuous_mechanical_envelopes'].items() if k!='scope')
    for name,fn in (
       ('unsupported_leaf_count',lambda:replace(s,leaves=10).admitted()),
       ('unqualified_baffle',lambda:replace(s,fixed_baffle_radius=24.).admitted()),
       ('colliding_axial_stack',lambda:replace(s,layer_pitch=.25).admitted()),
       ('unsupported_pin_clearance',lambda:replace(s,slot_clearance=.01).admitted()),
       ('ring_below_stop',lambda:s.state(11.99)),('ring_above_stop',lambda:s.state(34.01)),
       ('invalid_curvature',lambda:LeafShape(3.).admitted()),
       ('invalid_window_count',lambda:RingWindows(100).admitted())):
        try:fn()
        except ValueError:report['negative_cases'].append({'case':name,'rejected':True})
        else:raise AssertionError(name+' did not reject')
    example=make_example();ids={p.name:id(p.solid) for p in example.parts()};before=native_work_snapshot()
    motion=example.graph.edit({'angle':34.});after=native_work_snapshot()
    assert all(ids[p.name]==id(p.solid) for p in example.parts())
    assert after['executed_native_blocks']==before['executed_native_blocks']
    report['kinematic_reuse']={'rebuilt_feature_count':len(motion.rebuilt),
        'actual_new_native_construction_blocks':after['executed_native_blocks']-before['executed_native_blocks'],
        'all_native_definition_identities_reused':True}
    old_ring=example.graph['control_ring'].parts[0].solid
    topology=example.graph.edit({'windows':RingWindows(18)})
    new_ring=example.graph['control_ring'].parts[0].solid
    assert len(topology.rebuilt)==1 and new_ring is not old_ring and new_ring.volume<old_ring.volume
    assert set(ids)=={p.name for p in example.parts()}
    report['native_topology_edit']={'rebuilt_features':topology.rebuilt,'old_volume_mm3':old_ring.volume,
                                    'new_volume_mm3':new_ring.volume,'stable_component_membership':True}
    curved=example.graph.edit({'leaf_shape':LeafShape(1.7)})
    assert len(curved.rebuilt)==9
    assert example.graph['leaf.00'].parts[0].solid.volume!=leaf.volume
    section=make_inspection(base=example)
    report['native_section']={'native_parts':len(section.parts()),'source_housing_cut':True,'source_mechanism_unchanged':True}
    report['elapsed_seconds']=perf_counter()-start
    return report


if __name__=='__main__':
    output=qualify();dest=Path('build/constructive/evidence/iris_qualification.json');dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps({'qualification':'passed','elapsed_seconds':output['elapsed_seconds'],
       'pin_slot':output['pin_slot'],'physical_stops':output['physical_stops'],
       'optical_projection_states':len(output['optical_projection']['states']),
       'negative_cases':len(output['negative_cases']),'evidence':str(dest)},indent=2))
