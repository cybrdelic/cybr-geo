"""Named development fixtures for AURIS; never imported by the constructor.

This is finite family qualification of declared counterparts. It is not a
whole-product audit, motion certificate, acoustic model, or release gate.
"""
from __future__ import annotations
import argparse
import json
import time
from dataclasses import asdict
from pathlib import Path
import numpy as np
from ..api import Part
from cybrgeo.solid import _cq
from ..features.headphone_features import (
    CupSpec,CushionSpec,FitSpec,cup_geometry,baffle_geometry,cushion_geometry,
    driver_geometry,yoke_geometry,headband_geometry,SWIVEL,FEEDTHROUGH,
    HOUSING_CLAMP,DRIVER_CLAMP,DRIVER_SEAT,DRIVER_STACK,BAND,PAD_CAPTURE)
from cybrgeo.detail_scene import DetailPolicy,representation_arrays
from ..headphones import make_example,mount


def qualify():
    start=time.perf_counter()
    cup=cup_geometry();baffle=baffle_geometry();pad=cushion_geometry()
    driver=driver_geometry();yoke=yoke_geometry();band=headband_geometry()
    observations=[]
    def disjoint(label,a,b):
        t=time.perf_counter()
        volume=float(a.intersect(b).Volume())
        observations.append({'counterparts':label,'intersection_mm3':volume,'seconds':time.perf_counter()-t})
        if volume>1e-7:raise AssertionError((label,volume))

    # Every pair below is a specific receiving, routing or retention relation.
    disjoint('shell / its housing screw 0',cup['shell'].shape,cup['shell_screw_0'].shape)
    disjoint('basket / its driver screw 0',driver['basket'].shape,driver['driver_screw_0'].shape)
    disjoint('forward dust cap / reserved central pole envelope',driver['dust_cap'].shape,driver['pole'].shape)
    disjoint('baffle / received basket seating annulus',baffle['baffle'].shape,driver['basket'].shape)
    disjoint('baffle / captured diaphragm lip',baffle['baffle'].shape,driver['diaphragm'].shape)
    disjoint('baffle / installed flexible cushion bead',baffle['baffle'].shape,pad['cover'].shape)
    disjoint('cover / its received seam welt',pad['cover'].shape,pad['seam'].shape)
    disjoint('pad backing / received housing screw head',pad['cover'].shape,cup['shell_screw_0'].shape)
    disjoint('pad backing / received driver screw head',pad['cover'].shape,driver['driver_screw_0'].shape)
    disjoint('shell / yoke pivot seats',cup['shell'].shape,yoke['yoke'].shape)
    disjoint('yoke / outer pivot washer',yoke['yoke'].shape,yoke['pivot_washer_1'].shape)
    disjoint('shell / inner pivot thrust washer',cup['shell'].shape,yoke['pivot_thrust_washer_1'].shape)
    disjoint('shell / shouldered ceramic feedthrough',cup['shell'].shape,driver['insulator_0'].shape)
    disjoint('ceramic feedthrough / its bonded copper pin',driver['insulator_0'].shape,driver['input_pin_0'].shape)
    for lead in ('lead_0','lead_1'):
        for receiver in ('magnet','return_plate','pole','basket','diaphragm'):
            disjoint(f'{lead} / named {receiver} routing boundary',driver[lead].shape,driver[receiver].shape)

    # One real terminal clevis, at the two authored end positions; no sweep.
    cq=_cq()
    for travel in (0.,BAND.travel):
        matrix=mount(1);matrix[2,3]+=travel
        placed=yoke['yoke'].shape.moved(cq.Plane(origin=(79.,0.,76.+travel),xDir=(0,1,0),normal=(1,0,0)).location)
        disjoint(f'band clevis / right yoke at {travel:g} mm height',band['spring'].shape,placed)
        disjoint(f'band cushion / right yoke at {travel:g} mm height',band['cushion'].shape,placed)

    displays={}
    for name in ('voice_coil','lead_0','lead_1'):
        part=Part(name,driver[name],'copper',np.eye(4),'driver',name,driver['display'][name])
        t=time.perf_counter();vertices,triangles,evidence=representation_arrays(part,DetailPolicy(.025,.12))
        if evidence['method']!='same_native_curve_sampled_display':
            raise AssertionError((name,evidence))
        displays[name]={'seconds':time.perf_counter()-t,'triangles':len(triangles),**evidence}

    example=make_example();original=example.parts()
    graph=example.graph
    old_cup=graph['right.cup'];old_driver=graph['right.driver']
    edit=graph.edit({'cup':CupSpec(2.2,7)})
    if set(edit.rebuilt)!={'right.cup','left.cup'}:raise AssertionError(edit)
    if graph['right.driver'] is not old_driver:raise AssertionError('Unrelated driver rebuilt')
    if graph['right.cup'].parts[0].solid is old_cup.parts[0].solid:raise AssertionError('Vent geometry unchanged')
    cup_edit=asdict(edit)
    old_pad=graph['right.cushion']
    edit=graph.edit({'cushion':CushionSpec(27.)})
    if set(edit.rebuilt)!={'right.cushion','left.cushion'}:raise AssertionError(edit)
    if graph['right.cushion'].parts[0].solid is old_pad.parts[0].solid:raise AssertionError('Pad geometry unchanged')
    pad_edit=asdict(edit)
    before={p.name:p.solid for p in example.parts()}
    edit=graph.edit({'swivel':6.})
    after=example.parts()
    if any(p.solid is not before[p.name] for p in after):raise AssertionError('Pose changed native definition')
    if {p.name for p in original}!={p.name for p in after}:raise AssertionError('Component identity changed')
    pose_edit=asdict(edit)

    rejected=[]
    for label,fn in [('thin wall',lambda:CupSpec(1.7,5)),('unsupported vent family',lambda:CupSpec(2.2,6)),
                     ('oversized cushion',lambda:CushionSpec(27.1)),('unsupported fit',lambda:FitSpec(swivel=6.1))]:
        try:fn()
        except ValueError:rejected.append(label)
        else:raise AssertionError(label)
    revision=graph.revision
    try:graph.edit({'swivel':6.1})
    except ValueError:pass
    else:raise AssertionError('Out-of-domain swivel admitted')
    if graph.revision!=revision:raise AssertionError('Rejected edit published')
    return {'scope':'Finite named family-development fixtures, not a whole-product audit',
        'elapsed_seconds':time.perf_counter()-start,'counterpart_observations':observations,
        'display_observations':displays,'native_occurrences':len(original),
        'native_definitions':len({id(p.solid) for p in original}),
        'feature_member_cap':max(s['max_parts'] for s in example.limits['feature_scopes'].values()),
        'geometry_edits':[cup_edit,pad_edit],'pose_edit':pose_edit,'rejected_inputs':rejected,
        'shared_interfaces':{k:asdict(v) for k,v in [('housing_clamp',HOUSING_CLAMP),('driver_clamp',DRIVER_CLAMP),
             ('swivel',SWIVEL),('feedthrough',FEEDTHROUGH),('driver_seat',DRIVER_SEAT),('driver_stack',DRIVER_STACK),('band',BAND),('pad_capture',PAD_CAPTURE)]},
        'not_qualified':['continuous motion interval','contact forces','spring fatigue','bond strength','frequency response','magnetic field']}


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path);args=parser.parse_args()
    result=qualify();payload=json.dumps(result,indent=2)+'\n'
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(payload)
    print(payload)
