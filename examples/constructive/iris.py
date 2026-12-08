"""LUCENT: original native nine-level variable optical diaphragm."""
from math import sin,cos,radians
from .api import Part,Bundle,Example,translation,rotation
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from .features.iris_features import (IrisSpec,LeafShape,RingWindows,leaf_geometry,pivot_geometry,
 drive_pin_geometry,carrier_geometry,ring_geometry,race_retention_geometry,cover_geometry,
 fastener_geometry,FASTENER_ANGLES,FASTENER_RADIUS,THREAD_Z)


def _bundle(prefix,product,material,group,matrix=None,role=''):
    return Bundle(tuple(Part(prefix+'.'+name,solid,material,matrix,group,role)
                        for name,solid in product.parts),{'construction':product.evidence})


def _radial(r,angle,z=0):
    a=radians(angle)
    return translation(r*cos(a),r*sin(a),z)


def _leaf(d,i):
    s=d['interfaces'];a=i*40.;state=s.state(d['angle'])
    frame=_radial(s.pivot_radius,a,s.layer_z(i))@rotation((0,0,1),a+state['leaf_angle_deg'])
    p=leaf_geometry(s,d['leaf_shape'])
    b=_bundle(f'leaf.{i:02d}',p,'iris_blade','leaves',frame,'Curved optical leaf with pivot bore and real longitudinal drive slot')
    return Bundle(b.parts,{**b.metrics,'state':state,'layer_z_mm':s.layer_z(i)})


def _pivot(d,i):
    s=d['interfaces'];return _bundle(f'pivot.{i:02d}',pivot_geometry(s,i),'steel','pivots',
        _radial(s.pivot_radius,i*40.),'Double-headed installed carrier rivet with actual shoulder and axial capture')


def _pin(d,i):
    s=d['interfaces'];return _bundle(f'drive.{i:02d}',drive_pin_geometry(s,i),'brass','drive_pins',
        _radial(s.drive_radius,i*40.+d['angle']),'Double-headed retained drive pin received by ring and moving blade slot')


def make_example():
    s=IrisSpec();shape=LeafShape();windows=RingWindows()
    features={
      'carrier':Feature(('interfaces',),lambda d:_bundle('housing',carrier_geometry(d['interfaces']),'satin_black','housing')),
      'control_ring':Feature(('interfaces','angle','windows'),lambda d:_bundle('control',ring_geometry(d['interfaces'],d['windows']),
              'brass','control',rotation((0,0,1),d['angle']),'Coaxial ring and integral fluted thumb barrel')),
      'race_retention':Feature(('interfaces',),lambda d:_bundle('race',race_retention_geometry(d['interfaces']),'steel','retention')),
      'cover':Feature(('interfaces',),lambda d:_bundle('bezel',cover_geometry(d['interfaces']),'iris_blue','cover')),
    }
    for i in range(9):
        features[f'leaf.{i:02d}']=Feature(('interfaces','angle','leaf_shape'),lambda d,i=i:_leaf(d,i))
        features[f'pivot.{i:02d}']=Feature(('interfaces',),lambda d,i=i:_pivot(d,i))
        features[f'drive.{i:02d}']=Feature(('interfaces','angle'),lambda d,i=i:_pin(d,i))
    for i,a in enumerate(FASTENER_ANGLES):
        features[f'cover_screw.{i}']=Feature((),lambda d,i=i,a=a:_bundle(f'fastening.{i}',fastener_geometry(),
            'steel','cover_fasteners',_radial(FASTENER_RADIUS,a,THREAD_Z)))
    graph=InterfaceGraph({'interfaces':Interface(s,lambda v:v.admitted()),
        'angle':Interface(24.,lambda v:12.<=v<=34.),'leaf_shape':Interface(shape,lambda v:v.admitted()),
        'windows':Interface(windows,lambda v:v.admitted())},features,max_affected=40,max_edges=80)
    scopes={key:{'path':['iris','mechanism',key],'max_parts':2 if key=='race_retention' else 1,
                 'chord_mm':.015 if key.startswith(('leaf','pivot','drive')) else .025,
                 'angle_radians':.12} for key in features}
    cameras={
      'hero':{'eye':[102,-136,146],'target':[0,0,4.5],'lens':65,'frame_fill':1.00,'exposure':-1.5},
      'mechanism':{'eye':[85,-110,183],'target':[0,0,4.5],'lens':65,'frame_fill':.98,'exposure':-1.6,
                   'exclude_groups':['housing','cover','cover_fasteners'],'floor':False},
      'macro':{'eye':[65,-7,66],'target':[34,10,6.1],'lens':76,'fit':False,'exposure':-2.0,
                   'exclude_groups':['housing','cover','cover_fasteners'],'floor':False},
      'section':{'eye':[104,-144,136],'target':[0,0,4.5],'lens':65,'frame_fill':1.00,'exposure':-1.5},
    }
    edits=[
      {'name':'aperture_24_to_34_degrees','kind':'kinematic','changes':{'angle':34.},'export':True,
       'verify':lambda g:g['interfaces'].state(g['angle'])},
      {'name':'ring_9_to_18_native_windows','changes':{'windows':RingWindows(18)},'export':True,
       'verify':lambda g:g['control_ring'].metrics['construction']},
      {'name':'curved_edge_crown_1_to_1p7_mm','changes':{'leaf_shape':LeafShape(1.7)},'export':True,
       'verify':lambda g:g['leaf.00'].metrics['construction']},
    ]
    return Example('LUCENT / Nine-level variable optical diaphragm',graph,tuple(features),cameras,edits,
       {'feature_scopes':scopes,'native_geometry':'Original CYBR native solids; no product geometry imports',
        'functional_scope':'Nine curved leaves, shared pin-slot kinematics, explicit guide levels, retained pins, captured coaxial ring, physical thumb stops and common-phase cover fastening',
        'assembly_state':'Installed swaged-rivet optical module; cover and sleeve hidden only in declared mechanism/macro cameras',
        'motion_interval_deg':[12.,34.],'leaf_plane_spacing_mm':.45,
        'not_qualified':['Swaging or clip insertion process','Optical diffraction/stray light','Friction torque and endurance','Material strength and production tolerances'],
        'inspection_hook':'make_inspection(section, base=example) cuts actual source cover and carrier'})


INSPECTIONS=('section',)


def make_inspection(kind='section',base=None):
    if kind!='section':raise ValueError('Only the native optical-module section is defined')
    from cybrgeo.solid import Solid,_cq
    from dataclasses import replace
    base=base or make_example();cq=_cq()
    # A declared y=-0.17 plane avoids exact native seam coincidence. The cut
    # changes only housing/cover; the real blade stack and hardware stay intact.
    cutter=cq.Solid.makeBox(130.,65.,30.,(-65.,-65.17,-2.))
    features={}
    for key in base.outputs:
        original=base.graph[key]
        if key in ('carrier','cover'):
            parts=tuple(replace(p,solid=Solid(p.solid.shape.cut(cutter))) for p in original.parts)
            original=Bundle(parts,{**original.metrics,'inspection_cut_plane_y_mm':-.17})
        features[key]=Feature((),lambda d,b=original:b)
    graph=InterfaceGraph({},features,max_affected=40,max_edges=80)
    limits={**base.limits,'inspection':'Actual native section of source housing and cover; mechanism source solids retained'}
    return Example(base.title+' / Native section',graph,base.outputs,base.cameras,[],limits)
