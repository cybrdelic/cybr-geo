"""VELLUM / piston fountain pen: source-native construction across detail scales."""
from dataclasses import replace
import numpy as np
from .api import Part, Bundle, Example, translation, rotation
from cybrgeo.interface_graph import InterfaceGraph, Interface, Feature
from .features.pen_features import (NibFeedSpec,CrownSpec,FeedChannels,PenInterfaces,PistonState,nib_geometry,feed_geometry,
    grip_geometry,barrel_geometry,piston_geometry,guide_geometry,spindle_geometry,knob_geometry,
    cap_geometry,clip_geometry,native_section)


# Manufacturing X,Y,Z -> display Y,Z,X; the nib crown faces upward.
PEN=np.array([[0.,0.,1.,0.],[1.,0.,0.,0.],[0.,1.,0.,8.1],[0.,0.,0.,1.]])
CAP=PEN@translation(-24.,0.,78.)


def _parts(name,product,materials,*,cap=False,motion=None,shift=0.,group=None):
    pose=CAP if cap else PEN
    if shift:pose=pose@translation(0,0,shift)
    if motion is not None:pose=pose@rotation((0,0,1),motion)
    parts=[]
    for key,mat in materials.items():
        parts.append(Part(f'pen.{name}.{key}',product[key],mat,pose,group or name,key))
    return Bundle(tuple(parts),{'construction':product['evidence'],
        'hierarchy':['pen',name],'actual_child_parts':[p.name for p in parts]})


def _nib(d):
    crown=d['crown'];spec=NibFeedSpec(slit=d['nib_slit'],thickness=crown.thickness,feed_gap=crown.feed_gap)
    return _parts('nib',nib_geometry(spec),{'nib':'gold','tip_left':'iridium','tip_right':'iridium'})
def _feed(d):
    crown=d['crown'];channels=d['channels']
    spec=NibFeedSpec(ink_channel=channels.ink_channel,air_channel=channels.air_channel,fins=channels.fins,thickness=crown.thickness,feed_gap=crown.feed_gap)
    return _parts('feed',feed_geometry(spec,d['interfaces']),{'feed':'ebonite'})
def _grip(d):return _parts('grip',grip_geometry(d['interfaces']),{'grip':'pen_lacquer','trim':'gold','face_gasket':'rubber'})
def _barrel(d):return _parts('barrel',barrel_geometry(d['interfaces']),{'barrel':'pen_lacquer','front_band':'gold','rear_band':'gold'})
def _piston(d):
    canonical=piston_geometry(d['interfaces'],PistonState())
    product={**canonical,'evidence':{**canonical['evidence'],'stroke_mm':d['stroke'].stroke,
      'head_station_mm':d['stroke'].head_z,'nut_station_mm':d['stroke'].nut_z,
      'minimum_spindle_tip_clearance_mm':100.-(d['stroke'].head_z+.7),
      'rigid_native_reuse':True}}
    return _parts('piston',product,{'piston_and_nut':'aluminum','seal_front':'rubber','seal_rear':'rubber'},shift=d['stroke'].stroke)
def _guide(d):return _parts('guide',guide_geometry(d['interfaces']),{'guide':'ebonite','bearing':'brass'})
def _spindle(d):return _parts('spindle',spindle_geometry(),{'spindle':'steel','circlip':'steel','thrust':'brass'},motion=d['stroke'].drive_angle)
def _knob(d):return _parts('knob',knob_geometry(),{'knob':'pen_lacquer','cross_pin':'steel','pin_clip':'steel','band':'gold'},motion=d['stroke'].drive_angle)
def _cap(d):return _parts('cap',cap_geometry(d['interfaces']),{'cap':'pen_lacquer','band':'gold','seal':'rubber'},cap=True)
def _clip(d):return _parts('clip',clip_geometry(d['interfaces']),{'clip':'gold','finial':'gold'},cap=True)


def make_example():
    nf=NibFeedSpec();crown=CrownSpec();channels=FeedChannels();interface=PenInterfaces();state=PistonState()
    f={
      'nib':Feature(('nib_slit','crown'),_nib),'feed':Feature(('channels','crown','interfaces'),_feed),
      'grip':Feature(('interfaces',),_grip),'barrel':Feature(('interfaces',),_barrel),
      'piston':Feature(('interfaces','stroke'),_piston),'guide':Feature(('interfaces',),_guide),
      'spindle':Feature(('stroke',),_spindle),'knob':Feature(('stroke',),_knob),
      'cap':Feature(('interfaces',),_cap),'clip':Feature(('interfaces',),_clip)}
    graph=InterfaceGraph({'nib_slit':Interface(.13,lambda x:.08<=x<=.23),
                          'crown':Interface(crown,lambda x:x.admitted()),
                          'channels':Interface(channels,lambda x:x.admitted()),
                          'interfaces':Interface(interface,lambda x:x.admitted()),
                          'stroke':Interface(state,lambda x:x.admitted())},f,max_affected=10,max_edges=16)
    cameras={
      'hero':{'eye':[145,-220,170],'target':[72,-10,8],'lens':65,'frame_fill':.90},
      'nib':{'eye':[3,-24,82],'target':[14,0,10],'lens':78,'fit':False},
      'feed':{'eye':[3,-43,52],'target':[19,0,8],'lens':65,'fit':True,'frame_fill':.88,
              'include_groups':['feed'],'floor':False},
      'drive':{'eye':[115,-46,48],'target':[114,0,8],'lens':75,'fit':False,
               'include_groups':['piston','guide','spindle','knob']},
      'cap_detail':{'eye':[38,-72,49],'target':[66,-24,13],'lens':65,'fit':False},
      'section':{'eye':[91,-154,145],'target':[72,-5,8],'lens':65,'frame_fill':.91},
    }
    scopes={
      'nib':{'path':['pen','writing','formed_nib'],'max_parts':3,'chord_mm':.012},
      'feed':{'path':['pen','writing','capillary_feed'],'max_parts':1,'chord_mm':.014},
      'grip':{'path':['pen','writing','threaded_grip'],'max_parts':3,'chord_mm':.025},
      'barrel':{'path':['pen','ink','reservoir'],'max_parts':3,'chord_mm':.035},
      'piston':{'path':['pen','filling','piston_and_seals'],'max_parts':3,'chord_mm':.018},
      'guide':{'path':['pen','filling','keyed_guide'],'max_parts':2,'chord_mm':.020},
      'spindle':{'path':['pen','filling','lead_screw'],'max_parts':3,'chord_mm':.018},
      'knob':{'path':['pen','filling','retained_drive_knob'],'max_parts':4,'chord_mm':.022},
      'cap':{'path':['pen','closure','cap_and_gland'],'max_parts':3,'chord_mm':.030},
      'clip':{'path':['pen','closure','clamped_spring_clip'],'max_parts':2,'chord_mm':.020},
    }
    edits=[
      {'name':'nib_slit_013_to_018','changes':{'nib_slit':.18},'export':True,
       'verify':lambda g:{'nib_slit_mm':g['nib'].metrics['construction']['slit_mm'],
                          'feed_gap_mm':g['feed'].metrics['construction']['feed_to_nib_crown_gap_mm']}},
      {'name':'collector_24_to_28_fins','changes':{'channels':replace(channels,fins=28)},'export':True,
       'verify':lambda g:{'fin_count':g['feed'].metrics['construction']['fins']}},
      {'name':'piston_stroke_0_to_6p6_mm','kind':'kinematic','changes':{'stroke':PistonState(6.6)},'export':True,
       'verify':lambda g:{'stroke_mm':g['piston'].metrics['construction']['stroke_mm'],
                          'piston_bore_radius_mm':g['piston'].metrics['construction']['bore_radius_mm'],
                          'drive_angle_deg':g['stroke'].drive_angle}},
    ]
    return Example('VELLUM / Piston writing instrument',graph,tuple(f),cameras,edits,
       {'feature_scopes':scopes,'native_geometry':'All product parts constructed by CYBR native feature families',
        'functional_scope':'Formed nib/feed, dual connected feed routes, shared threaded closures, reservoir/piston seals, keyed travelling nut, lead screw, retained knob and clamped cap clip',
        'not_qualified':['Ink wetting/flow and writing performance','nib elasticity','seal pressure/wear','thread torque or ISO fit class','manufacturing process validation'],
        'display_scope':'Native meshes; small features remain geometry, not texture decals',
        'assembly_state':'Uncapped pen with cap alongside; cap thread construction shares closed-state phase',
        'inspection_hook':'examples.pen.make_inspection(section, base=example) creates actual native section variants separately'})


def make_inspection(kind='section',base=None):
    """Return actual half-section products from accepted baseline native shapes."""
    if kind!='section':raise ValueError('Supported native inspection kind is section')
    base=make_example() if base is None else base
    cut_names={'pen.grip.grip','pen.barrel.barrel','pen.cap.cap','pen.guide.guide','pen.knob.knob',
               'pen.piston.piston_and_nut'}
    outputs={}
    for name in base.outputs:
        old=base.graph[name];parts=[];planes={}
        for p in old.parts:
            source=p.solid
            if p.name in cut_names:
                # Explicit 10 µm offset avoids a degenerate coincident seam in
                # the barrel's native cut. Other inspection planes stay at 0.
                plane_y=.01 if p.name=='pen.barrel.barrel' else 0.
                try:source=native_section(source,plane_y=plane_y)
                except Exception as exc:
                    raise ValueError(f'Native inspection cut failed for {p.name} at Y={plane_y} mm') from exc
                planes[p.name]=plane_y
            parts.append(Part(p.name,source,p.material,p.matrix,p.group,p.role,p.display if source is p.solid else None))
        outputs[name]=Bundle(tuple(parts),{'source_feature':name,'cut_planes_y_mm':planes,
                                          'cut_direction':'positive manufacturing Y removed',
                                          'inspection_only':True,'construction':old.metrics['construction']})
    features={k:Feature((),lambda d,b=v:b) for k,v in outputs.items()}
    graph=InterfaceGraph({},features,max_affected=10,max_edges=10)
    cameras={k:v for k,v in base.cameras.items() if k in ('section','drive','nib')}
    cameras['hero']=dict(cameras['section'])
    return Example('VELLUM / Actual native half-section',graph,tuple(outputs),cameras,[],
                   {**base.limits,'inspection_only':True,
                    'inspection_plane_y_mm':{'pen.barrel.barrel':.01,'other_sectioned_parts':0.},
                    'cut_source':'Same baseline native products; no renderer-added product geometry'})
