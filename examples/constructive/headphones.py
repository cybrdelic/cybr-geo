"""AURIS: original native compound-shell wired headphones."""
from dataclasses import replace
import numpy as np
from .api import Part,Bundle,Example,translation,rotation
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from .features.headphone_features import CupSpec,CushionSpec,FitSpec,cup_geometry,baffle_geometry,cushion_geometry,driver_geometry,yoke_geometry,headband_geometry
INSPECTIONS=('section',)

def mount(side,swivel=0.):
    m=np.eye(4);m[:3,:3]=np.array([[0,0,side],[side,0,0],[0,1,0]])
    m[:3,3]=[side*79.,0,76.]
    return m@translation(z=10)@rotation((1,0,0),swivel)@translation(z=-10)

def bundle(prefix,data,materials,pose):
    parts=tuple(Part(prefix+'.'+k,data[k],mat,pose,prefix,k,display=data.get('display',{}).get(k)) for k,mat in materials.items())
    return Bundle(parts,{'construction':data['evidence']})

def cup(d,side,prefix):
    p=cup_geometry(d['cup']);m={'shell':'headphone_shell',**{f'shell_screw_{i}':'steel' for i in range(4)}}
    return bundle(prefix+'.cup',p,m,mount(side,d['swivel']))

def baffle(d,side,prefix):
    return bundle(prefix+'.baffle',baffle_geometry(),{'baffle':'satin_black','dust_screen':'acoustic_fabric'},mount(side,d['swivel']))

def cushion(d,side,prefix):
    return bundle(prefix+'.cushion',cushion_geometry(d['cushion']),{'cover':'leather','foam':'graphite','seam':'satin_black'},mount(side,d['swivel']))

def driver(d,side,prefix):
    p=driver_geometry();m={'basket':'titanium','diaphragm':'graphite','dust_cap':'satin_black','pole':'steel','magnet':'graphite',
        'return_plate':'steel','bonding_layer':'rubber','voice_coil':'copper'}
    m.update({f'insulator_{i}':'ceramic' for i in range(2)});m.update({f'input_pin_{i}':'copper' for i in range(2)})
    m.update({f'lead_{i}':'copper' for i in range(2)});m.update({f'driver_screw_{i}':'steel' for i in range(3)})
    return bundle(prefix+'.driver',p,m,mount(side,d['swivel']))

def yoke(side,prefix):
    p=yoke_geometry();m={'yoke':'titanium'}
    m.update({k:'bronze' if 'washer' in k else 'steel' for k in p if k not in ('yoke','evidence')})
    return bundle(prefix+'.yoke',p,m,mount(side))

def band():
    return bundle('headband',headband_geometry(),{'spring':'titanium','cushion':'leather'},np.eye(4))

def make_example():
    features={'headband':Feature((),lambda d:band())}
    for side,prefix in ((1,'right'),(-1,'left')):
        features[prefix+'.cup']=Feature(('cup','swivel'),lambda d,s=side,p=prefix:cup(d,s,p))
        features[prefix+'.baffle']=Feature(('swivel',),lambda d,s=side,p=prefix:baffle(d,s,p))
        features[prefix+'.cushion']=Feature(('cushion','swivel'),lambda d,s=side,p=prefix:cushion(d,s,p))
        features[prefix+'.driver']=Feature(('swivel',),lambda d,s=side,p=prefix:driver(d,s,p))
        features[prefix+'.yoke']=Feature((),lambda d,s=side,p=prefix:yoke(s,p))
    graph=InterfaceGraph({'cup':Interface(CupSpec(),lambda v:type(v) is CupSpec and v.admitted()),
        'cushion':Interface(CushionSpec(),lambda v:type(v) is CushionSpec and v.admitted()),
        'swivel':Interface(0.,lambda v:type(v) in (float,int) and -6<=v<=6)},features,max_affected=10,max_edges=20)
    scopes={}
    counts={'cup':5,'baffle':2,'cushion':3,'driver':17,'yoke':13,'headband':2}
    for key in features:
        family=key.split('.')[-1]
        scopes[key]={'path':['headphones',*key.split('.')],'max_parts':counts[family],
            'chord_mm':.025 if family in ('driver','yoke') else .055,'angle_radians':.12}
    cameras={
      'hero':{'eye':[350,-500,275],'target':[0,0,140],'lens':65,'frame_fill':.95,'floor_z_mm':25.0,'exposure':-2.1},
      'rear':{'eye':[-380,400,280],'target':[0,0,140],'lens':65,'frame_fill':.95,'floor_z_mm':25.0,'exposure':-2.0},
      'driver_detail':{'eye':[-95,-170,155],'target':[88,0,78],'lens':75,'frame_fill':.92,
         'include_groups':['right.driver'],'floor':False,'exposure':-1.8},
      'hinge_detail':{'eye':[175,-145,200],'target':[89,0,151],'lens':82,'fit':False,'floor':False,'exposure':-1.8},
      'section':{'eye':[320,-440,250],'target':[0,0,139],'lens':65,'frame_fill':.95,'floor':False,'exposure':-1.8}}
    edits=[
      {'name':'vent_rows_5_to_7','changes':{'cup':CupSpec(2.2,7)},'export':True,
       'verify':lambda g:g['right.cup'].metrics['construction']},
      {'name':'cushion_depth_24_to_27','changes':{'cushion':CushionSpec(27.)},'export':True,
       'verify':lambda g:g['right.cushion'].metrics['construction']},
      {'name':'cup_swivel_0_to_6','kind':'kinematic','changes':{'swivel':6.},'export':True,
       'verify':lambda g:{'swivel_degrees':g['swivel'],'native_definitions_reused':True}}]
    return Example('AURIS / Native compound-shell wired headphones',graph,tuple(features),cameras,edits,
      {'feature_scopes':scopes,'native_geometry':'Original native shell lofts, cushion skins, receivers, diaphragm corrugations, true threads and copper coil',
       'functional_scope':'Received driver baffles, captured cushions, retained cup pivots, band clevis clamps and passive dual-input terminals',
       'external_boundary':'Two electrical input pins per earcup; amplifier and detachable harness are outside the model',
       'not_qualified':['acoustic frequency response','magnetic field','coil impedance and power','foam comfort','skin deformation','strength or fatigue'],
       'motion_interval_deg':[-6.,6.],'display_scope':'Native BRep face tessellation plus same-OCCT-curve sampled display for complete native copper sweeps',
       'assembly_state':'Installed flexible cushions and screen; spring-band clevis clamps tightened at baseline height',
       'maximum_requested_geometry_update_instances':10})

def make_inspection(kind='section',base=None):
    if kind!='section':raise ValueError('Only native right-cup section defined')
    from cybrgeo.solid import Solid,_cq
    base=base or make_example();cq=_cq()
    # Remove forward globalY half of selected right-cup members by localX cut.
    cutter=cq.Solid.makeBox(300.031,600,600,(-300,-300,-100))
    cut_driver={'basket','diaphragm','dust_cap','pole','magnet','return_plate','bonding_layer'}
    features={}
    for key in base.outputs:
        b=base.graph[key];parts=[]
        for p in b.parts:
            local=p.name.rsplit('.',1)[-1]
            cut=(key=='right.cup' and local=='shell') or key in ('right.baffle','right.cushion') or (key=='right.driver' and local in cut_driver)
            if cut:p=replace(p,solid=Solid(p.solid.shape.cut(cutter)),display=None)
            parts.append(p)
        features[key]=Feature((),lambda d,b=Bundle(tuple(parts),{**b.metrics,'native_section':True}):b)
    graph=InterfaceGraph({},features,max_affected=12,max_edges=20)
    cameras={'section':base.cameras['section'],
        'driver_section':{'eye':[150,-110,125],'target':[88,0,78],'lens':75,'fit':False,'floor':False,'exposure':-1.5}}
    return Example(base.title+' / Native section',graph,base.outputs,cameras,[],
       {**base.limits,'inspection':'Actual right-cup shell, baffle, cushion, basket, diaphragm, cap, magnet, pole and return-plate members cut at localX0.031mm; full coil, leads, yokes and left cup retained for context'})
