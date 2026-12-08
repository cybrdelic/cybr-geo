"""PLUVIA: an original native open umbrella, its interfaces and formation law."""
from dataclasses import replace
from .api import Part,Bundle,Example,rotation,translation
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from .features.umbrella_features import (UmbrellaSpec,GoreSpec,GripSpec,SeamSpec,layout,gore_geometry,seam_geometry,
    rib_geometry,stretcher_geometry,rivet_geometry,crown_geometry,runner_geometry,shaft_geometry,
    grip_geometry,tip_geometry,section_native)


def bundle(prefix,product,materials,group,pose=None):
    return Bundle(tuple(Part(prefix+'.'+key,product[key],mat,pose,group,key) for key,mat in materials.items()),
        {'construction':product.get('evidence',{})})


def make_example():
    s=UmbrellaSpec();g=GoreSpec();h=GripSpec();seal=SeamSpec();rz=layout(s)['runner_z']
    features={
      'shaft':Feature(('structure',),lambda d:bundle('shaft',shaft_geometry(d['structure']),{'shaft':'titanium'},'shaft')),
      'crown':Feature(('structure','gore_spec'),lambda d:bundle('crown',crown_geometry(d['structure'],d['gore_spec']),{'crown':'satin_black','finial':'bronze'},'crown')),
      'runner':Feature(('structure',),lambda d:bundle('runner',runner_geometry(d['structure']),{'runner':'satin_black','latch_leaf':'steel','latch_pin':'bronze'},'runner')),
      'handle':Feature(('grip',),lambda d:bundle('handle',grip_geometry(d['grip']),{'grip':'walnut','ferrule':'bronze'},'handle'))}
    for i in range(8):
        a=i*45.;r=rotation((0,0,1),a);rp=rotation((0,0,1),a+22.5)
        features[f'gore.{i}']=Feature(('structure','gore_spec'),lambda d,i=i,rp=rp:bundle(f'gore.{i}',gore_geometry(d['structure'],d['gore_spec']),
            {'gore':'fabric_teal' if i%2==0 else 'fabric_dark'},'canopy',rp))
        features[f'seam.{i}']=Feature(('structure','gore_spec','seal'),lambda d,i=i,rp=rp:bundle(f'seam.{i}',seam_geometry(d['structure'],d['gore_spec'],d['seal']),{'seam':'fabric_dark'},'seams',rp))
        features[f'rib.{i}']=Feature(('structure',),lambda d,i=i,r=r:bundle(f'rib.{i}',rib_geometry(d['structure']),{'rib':'graphite'},'frame',r))
        features[f'link.{i}']=Feature(('structure',),lambda d,i=i,r=r:bundle(f'link.{i}',stretcher_geometry(d['structure']),{'stretcher':'brushed_stainless'},'frame',r))
        features[f'tip.{i}']=Feature(('structure','gore_spec'),lambda d,i=i,r=r:bundle(f'tip.{i}',tip_geometry(d['structure'],d['gore_spec']),{'ferrule':'satin_black','bond':'rubber','button':'bronze'},'tips',r))
        def pins(d,i=i,r=r):
            spec=d['structure'];q=layout(spec);out=[]
            for name,key,width in [('crown','root',7.),('link','rib_link',7.),('runner','runner_link',6.4)]:
                x,y,z=q[key];out.append(Part(f'pin.{i}.{name}',rivet_geometry(width),'bronze',r@translation(x,y,z),'pins','Double-headed installed rivet in actual receiving bores'))
            return Bundle(tuple(out),{'shared_authority':q})
        features[f'pins.{i}']=Feature(('structure',),pins)
    graph=InterfaceGraph({'structure':Interface(s,lambda v:type(v) is UmbrellaSpec and v.admitted()),
        'gore_spec':Interface(g,lambda v:type(v) is GoreSpec and v.admitted()),
        'seal':Interface(seal,lambda v:type(v) is SeamSpec and v.admitted()),
        'grip':Interface(h,lambda v:type(v) is GripSpec and v.admitted())},features,max_affected=60,max_edges=90)
    scopes={k:{'path':['umbrella',k.split('.')[0],k],'max_parts':3 if k.startswith(('pins','tip')) or k=='runner' else 2 if k in ('handle','crown') else 1,
        'chord_mm':.18 if k.startswith('gore') else .07 if k.startswith(('rib','seam','link')) else .035,'angle_radians':.12} for k in features}
    cameras={
      'hero':{'eye':[1250,-1650,1350],'target':[0,0,410],'lens':60,'frame_fill':.93,'exposure':-2.35,'floor':True},
      'underside':{'eye':[1000,-1350,90],'target':[0,0,620],'lens':62,'frame_fill':.95,'exposure':-1.8,'floor':False},
      'mechanism_macro':{'eye':[130,-175,rz+100.],'target':[0,0,rz+10.],'lens':70,'fit':False,'exposure':-1.6,'exclude_groups':['canopy','seams'],'floor':False},
      'crown_detail':{'eye':[150,-200,675],'target':[0,0,724],'lens':75,'fit':False,'exposure':-1.6,'exclude_groups':['canopy','seams'],'floor':False},
      'handle_detail':{'eye':[185,-275,230],'target':[-25,0,65],'lens':70,'fit':False,'exposure':-1.5,'floor':False},
      'tip_detail':{'eye':[650,-180,735],'target':[485,0,604],'lens':75,'fit':False,'exposure':-1.6,'floor':False},
      'section':{'eye':[120,-165,rz+30.],'target':[0,0,rz-15.],'lens':75,'fit':False,'exposure':-1.6,'exclude_groups':['canopy','seams'],'floor':False}}
    edits=[
      {'name':'radial_seal_thickness_0_5_to_0_7_mm','changes':{'seal':SeamSpec(.7)},'export':True,
       'verify':lambda graph:graph['seam.0'].metrics['construction']},
      {'name':'hook_grip_radius_14_to_16_mm','changes':{'grip':GripSpec(16.)},'export':True,
       'verify':lambda graph:graph['handle'].metrics['construction']}]
    return Example('PLUVIA / Eight-gore engineered umbrella',graph,tuple(features),cameras,edits,
       {'feature_scopes':scopes,'functional_scope':'Shared open rib meridian, fixed-length received stretchers, solved runner height, captured shaft latch, real canopy tip and crown receivers, common-thread hook and finial',
        'native_geometry':'Original native solids; no product imports or image generation',
        'assembly_state':'Fully open design state; installed swaged rivets and cured tip bond',
        'not_qualified':['Folding trajectory or cloth dynamics','Spring force or fatigue','Adhesive strength','Wind resistance','Waterproofing','Wood strength or fastener preload'],
        'maximum_requested_geometry_instances':8,'fixed_instance_domain':88,
        'larger_geometry_edit':{'parameter':'gore_spec.fullness','example_mm':[4.,6.],
            'affected_occurrences':42,'delivery':'New full initial delivery required; exceeds32-instance resident geometry packet'}})


INSPECTIONS=('section',)


def make_inspection(kind='section',base=None):
    if kind!='section':raise ValueError('Only the named central shaft section is admitted')
    base=base or make_example();features={}
    for key in base.outputs:
        old=base.graph[key]
        if key in ('shaft','runner'):
            parts=tuple(replace(p,solid=section_native(p.solid)) if p.role in ('shaft','runner') else p for p in old.parts)
            old=Bundle(parts,{**old.metrics,'native_section':'Removed negative Y through actual shaft and runner'})
        features[key]=Feature((),lambda d,b=old:b)
    graph=InterfaceGraph({},features,max_affected=60,max_edges=90)
    return Example(base.title+' / Native latch section',graph,base.outputs,base.cameras,[],base.limits)
