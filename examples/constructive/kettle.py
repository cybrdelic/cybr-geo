"""CALDER: original native formed-metal pour-over kettle, across detail scales."""
from dataclasses import replace
from .api import Part,Bundle,Example,translation
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from .features.kettle_features import (VesselEnvelope,OutletSpec,HandleSpec,LidPose,
    vessel_geometry,outlet_geometry,handle_geometry,lid_geometry,native_section)

INSPECTIONS=('section',)


def _bundle(name,product,mats,pose=None):
    parts=tuple(Part('kettle.'+name+'.'+k,product[k],mat,pose,name,k) for k,mat in mats.items())
    return Bundle(parts,{'construction':product['evidence'],'hierarchy':['kettle',name],
                        'actual_child_parts':[p.name for p in parts]})


def _vessel(d):
    return _bundle('vessel',vessel_geometry(d['envelope'],d['wall'],d['outlet_spec'],d['handle_interface']),
        {'vessel':'brushed_stainless','base':'steel','base_interlayer':'copper','base_closure':'steel'})


def _outlet(d):
    return _bundle('outlet',outlet_geometry(d['envelope'],d['outlet_spec']),
        {'spout':'brushed_stainless','collar':'bronze','screen':'steel'})


def _handle(d):
    product=handle_geometry(d['envelope'],d['handle_interface']);mats={'grip':'walnut'}
    for prefix in ('upper','lower'):
        for suffix,mat in (('bolt','satin_black'),('nut','satin_black'),('bushing','bronze'),
            ('spacer_front','ceramic'),('spacer_rear','ceramic'),('washer_front','bronze'),('washer_rear','bronze')):
            mats[prefix+'_'+suffix]=mat
    return _bundle('handle',product,mats)


def _lid(d):
    native=lid_geometry(d['envelope'])
    native={**native,'evidence':{**native['evidence'],'lift_mm':d['lid_pose'].lift,'native_definition_reuse':True}}
    return _bundle('lid',native,{'lid':'brushed_stainless','knob':'walnut','knob_foot':'bronze',
        'knob_insert':'brass','knob_screw':'satin_black','knob_washer':'steel'},translation(z=d['lid_pose'].lift))


def make_example():
    e=VesselEnvelope();o=OutletSpec();h=HandleSpec()
    features={
        'vessel':Feature(('envelope','wall','outlet_spec','handle_interface'),_vessel),
        'outlet':Feature(('envelope','outlet_spec'),_outlet),
        'handle':Feature(('envelope','handle_interface'),_handle),
        'lid':Feature(('envelope','lid_pose'),_lid)}
    graph=InterfaceGraph({'envelope':Interface(e,lambda x:type(x) is VesselEnvelope and x.admitted()),
        'wall':Interface(.9,lambda x:type(x) in (int,float) and .75<=x<=1.2),
        'outlet_spec':Interface(o,lambda x:type(x) is OutletSpec and x.admitted()),
        'handle_interface':Interface(h,lambda x:type(x) is HandleSpec and x.admitted()),
        'lid_pose':Interface(LidPose(),lambda x:type(x) is LidPose and x.admitted())},
        features,max_affected=4,max_edges=10)
    cameras={
        'hero':{'eye':[270,-410,240],'target':[12,0,72],'lens':65,'frame_fill':.90},
        'underside':{'eye':[220,-360,-190],'target':[0,0,66],'lens':65,'frame_fill':.88,'floor':False,'exposure':-1.5},
        'outlet_detail':{'eye':[300,-200,170],'target':[135,0,93],'lens':68,'fit':False,'floor':False},
        'lid_handle_detail':{'eye':[-220,-255,224],'target':[-61,0,109],'lens':70,'fit':False,'floor':False},
        'section':{'eye':[230,-440,235],'target':[12,0,70],'lens':65,'frame_fill':.90,'floor':False}}
    scopes={
        'vessel':{'path':['kettle','formed_vessel','welded_shell_and_base'],'max_parts':4,'chord_mm':.08,'angle_radians':.12},
        'outlet':{'path':['kettle','pouring','hollow_gooseneck_and_screen'],'max_parts':3,'chord_mm':.045,'angle_radians':.10},
        'handle':{'path':['kettle','handling','clamped_bushed_grip'],'max_parts':15,'chord_mm':.035,'angle_radians':.12},
        'lid':{'path':['kettle','closure','vented_gravity_lid_and_knob'],'max_parts':6,'chord_mm':.045,'angle_radians':.12}}
    edits=[
        {'name':'vessel_wall_090_to_110','changes':{'wall':1.1},'export':True,
         'verify':lambda g:{'radial_wall_mm':g['vessel'].metrics['construction']['wall_mm'],
             'shared_mouth_clear_radius_mm':g['vessel'].metrics['construction']['mouth_clear_radius_mm']}},
        {'name':'outlet_bore_820_to_880','changes':{'outlet_spec':replace(o,inlet_bore=8.8)},'export':True,
         'verify':lambda g:{'inlet_bore_radius_mm':g['outlet'].metrics['construction']['inlet_bore_radius_mm'],
             'body_receiver_radius_mm':g['vessel'].metrics['construction']['inlet_outer_radius_mm'],
             'screen_holes':g['outlet'].metrics['construction']['screen_holes']}},
        {'name':'lift_lid_0_to_28','kind':'kinematic','changes':{'lid_pose':LidPose(28.)},'export':True,
         'verify':lambda g:{'lift_mm':g['lid'].metrics['construction']['lift_mm'],
             'native_definition_reuse':g['lid'].metrics['construction']['native_definition_reuse']}}]
    return Example('CALDER / Formed gooseneck kettle',graph,tuple(features),cameras,edits,
        {'feature_scopes':scopes,'native_geometry':'Original CYBR native formed vessel, paired hollow lofts, receiving cuts, screen hole wires, true threads and bent grip',
         'functional_scope':'Open vessel, fused handle clevises, shared full-penetration inlet/collar/tube, captured perforated screen, seated vented lid, clamped knob and bushed through-fastened grip',
         'external_boundary':'Unpressurized vessel receiving externally supplied water; no heater, power base, stove interface or quantified flow/thermal behavior',
         'not_qualified':['Pressure/thermal safety','weld quality','pouring dynamics and flow','formed-sheet strain or manufacture','wood/insert strength','fastener torque or ISO fit','base bonding'],
         'display_scope':'Requested native face tessellation; all product geometry derives from completed CYBR native solids',
         'assembly_state':'Gravity lid seated, two grip fasteners engaged, screen captured at tube inlet',
         'fixed_instance_domain':28,'maximum_geometry_parts_in_requested_edit':7,
         'inspection_hook':'make_inspection cuts actual baseline members at Y=0.035 mm; small offset avoids degenerate midplane seams'})


def make_inspection(kind='section',base=None):
    if kind!='section':raise ValueError('Supported native kettle inspection is section')
    base=make_example() if base is None else base
    # Open the vessel and the same spout to expose actual shell thickness and
    # continuous void; retain screen and functional hardware for comparison.
    cut={'kettle.vessel.vessel','kettle.vessel.base','kettle.vessel.base_interlayer','kettle.vessel.base_closure',
        'kettle.outlet.spout','kettle.outlet.collar',
        'kettle.lid.lid','kettle.lid.knob','kettle.lid.knob_foot','kettle.lid.knob_insert'}
    output={}
    for key in base.outputs:
        old=base.graph[key];parts=[]
        for p in old.parts:
            source=native_section(p.solid,.035) if p.name in cut else p.solid
            parts.append(Part(p.name,source,p.material,p.matrix,p.group,p.role,None if source is not p.solid else p.display))
        output[key]=Bundle(tuple(parts),{'construction':old.metrics['construction'],'inspection_only':True,
            'source_feature':key,'cut_plane_y_mm':.035,'removed_half':'negative Y'})
    graph=InterfaceGraph({}, {k:Feature((),lambda d,b=v:b) for k,v in output.items()},max_affected=4,max_edges=4)
    cameras={'hero':base.cameras['section'],'section':base.cameras['section'],
             'outlet_detail':base.cameras['outlet_detail'],'lid_handle_detail':base.cameras['lid_handle_detail'],
             'knob_section':{'eye':[58,-82,180],'target':[0,0,138],'lens':75,'fit':False,'exposure':-1.5,'floor':False}}
    return Example('CALDER / Actual native vessel and outlet section',graph,tuple(output),cameras,[],
        {**base.limits,'inspection_only':True,'inspection_plane_y_mm':.035,
            'cut_source':'The same native source solids; no substitute geometry or renderer clip approximation'})
