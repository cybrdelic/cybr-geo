"""CANTOR88: an original large native concert-grand geometry study."""
from dataclasses import replace
from math import atan2,degrees
import numpy as np
from .api import Example
from cybrgeo.presentation import Part,Bundle,translation,rotation
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from .features import piano_features as f


MATERIALS={
 'piano_black':{'color':[.009,.012,.015],'roughness':.19,'metallic':0.,'coat':.5,'coat_roughness':.15},
 'ivory':{'color':[.82,.78,.66],'roughness':.28,'metallic':0.,'coat':.10},
 'felt_red':{'color':[.29,.015,.025],'roughness':.84,'metallic':0.,'sheen':.24,'microtexture':{'period_um':130.,'height_um':6.,'roughness_variation':.08}},
 'felt_cream':{'color':[.62,.56,.41],'roughness':.84,'metallic':0.,'sheen':.3,'microtexture':{'period_um':110.,'height_um':5.,'roughness_variation':.07}},
 'spruce':{'color':[.42,.25,.095],'roughness':.42,'metallic':0.,'coat':.04,'finish':'wood','grain_scale':[15.,.3,12.],'grain_dark':[.24,.105,.025]},
 'maple':{'color':[.39,.22,.09],'roughness':.42,'metallic':0.,'finish':'wood','grain_scale':[13.,.5,10.],'grain_dark':[.19,.075,.018]},
 'cast_gold':{'color':[.47,.29,.10],'roughness':.43,'metallic':.25,'microtexture':{'period_um':160.,'height_um':1.4,'roughness_variation':.045}},
 'polished_brass':{'color':[.66,.43,.16],'roughness':.21,'metallic':1.},
}


def P(name,solid,mat,group,role='',pose=None):return Part(name,solid,mat,pose,group,role)


def body_bundle():
    g=f.case_geometry();parts=[]
    for name in ('rim','liner','bed','keyslip','cheek_left','cheek_right','soundboard'):
        mat='spruce' if name=='soundboard' else'maple' if name in ('liner','bed') else'piano_black'
        parts.append(P('case.'+name,g[name],mat,'case' if name!='soundboard' else'soundboard','Shared continuous case outline and actual keyboard passage'))
    parts.append(P('case.fallboard',f.fallboard(),'piano_black','case','Native curved fallboard beginning2mm behind the actual key caps'))
    for i,rib in enumerate(g['ribs']):parts.append(P('soundboard.rib.'+str(i),rib,'spruce','soundboard','Rib clipped to the actual soundboard boundary'))
    return Bundle(tuple(parts),{'case_authority':'One spline outline drives rim, lining, soundboard, ribs and lid','opening':'Actual keyboard insertion passage'})


def lid_bundle():
    a,b=f.lid_geometry();pose=f.lid_pose(38.)
    return Bundle((P('lid.main',a,'piano_black','lid','Chamfered22mm lid on shared bass-side hinge axis',pose),
                   P('lid.underside_panel',b,'piano_black','lid','Native raised panel',pose)),{'open_angle_degrees':38.})


def legs_bundle(index):
    x,y=[(-625,-240),(625,-240),(-290,1680)][index];leg,ferrule=f.leg_geometry();fork,wheel,axle=f.caster_geometry()
    pose=translation(x,y,13)
    return Bundle((P(f'leg.{index}.wood',leg,'piano_black','legs','Tapered lofted leg with received caster stem',pose),
        P(f'leg.{index}.ferrule',ferrule,'polished_brass','legs','Received lower collar',pose),
        P(f'leg.{index}.fork',fork,'polished_brass','legs','Native open caster fork',pose),
        P(f'leg.{index}.wheel',wheel,'rubber','legs','Bored rounded wheel',pose),
        P(f'leg.{index}.axle',axle,'steel','legs','Received caster axle',pose@f.axis_pose((-36,0,12),(1,0,0))),
        P(f'leg.{index}.stem',f.caster_stem(),'steel','legs','Stem received by the leg bore and actual lift-retention cross-pin',pose),
        P(f'leg.{index}.thrust_sleeve',f.caster_thrust(),'polished_brass','legs','Actual thrust sleeve between the shared fork and leg seat planes',pose),
        P(f'leg.{index}.retention_pin',f.retained_cross_pin(f.CASTER.ferrule_width,f.CASTER.retention_radius,3.),'steel','legs','Retained cross-pin through matching ferrule, leg and stem bores',pose@translation(0,0,f.CASTER.retention_z))),
        {'caster_authority':'Shared wheel envelope, fork roof, thrust seats and received cross-pin axis'})


def key_bundle(index,primary=False):
    q=f.key_layout()[index];body,cap,weights=f.key_geometry(index);prefix=f'key.{index:02d}'
    parts=[P(prefix+'.lever',body,'maple','keyboard','Dogleg lever with actual balance/front bores and weight pockets'),
           P(prefix+'.top',cap,'piano_black' if q['black'] else'ivory','keyboard','Correct musical keyboard topology')]
    if primary:return Bundle(tuple(parts))
    for name,x,y in [('balance',q['balance_x'],200),('front',q['front_x'],q['front_pin_y'])]:
        parts.append(P(prefix+'.'+name+'_pin',f.pin(1.5,40),'steel','keyframe','Pin received by the rail and key bores',translation(x,y,689)))
        parts.append(P(prefix+'.'+name+'_punching',f.annulus(5.2,1.6,2.),'felt_red','keyframe','Actual bored felt punching',translation(x,y,702)))
    for j,(x,y,z,width) in enumerate(weights):parts.append(P(prefix+'.balance_weight.'+str(j),f.pin(3.5,width),'steel','keyboard','Lead-free steel weight in the actual bored key',f.axis_pose((x-width/2,y,z),(1,0,0))))
    parts.append(P(prefix+'.capstan',f.capstan(),'polished_brass','action','Actual threaded adjustment and matching key receiving thread',translation(q['action_x'],419,721)))
    return Bundle(tuple(parts),{'midi':q['midi'],'black':q['black'],'key_authority':q,'capstan_top_mm':735.})


def action_bundle(index):
    q=f.key_layout()[index];x=q['action_x'];pose=translation(x,0,0);common=f.action_common();parts=[]
    mats={'wippen':'maple','wippen_flange':'maple','jack':'maple','repetition':'maple','hammer_flange':'maple','hammer_shank':'maple','knuckle_core':'maple','knuckle_cover':'felt_cream','backcheck_wire':'steel','backcheck_block':'maple','backcheck_felt':'felt_red','heel_felt':'felt_cream','spring':'steel'}
    for name,s in common.items():parts.append(P(f'action.{index:02d}.'+name,s,mats[name],'action',name.replace('_',' '),pose))
    for name,y,z,width in [('wippen',550,760,10.),('jack',490,756,11.2),('repetition',493,768,11.2),('hammer',585,800,10.)]:
        parts.append(P(f'action.{index:02d}.{name}.center_pin',f.retained_cross_pin(width),'steel','action','Double-headed installed pin through actual wood bores',translation(x,y,z)))
    return Bundle(tuple(parts),{'authority':'Shared pin centers and lower key capstan seat','state':'Authored regulated-at-rest action; no escapement trajectory claimed'})


def hammer_bundle(index,spec):
    x=f.key_layout()[index]['action_x'];a,b=f.hammer_geometry(index,spec.felt)
    return Bundle((P(f'hammer.{index:02d}.core',a,'maple','hammers','Bored graded native hammer core',translation(x,0,0)),
                   P(f'hammer.{index:02d}.felt',b,'felt_cream','hammers','Formed graded felt around matching native core',translation(x,0,0))),
                  {'felt_mm':spec.felt,'rest_string_plane_mm':867.,'largest_hammer_top_mm':850.4,'minimum_nominal_rest_gap_mm':15.95})


def frame_bundle():
    parts=[P('plate.casting',f.case_frame(),'cast_gold','plate','Native open string-frame casting'),
           P('plate.pinblock',f.string_blocks(),'maple','plate','Actual receiving pinblock bores')]
    for name,s in f.keyframe_geometry().items():parts.append(P('rail.'+name,s,'maple','keyframe','Received guide and action rail'))
    return Bundle(tuple(parts))


def support_bundle():
    parts=[]
    for i,s in enumerate(f.brace_shapes()):parts.append(P(f'belly.brace.{i}',f.native(s),'maple','undercarriage','Native brace received by the inner rim; rear brace receives the leg tenon'))
    for i,s in enumerate(f.action_supports()):parts.append(P(f'action.endplate.{i}',s,'aluminum','action_frame','Continuous action endplate with actual receiving rail pockets and keybed seat'))
    for i,(x,y) in enumerate([(-625,-240),(625,-240),(-290,1680)]):parts.append(P(f'leg.{i}.tenon_bond',f.tenon_bond(),'ebonite','legs','Installed cured mortise-bond layer; load strength unqualified',translation(x,y,13)))
    return Bundle(tuple(parts),{'key_rail_seats':'Actual bed pockets share the constructed rails','rear_leg_support':'Tenon in transverse belly brace, not a floating leg'})


def hinge_bundle():
    a,b,pin=f.hinge_pair();parts=[]
    for i,y in enumerate(f.HINGE_STATIONS):
        fixed=translation(-760,y,900)@rotation((0,1,0),-90)
        moving=f.lid_pose(38.)@translation(-760,y,0)
        parts.extend((P(f'hinge.{i}.rim_leaf',a,'polished_brass','lid_hardware','Complementary received fixed hinge leaf',fixed),
                      P(f'hinge.{i}.lid_leaf',b,'polished_brass','lid_hardware','Complementary received moving hinge leaf',moving),
                      P(f'hinge.{i}.pin',pin,'steel','lid_hardware','Double-headed hinge pin in actual knuckle bores',translation(-760,y,900))))
        for j,dy in enumerate((-30.,30.)):
            parts.append(P(f'hinge.{i}.rim_screw.{j}',f.screw(1.5,6.,3.),'polished_brass','lid_hardware','Actual native thread in matching rim receiving thread',fixed@translation(-17,dy,-8)))
            parts.append(P(f'hinge.{i}.lid_screw.{j}',f.screw(1.5,6.,3.),'polished_brass','lid_hardware','Actual native thread in matching lid receiving thread',moving@translation(17,dy,1)@rotation((1,0,0),180)))
    return Bundle(tuple(parts),{'authority':'Shared bass-sideY axis, complementary knuckles, native wood mortises and common threaded fasteners'})


def prop_bundle():
    prop,lower,upper,base,top=f.lid_support();parts=[
      P('lid.prop',prop,'maple','lid_hardware','Elliptical12.8mm-thick prop with received eye bores'),
      P('lid.prop_lower_fork',lower,'polished_brass','lid_hardware','Fork throat derived from the actual prop width'),
      P('lid.prop_upper_fork',upper,'polished_brass','lid_hardware','Received upper fork on the lid underside',f.lid_pose(38.))]
    for name,p in [('lower',base),('upper',top)]:parts.append(P('lid.prop_pin.'+name,f.retained_cross_pin(29.,3.,5.),'steel','lid_hardware','Head-retained fork pin',translation(*p)@rotation((0,0,1),90)))
    for i,x in enumerate((-10.,10.)):
        parts.append(P(f'lid.prop_lower_mount.{i}',f.screw(1.5,20.,3.),'steel','lid_hardware','Actual through-fork threaded mounting into cast support',translation(base[0]+x,base[1],845)))
        parts.append(P(f'lid.prop_upper_mount.{i}',f.screw(1.5,10.,3.),'steel','lid_hardware','Actual through-fork threaded mounting into lid stock',f.lid_pose(38.)@translation(540+x,500,1)@rotation((1,0,0),180)))
    return Bundle(tuple(parts),{'prop_width_mm':12.8,'eye_width_mm':13.,'fork_throat_mm':13.5,'shared_lid_angle_degrees':38.})


def bridge_bundle():
    a,b,_=f.bridge_full()
    return Bundle((P('bridge.base',a,'maple','bridge','Continuous native bridge seated on actual soundboard'),
                   P('bridge.cap',b,'ebonite','bridge','Native string grooves and received bridge-pin bores')),
                  {'bridge_contact':'Each string centerline drives its own real bridge groove','support_plane_mm':819.})


def bridge_pin_bundle(index):
    _,_,rows=f.bridge_full();parts=[]
    for i,j,side,p in rows:
        if i==index:parts.append(P(f'bridge.pin.{i:02d}.{j}.{side}',f.pin(f.STRING_BANK.bridge_pin_radius,15.),'steel','bridge_pins','Native bridge pin in matching wood and cap receiving bore',translation(*p)))
    return Bundle(tuple(parts))


def string_bundle(index):
    q=f.string_layout()[index];solid,start,end=f.speaking_string(index);parts=[]
    a=np.array(q['start']);b=np.array(q['end']);v=b-a;v/=np.linalg.norm(v);radial=np.array([v[1],-v[0],0.])
    theta=degrees(atan2(radial[1],radial[0]))
    for j in range(q['count']):
        offset=f.string_offset(q,j);shift=translation(*offset)
        prefix=f'string.{index:02d}.{j}'
        parts.extend((P(prefix+'.wire',solid,'steel','strings','One continuous native string with tuning wrap, received tail and hitch loop',shift),
          P(prefix+'.tuning_pin',f.tuning_pin(q['radius']),'steel','tuning','Received pin with common transverse tail and curved exit-relief authority',shift@translation(*start)@rotation((0,0,1),theta)),
          P(prefix+'.hitch_pin',f.hitch_pin(q['radius']),'steel','hitches','Headed pin with actual received C1 return tail',shift@translation(*end)@rotation((0,0,1),theta))))
    return Bundle(tuple(parts),{'speaking_geometry':q,'unison_reuse':q['count'],'unison_pitch_mm':f.STRING_BANK.unison_pitch,'upstream_unison_stagger_mm':f.STRING_BANK.axial_stagger})


def damper_bundle(index):
    head,felt,wire,weight,pose,stem=f.damper_geometry(index)
    return Bundle((P(f'damper.{index:02d}.head',head,'piano_black','dampers','Received course-specific damper head',pose),
      P(f'damper.{index:02d}.felt',felt,'felt_cream','dampers','Native string-derived grooves in continuous damper felt',pose),
      P(f'damper.{index:02d}.wire',wire,'steel','dampers','Received damper wire located between actual string lanes',pose),
      P(f'damper.{index:02d}.guide',f.annulus(2.2,.85,7),'felt_red','dampers','Guide in actual soundboard counterbore',translation(stem[0],stem[1],806)),
      P(f'damper.{index:02d}.weight',weight,'steel','dampers','Blind-bored lower damper weight',pose)),
      {'index':index,'contact_authority':'Actual course count, wire radius, direction and centerlines drive the pad grooves'})


def pedal_bundle():
    housing,pedal,rod,crank,carrier=f.pedal_control_geometry();parts=[P('lyre.housing',housing,'piano_black','pedals','Rounded housing with received control slots and common axle')]
    parts.append(P('lyre.axle',f.retained_cross_pin(290.,3.,6.),'steel','pedals','Installed head-retained axle through actual pedal and housing bores',translation(0,-105,120)))
    for i,x in enumerate((-115.,115.)):
        parts.append(P(f'lyre.post.{i}',f.rod_between((x,-130,145),(x,-130,675),15.),'piano_black','pedals','Lyre support with common housing/bed seat planes'))
    for i,x in enumerate((-70.,0.,70.)):
        parts.extend((P(f'pedal.{i}.lever',pedal,'polished_brass','pedals','One native pedal casting with hinge and received rod fork',translation(x,-240,106)),
                      P(f'pedal.{i}.rod',rod,'polished_brass','pedals','One connected pull rod with received eyes',translation(x,0,0)),
                      P(f'pedal.{i}.crank',crank,'polished_brass','pedals','Received control crank; explicit mechanical output boundary',translation(x,0,0)),
                      P(f'pedal.{i}.carrier',carrier,'steel','pedals','Actual received crank carrier attached below keybed',translation(x,0,0))))
        for name,y,z,w in [('lower',-35,122,17.),('upper',-35,636,18.),('pivot',-35,659,22.)]:
            parts.append(P(f'pedal.{i}.pin.{name}',f.retained_cross_pin(w,2.,3.5),'steel','pedals','Retained pin through the actual counterpart bores',translation(x,y,z)))
        for j,dy in enumerate((-10.,10.)):
            parts.append(P(f'pedal.{i}.mount.{j}',f.screw(1.5,20.,3.),'steel','pedals','Native threaded attachment into actual keybed receiver',translation(x,-35+dy,685)@rotation((1,0,0),180)))
    return Bundle(tuple(parts),{'boundary':'Three installed pedal controls and received under-keybed crank outputs. Complete trapwork from these outputs to the damper/sostenuto/shift systems is outside this authored family.'})


def make_example(primary_only=False):
    inputs={'design':Interface(f.PianoSpec())};features={};scopes={}
    def add(name,deps,builder,max_parts,chord=.2,group=None):
        features[name]=Feature(tuple(deps),builder);scopes[name]={'path':['piano',group or name.split('.')[0],name],'max_parts':max_parts,'chord_mm':chord,'angle_radians':.15}
    add('case',('design',),lambda d:body_bundle(),20,.25)
    add('lid',('design',),lambda d:lid_bundle(),2,.25)
    add('frame',('design',),lambda d:frame_bundle(),12,.15)
    add('supports',('design',),lambda d:support_bundle(),8,.16)
    add('lid.hinges',('design',),lambda d:hinge_bundle(),24,.08)
    add('lid.prop',('design',),lambda d:prop_bundle(),9,.10)
    add('pedals',('design',),lambda d:pedal_bundle(),32,.10)
    if not primary_only:add('bridge',('design',),lambda d:bridge_bundle(),2,.10)
    for i in range(3):add('leg.'+str(i),('design',),lambda d,i=i:legs_bundle(i),8,.12)
    for i in range(88):
        add(f'key.{i:02d}',('design',),lambda d,i=i:key_bundle(i,primary_only),10,.10)
        if primary_only:continue
        add(f'action.{i:02d}',('design',),lambda d,i=i:action_bundle(i),20,.06)
        inputs[f'felt.{i:02d}']=Interface(f.HammerSpec())
        add(f'hammer.{i:02d}',(f'felt.{i:02d}',),lambda d,i=i:hammer_bundle(i,d[f'felt.{i:02d}']),2,.07)
        add(f'string.{i:02d}',('design',),lambda d,i=i:string_bundle(i),9,.10)
        add(f'bridge_pins.{i:02d}',('design',),lambda d,i=i:bridge_pin_bundle(i),6,.09)
        if i<68:add(f'damper.{i:02d}',('design',),lambda d,i=i:damper_bundle(i),6,.07)
    graph=InterfaceGraph(inputs,features,max_affected=400,max_edges=500)
    undercarriage_names=[part.name for scope in ('case','supports','pedals','leg.0','leg.1','leg.2')
                        for part in graph[scope].parts
                        if part.group in ('legs','pedals','undercarriage','action_frame') or part.name=='case.bed']
    cameras={
      'hero':{'eye':[3100,-3900,2550],'target':[0,620,870],'lens':53,'frame_fill':.91,'exposure':-2.1,'floor':True,'floor_z_mm':0},
      'interior':{'eye':[2050,-550,2800],'target':[-30,1100,845],'lens':55,'frame_fill':.94,'exposure':-1.7,'include_groups':['soundboard','plate','strings','tuning','hitches','bridge','bridge_pins','dampers'],'floor':False},
      'keyboard':{'eye':[1100,-1650,1250],'target':[0,-170,740],'lens':70,'fit':False,'exposure':-1.7,'floor':False},
      'action_macro':{'eye':[100,-40,1090],'target':[0,488,786],'lens':70,'fit':False,'exposure':-1.5,'exclude_groups':['lid','case','plate','strings','tuning','hitches','dampers'],'floor':False},
      'string_anchors':{'eye':[90,175,1160],'target':[0,400,867],'lens':70,'fit':False,'exposure':-1.5,'exclude_groups':['lid'],'floor':False},
      'undercarriage':{'eye':[1600,-1950,240],'target':[0,510,410],'lens':58,'frame_fill':.94,'exposure':-1.4,'include':undercarriage_names,'floor':False},
      'section':{'eye':[180,300,850],'target':[0,495,790],'lens':70,'fit':False,'exposure':-1.4,'exclude_groups':['lid','case','plate','strings','tuning','hitches','dampers'],'floor':False},
    }
    edits=[] if primary_only else[{'name':'middle_hammer_felt_2_2_to_2_6_mm','changes':{'felt.43':f.HammerSpec(2.6)},'export':True,'verify':lambda g:g['hammer.43'].metrics}]
    return Example('CANTOR88 / Original native concert grand piano',graph,tuple(features),cameras,edits,
      {'feature_scopes':scopes,'native_geometry':'Original native CYBR solids and explicit received interfaces; no imported product model',
       'functional_scope':'Authored at-rest key/action/string/bridge/case relationships','assembly_state':'Open-lid regulated-at-rest geometry study',
       'presentation_views':{'hero':'Complete installed geometry','interior':'Explicitly isolated string, plate, bridge, damper and soundboard subassembly','undercarriage':'Explicitly isolated native keybed, supporting braces/endplates, legs/casters and pedal-control subassembly','surface_microfinish':'Appearance-only paint/felt finish; no product geometry or additional components'},
       'not_qualified':['Tensile acoustic tuning','Bass-string winding','Full repetition/escapement trajectory','Loaded string/frame deformation','Pedal trapwork beyond the received under-keybed crank outputs','Manufacturing qualification'],
       'maximum_requested_geometry_instances':2,'primary_form_pilot':primary_only},materials=MATERIALS)


def make_primary_example():return make_example(primary_only=True)


INSPECTIONS=('section',)


def make_inspection(kind='section',base=None):
    if kind!='section':raise ValueError('Only the middle-key action section is authored')
    base=base or make_example();features={};scopes={}
    # Expose the central five real native action modules. This is a requested
    # inspection subset; baseline retains every native component unchanged.
    selected=[k for k in base.outputs if any(k==f'{group}.{i:02d}' for group in ('key','action','hammer') for i in range(41,46))]
    for key in selected:
        old=base.graph[key]
        if key in ('action.43','hammer.43'):
            cut_parts=[]
            for part in old.parts:
                if part.name.rsplit('.',1)[-1] in ('wippen','jack','repetition','hammer_shank','hammer_flange','wippen_flange','knuckle_core','knuckle_cover','core','felt'):
                    cut=f.section_shape(part.solid,0.)
                    if cut is not None:cut_parts.append(replace(part,solid=cut))
                else:cut_parts.append(part)
            old=Bundle(tuple(cut_parts),{**old.metrics,'native_section':'Central action and hammer members cut at their common localX=0 plane'})
        features[key]=Feature((),lambda d,b=old:b);scopes[key]=base.limits['feature_scopes'][key]
    graph=InterfaceGraph({},features,max_affected=20,max_edges=20)
    limits={**base.limits,'feature_scopes':scopes,'inspection_scope':'Five central completed native modules, with the central action and hammer physically sectioned by native cuts'}
    return Example(base.title+' / Native action inspection',graph,tuple(features),base.cameras,[],limits,materials=MATERIALS)
