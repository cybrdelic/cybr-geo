"""VECTRA H4: native hydraulic mechanism, fastening and material-depth example."""
from dataclasses import replace
import math
import numpy as np
from .api import Part,Bundle,Example,translation,rotation
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from .features.brake_features import (
 BrakeSpec,friction_rotor,rotor_carrier,hub_adapter,hub_fastener,floating_bobbin,
 caliper_half,piston,piston_gland,pad,crossover_seal,tie_fastener,pad_pin,pad_spring,
 drill_plug,bleeder,banjo,hose,section_half,detail_section,
)

PRESENTATION=rotation((1,0,0),68.)


def _part(name,solid,material,matrix=None,group='',role='',display=None):
    return Part(name,solid,material,PRESENTATION@(np.eye(4) if matrix is None else matrix),group,role,display)


def _spec(d):
    s=d['datum']
    radii=list(s.piston_radii)
    if 'piston.leading' in d:radii[0]=d['piston.leading']
    if 'piston.trailing' in d:radii[1]=d['piston.trailing']
    return replace(s,piston_radii=tuple(radii),pad_thickness=d.get('pad.thickness',s.pad_thickness),rotor_vents=d.get('rotor.vents',s.rotor_vents))


def _single(d,key,solid,mat,group,role,metrics=None):
    return Bundle((_part(key,solid,mat,group=group,role=role),),metrics or {})


def _body(d,side):
    s=_spec(d);tag='front' if side==1 else 'back'
    return _single(d,'caliper.'+tag,caliper_half(s,side),'brake_red','caliper_body',
      'formed billet half with hydraulic galleries, seal glands and threaded ports',
      {'piston_bore_radii_mm':[r+s.piston_clearance for r in s.piston_radii],
       'piston_radial_clearance_mm':s.piston_clearance,'gland_interfaces':[dict(piston_gland(s,i).evidence) for i in range(2)],
       'fluid_gallery':{'longitudinal':[[-52,95.4,side*22],[37,95.4,side*22]],'crossover':s.crossover},
       'mounting_interface':{'axes_xy':[[-25.5,57.],[25.5,57.]],'bore_radius_mm':3.25,'mounting_face_z_mm':-22.} if side==-1 else None,
       'receiving_features':['piston bores','bore seal glands','two tie-bolt bores','pad pin bore','gallery plug thread','bleeder thread/conical seat','crossover passage']+(['banjo threaded inlet','crossover face-seal gland'] if side==1 else []),
       'geometric_ownership':'Local half-space Z; declared bridge material lies radially outside rotor'} )


def _piston(d,side,index):
    s=_spec(d);x,y=s.centers[index];tag='front' if side==1 else 'back'
    m=translation(x,y,side*s.back)@(np.eye(4) if side==1 else rotation((1,0,0),180))
    return Bundle((_part(f'piston.{tag}.{index}',piston(s,index),'titanium',m,'pistons','hydraulic cup piston with closed pressure end'),),
                  {'outer_radius_mm':s.piston_radii[index],'bore_clearance_mm':s.piston_clearance,'pad_contact_plane_z_mm':side*s.back})


def _gland(d,side,index):
    s=_spec(d);x,y=s.centers[index];tag='front' if side==1 else 'back';g=piston_gland(s,index)
    m=translation(x,y,0)@(np.eye(4) if side==1 else rotation((1,0,0),180))
    return Bundle((_part(f'seal.{tag}.{index}',g.seal,'rubber',m,'piston_seals','compressed native piston seal in its constructed receiving groove'),),dict(g.evidence))


def _pad(d,side):
    s=_spec(d);native=pad(s);tag='front' if side==1 else 'back';turn=np.eye(4) if side==1 else rotation((0,1,0),180)
    return Bundle((
      _part('pad.'+tag+'.friction',native['friction'],'friction',translation(0,0,side*s.front)@turn,'pads','friction plate with actual gas-relief slots'),
      _part('pad.'+tag+'.backing',native['backing'],'steel',translation(0,0,side*(s.front+s.pad_thickness))@turn,'pads','backing plate and receiving retention eye')),
      {'disc_side_gap_mm':.30,'friction_thickness_mm':s.pad_thickness,'backing_thickness_mm':1.8,'receiving_pin_radius_mm':1.95,'retention_axis':s.retainer})


def _tie(d,index):
    s=_spec(d);x,y=s.tie_axes[index];f=tie_fastener();base=translation(x,y,f['origin_z'])
    return Bundle((
      _part(f'tie.{index}.bolt',f['bolt'],'steel',base,'tie_fasteners','threaded full-shank bridge bolt'),
      _part(f'tie.{index}.nut',f['nut'],'steel',base,'tie_fasteners','same-phase female thread hex nut'),
      _part(f'tie.{index}.washer.front',f['washer'],'titanium',translation(x,y,29.),'tie_fasteners','front bearing washer'),
      _part(f'tie.{index}.washer.back',f['washer'],'titanium',translation(x,y,-29.8),'tie_fasteners','rear bearing washer')),
      f['evidence'])


def _bobbin(d,index):
    s=_spec(d);f=floating_bobbin(s);a=2*math.pi*(index+.5)/6;x,y=77*math.cos(a),77*math.sin(a)
    return Bundle((
      _part(f'rotor.bobbin.{index}',f['spool'],'titanium',translation(x,y,0),'bobbin','floating rotor shoulder spool and retention groove'),
      _part(f'rotor.bobbin.{index}.washer',f['washer'],'steel',translation(x,y,f['washer_z']),'bobbin','axial bearing washer'),
      _part(f'rotor.bobbin.{index}.clip',f['clip'],'steel',translation(x,y,f['clip_z']),'bobbin','split spring ring seated in native spool groove')),
      f['evidence'])


def _hub_bolt(d,index):
    s=_spec(d);f=hub_fastener(s);a=2*math.pi*index/6;x,y=22.5*math.cos(a),22.5*math.sin(a)
    return Bundle((
      _part(f'hub.mount.{index}.bolt',f['bolt'],'steel',translation(x,y,f['origin_z']),'hub_fasteners','hub bolt in matching female receiver'),
      _part(f'hub.mount.{index}.washer',f['washer'],'titanium',translation(x,y,f['washer_z']),'hub_fasteners','hub bolt bearing washer')),
      f['evidence'])


def _retention(d):
    s=_spec(d);f=pad_pin(s);x,y,_=f['origin']
    return Bundle((
      _part('pad.retention.pin',f['pin'],'steel',translation(x,y,0),'pad_retention','through pin with integral head and native circlip groove'),
      _part('pad.retention.clip',f['clip'],'steel',translation(x,y,f['clip_z']),'pad_retention','positive split retaining ring'),
      _part('pad.retention.spacer',f['washer'],'steel',translation(x,y,f['washer_z']),'pad_retention','positive retention stack spacer')), 
      f['evidence'])


def _plug(d,side):
    f=drill_plug(side);tag='front' if side==1 else 'back'
    return Bundle((_part('gallery.'+tag+'.plug',f['plug'],'steel',group='gallery_plugs',role='threaded hydraulic gallery termination'),
                   _part('gallery.'+tag+'.crush',f['seal'],'copper',group='gallery_plugs',role='seated copper crush washer')),f['evidence'])


def _bleed(d,side):
    f=bleeder(side);tag='front' if side==1 else 'back'
    return Bundle((_part('bleeder.'+tag,f['valve'],'steel',group='bleeders',role='hollow threaded bleed valve with conical closure and cross drill'),
                   _part('bleeder.'+tag+'.cap',f['cap'],'rubber',group='bleeder_caps',role='dust cap over fluid outlet')),f['evidence'])


def _inlet(d):
    f=banjo();parts=[_part('inlet.bolt',f['bolt'],'steel',group='banjo',role='hollow cross-drilled common-thread banjo bolt'),
                     _part('inlet.eye',f['eye'],'titanium',group='banjo',role='annular fluid chamber and drilled hose neck')]
    for i,z in enumerate(f['washer_z']):parts.append(_part(f'inlet.crush.{i}',f['washer'],'copper',translation(34,96,z),'banjo','copper face-sealing washer'))
    return Bundle(tuple(parts),f['evidence'])


def _hose(d):
    f=hose();parts=[_part('hose.liner',f['liner'],'rubber',group='hose',role='continuous hollow hydraulic hose liner')]
    for i,s in enumerate(f['braid']):parts.append(_part(f'hose.braid.{i:02d}',s,'steel',group='hose_braid',role='continuous counterwound helical reinforcement strand',display=f['braid_display'][i]))
    for k in ('start_ferrule','end_ferrule','inlet_fitting'):
        parts.append(_part('hose.'+k,f[k],'titanium',group='hose_termination',role='receiving hydraulic termination with open fluid bore'))
    return Bundle(tuple(parts),f['evidence'])


def make_example():
    interfaces={'datum':Interface(BrakeSpec(),lambda s:s.admitted()),
                'piston.leading':Interface(12.,lambda r:11.<=r<=13.2),
                'piston.trailing':Interface(14.,lambda r:13.5<=r<=14.6),
                'pad.thickness':Interface(2.2,lambda x:1.1<=x<=2.6),
                'rotor.vents':Interface(24,lambda n:n in (18,24,30))}
    features={
      'rotor':Feature(('datum','rotor.vents'),lambda d:_single(d,'rotor.track',friction_rotor(_spec(d)),'steel','rotor','waved friction ring with real ventilating slots',{'vents':d['rotor.vents']})),
      'carrier':Feature(('datum',),lambda d:_single(d,'rotor.carrier',rotor_carrier(_spec(d)),'graphite','carrier','curved carrier arms with common bobbin and hub receivers')),
      'hub':Feature(('datum',),lambda d:_single(d,'hub.adapter',hub_adapter(_spec(d)),'titanium','hub','threaded receiving adapter with six shared bolt axes')),
      'body.front':Feature(('datum','piston.leading','piston.trailing'),lambda d:_body(d,1)),
      'body.back':Feature(('datum','piston.leading','piston.trailing'),lambda d:_body(d,-1)),
      'cross_seal':Feature(('datum',),lambda d:_single(d,'seal.crossover',crossover_seal(_spec(d)),'rubber','cross_seal','compressed O-ring in matching split-face fluid gland',{'free_section_mm':1.2,'compressed_height_mm':.95,'gland_depth_mm':.95})),
      'retention':Feature(('datum',),_retention),
      'spring':Feature(('datum',),lambda d:_single(d,'pad.spring',pad_spring(_spec(d)),'steel','pad_retention','formed finite-thickness pad preload bridge')),
      'inlet':Feature(('datum',),_inlet),'hose':Feature(('datum',),_hose),
    }
    for side,tag in [(1,'front'),(-1,'back')]:
        for i,name in enumerate(('leading','trailing')):
            features[f'piston.{tag}.{i}']=Feature(('datum','piston.'+name,'pad.thickness'),lambda d,s=side,j=i:_piston(d,s,j))
            features[f'gland.{tag}.{i}']=Feature(('datum','piston.'+name),lambda d,s=side,j=i:_gland(d,s,j))
        features['pad.'+tag]=Feature(('datum','pad.thickness'),lambda d,s=side:_pad(d,s))
        features['plug.'+tag]=Feature(('datum',),lambda d,s=side:_plug(d,s))
        features['bleed.'+tag]=Feature(('datum',),lambda d,s=side:_bleed(d,s))
    for i in range(2):features[f'tie.{i}']=Feature(('datum',),lambda d,j=i:_tie(d,j))
    for i in range(6):
        features[f'bobbin.{i}']=Feature(('datum',),lambda d,j=i:_bobbin(d,j))
        features[f'hub_bolt.{i}']=Feature(('datum',),lambda d,j=i:_hub_bolt(d,j))
    graph=InterfaceGraph(interfaces,features,max_affected=40,max_edges=100)
    scopes={k:{'path':['brake',k.split('.')[0],k],'max_parts':24 if k=='hose' else 6,'chord_mm':.045 if k in ('rotor','carrier') else .025,'angle_radians':.4 if k=='hose' else .12} for k in features}
    cams={
      'hero':{'eye':[255,-360,235],'target':[12,8,27],'lens':58,'frame_fill':.87},
      'rear':{'eye':[-260,360,230],'target':[6,5,30],'lens':58},
      'caliper':{'eye':[115,-180,160],'target':[0,5,86],'lens':70,'fit':False},
      'thread':{'eye':[72,-80,130],'target':[35,14,101],'lens':80,'fit':False},
      'hose_detail':{'eye':[140,-35,170],'target':[71,10,115],'lens':80,'fit':False},
    }
    edits=[{'name':'leading_piston_radius_12_to_12_6','changes':{'piston.leading':12.6},'export':True,
            'verify':lambda g:{'front_bore_radii_mm':g['body.front'].metrics['piston_bore_radii_mm'],'radius_mm':g['piston.front.0'].metrics['outer_radius_mm']}},
           {'name':'rotor_vents_24_to_30','changes':{'rotor.vents':30},'export':True,'verify':lambda g:g['rotor'].metrics},
           {'name':'pad_wear_2_2_to_1_5_mm','changes':{'pad.thickness':1.5},'export':True,
            'verify':lambda g:{'pad':g['pad.front'].metrics,'piston_contact':g['piston.front.0'].metrics['pad_contact_plane_z_mm']}}]
    return Example('VECTRA H4 / Constructed hydraulic brake',graph,tuple(features),cams,edits,
      {'feature_scopes':scopes,'functional_scope':'Geometric hydraulic actuation, shared piston glands, closed bleed seats, coupled hollow inlet, complete helical fasteners and positive pad/rotor retention.',
       'external_boundaries':['upstream master-cylinder fluid source','wheel/axle interface at hub adapter central bore','vehicle fork/frame interface at 51 mm caliper mount pattern'],
       'not_qualified':['brake torque/temperature','fatigue','pressure rating','friction coefficient','hose/crimp process','road use'],
       'native_product_geometry_imported':False,'assembly_pair_scan':False})


def make_section_example(source=None):
    """A real material-removal inspection product from the built native assembly."""
    base=source or make_example();parts=[]
    # Section at assembly-local X=-17 cuts through the leading piston axes;
    # the native rotor remains complete to show how the same assembly engages it.
    for part in base.parts():
        if part.group in ('hose','hose_braid','hose_termination','bleeder_caps'):continue
        if part.name in ('caliper.front','caliper.back'):
            parts.append(Part(part.name+'.section',section_half(part.solid,-17.),'brake_red',part.matrix,'section','native cut section of the authoritative caliper half'))
        elif part.name.startswith('piston.') and part.name.endswith('.0'):
            parts.append(Part(part.name+'.section',section_half(part.solid,0.),part.material,part.matrix,'section','native section through piston axis'))
        elif part.name.startswith('piston.') and part.name.endswith('.1'):continue
        elif part.name.startswith('seal.') and part.name.endswith('.0'):
            parts.append(Part(part.name+'.section',section_half(part.solid,0.),part.material,part.matrix,'section','native section through matching compressed piston seal'))
        elif part.name.startswith('seal.') and part.name.endswith('.1'):continue
        elif part.group=='pads':
            front='.front.' in part.name
            parts.append(Part(part.name+'.section',section_half(part.solid,-17. if front else 17.,keep='negative' if front else 'positive'),part.material,part.matrix,'section','native section through pad stack'))
        else:parts.append(part)
    b=Bundle(tuple(parts),{'section_plane':'native local X=-17 mm through the leading piston axes','source_revision':base.graph.revision,'inspection_only':True})
    g=InterfaceGraph({'source':Interface(b)},{'section':Feature(('source',),lambda d:d['source'])},max_affected=1,max_edges=1)
    return Example('VECTRA H4 / Native caliper section',g,('section',),
      {'section':{'eye':[110,-78,116],'target':[-17,28,79],'lens':85,'fit':False}},[],
      {'feature_scopes':{'section':{'path':['brake','inspection','section'],'max_parts':150,'chord_mm':.025}},
       'inspection_only':True,'section_does_not_change_baseline':True})


def make_thread_inspection(source=None):
    base=source or make_example();parts=[]
    for p in base.parts():
        if p.name in ('caliper.front','caliper.back'):
            parts.append(Part(p.name+'.thread_section',section_half(p.solid,-35.),p.material,p.matrix,'inspection','actual native section through bridge-bolt axis'))
        elif p.name.startswith('tie.0.'):
            native=section_half(p.solid,0.) if p.name.endswith('.nut') else p.solid
            parts.append(Part(p.name,native,p.material,p.matrix,'inspection',p.role))
    bundle=Bundle(tuple(parts),{'inspection':'half female nut and native body section reveal the same engaged male helix','source_revision':base.graph.revision})
    graph=InterfaceGraph({'source':Interface(bundle)},{'thread':Feature(('source',),lambda d:d['source'])},max_affected=1,max_edges=1)
    return Example('VECTRA H4 / Native engaged-thread section',graph,('thread',),
      {'thread_section':{'eye':[-5,125,110],'target':[-35,69.5,84.],'lens':95,'fit':False}},[],
      {'inspection_only':True,'feature_scopes':{'thread':{'path':['brake','inspection','thread'],'max_parts':8,'chord_mm':.012,'angle_radians':.10}}})


INSPECTIONS=('section','thread')

def make_inspection(kind='section',base=None):
    if kind=='section':return make_section_example(base)
    if kind=='thread':return make_thread_inspection(base)
    raise ValueError('Unknown brake inspection')
