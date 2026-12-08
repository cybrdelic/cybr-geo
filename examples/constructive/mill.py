"""ATLAS 640: original compact CNC milling machine, built by CYBR's branch API."""
from math import pi,cos,sin,degrees,atan2
from dataclasses import replace
import numpy as np
from .api import Example
from cybrgeo.presentation import Part,Bundle,translation,rotation
from cybrgeo.interface_graph import Interface,Feature,InterfaceGraph
from .features import mill_features as f

MATERIALS={
 'mill_enamel':{'color':[.36,.43,.39],'roughness':.31,'metallic':.18,'coat':.18,'microtexture':{'period_um':95,'height_um':1.1,'roughness_variation':.028}},
 'mill_cream':{'color':[.62,.65,.57],'roughness':.28,'metallic':.1,'coat':.15},
 'mill_iron':{'color':[.075,.09,.10],'roughness':.48,'metallic':.72,'microtexture':{'period_um':110,'height_um':1.2,'roughness_variation':.035}},
 'mill_blue':{'color':[.018,.10,.14],'roughness':.34,'metallic':.1,'coat':.13,'microtexture':{'period_um':90,'height_um':.8,'roughness_variation':.025}},
 'mill_screen':{'color':[.008,.027,.032],'roughness':.19,'metallic':.05,'coat':.2},
 'mill_warning':{'color':[.73,.33,.026],'roughness':.32,'metallic':.1},
}


def part(name,solid,material,group,matrix=None,role=''):
    return Part(name,solid,material,matrix,group,role)


def bundle(parts,**observations):return Bundle(tuple(parts),observations)


def _structures():
    c=f.casting_geometry();h=f.head_geometry();feet=f.foot_geometry();parts={}
    parts['bed']=bundle([part('bed.cast_ribbed',c['bed'],'mill_enamel','bed')])
    parts['column']=bundle([part('column.cast_core',c['column'],'mill_enamel','column')])
    parts['saddle']=bundle([part('saddle.received',f.saddle_geometry(),'mill_iron','saddle')])
    parts['table']=bundle([part('table.four_t_slots',f.table_geometry(),'brushed_stainless','table')])
    parts['head']=bundle([part('head.cast_shell',h['head_casting'],'mill_cream','head'),part('head.service_cover',h['front_cover'],'mill_blue','head_cover')])
    parts['pan']=bundle([part('pan.formed_drain',f.chip_pan(),'graphite','pan')])
    for i,(x,y) in enumerate([(-325,-255),(325,-255),(-325,255),(325,255)]):
        parts[f'foot.{i}']=bundle([part(f'foot.{i}.{n}',s,'rubber' if n=='pad' else 'steel','feet',translation(x,y,0)) for n,s in feet.items()])
    return parts


def _rail_layout():
    rows=[]
    for side,x in enumerate((-118.,118.)):
        rows.append(('y',side,430.,translation(x,-260,180),(130.,290.)))
    for side,y in enumerate((-138.,38.)):
        rows.append(('x',side,570.,translation(-285,y,254)@rotation((0,0,1),-90),(140.,420.)))
    for side,x in enumerate((-85.,85.)):
        rows.append(('z',side,450.,translation(x,190,400)@rotation((1,0,0),90),(145.,320.)))
    return tuple(rows)


def _main_form_features():
    features={k:Feature((),lambda d,b=b:b) for k,b in _structures().items()}
    for axis,side,L,matrix,stations in _rail_layout():
        key=f'{axis}.rail.{side}'
        features[key]=Feature((),lambda d,key=key,L=L,matrix=matrix:bundle([part(key,f.rail_geometry(L),'steel','rails',matrix)]))
        for j,station in enumerate(stations):
            key=f'{axis}.truck.{side}.{j}.housing';pose=matrix@translation(0,station,0)
            def housing(d,key=key,pose=pose):
                t=f.truck_geometry()
                return bundle([part(key+'.body',t['body'],'steel','carriages',pose),
                  part(key+'.cap_front',t['cap_front'],'mill_blue','carriage_caps',pose),
                  part(key+'.cap_rear',t['cap_rear'],'mill_blue','carriage_caps',pose),
                  part(key+'.wiper_front',t['wiper'],'rubber','carriage_wipers',pose@translation(0,-32.6,0)),
                  part(key+'.wiper_rear',t['wiper'],'rubber','carriage_wipers',pose@translation(0,32.6,0))])
            features[key]=Feature((),housing)
    for n,solid in f.spindle_geometry().items():
        material='mill_blue' if n=='housing' else 'steel'
        features['spindle.'+n]=Feature((),lambda d,n=n,solid=solid,material=material:bundle([part('spindle.'+n,solid,material,'spindle',translation(0,-42,f.SPINDLE_RAISE))]))
    return features


CAMERAS={
 'hero':{'eye':[1260,-1590,1160],'target':[0,20,450],'lens':58,'frame_fill':.93,'exposure':-1.7,'floor_z_mm':0},
 'rear':{'eye':[-1160,1380,1090],'target':[0,50,460],'lens':58,'frame_fill':.94,'exposure':-1.6,'floor_z_mm':0},
 'working_envelope':{'eye':[740,-1160,620],'target':[0,-60,440],'lens':65,'fit':False,'exposure':-1.5,'floor':False},
 'rail_macro':{'eye':[380,-330,335],'target':[118,-130,205],'lens':65,'fit':False,'exposure':-1.2,'floor':False},
 'spindle_macro':{'eye':[370,-480,650],'target':[0,-42,540],'lens':70,'fit':False,'exposure':-1.5,'floor':False},
 'chain_macro':{'eye':[600,-510,380],'target':[345,-90,218],'lens':65,'fit':False,'exposure':-1.3,'floor':False},
 'section':{'eye':[780,-1160,850],'target':[0,-35,460],'lens':62,'frame_fill':.92,'exposure':-1.5,'floor':False},
}


def make_pilot():
    """Explicit primary-form review; never represented as completed machine."""
    features=_main_form_features()
    graph=InterfaceGraph({},features,max_affected=64,max_edges=128)
    scopes={k:{'path':['mill','primary_form',k],'max_parts':8,'chord_mm':.2,'angle_radians':.25} for k in features}
    return Example('ATLAS 640 / Primary-form pilot',graph,tuple(features),CAMERAS,[],{'feature_scopes':scopes,'pilot':True},MATERIALS)


def _rolling_features(features):
    spec=f.MillSpec();ball=f.sphere(spec.ball_radius)
    for axis,side,L,matrix,stations in _rail_layout():
        for j,station in enumerate(stations):
            pose=matrix@translation(0,station,0);prefix=f'{axis}.truck.{side}.{j}'
            for trackside in (-1,1):
                for level in (9.,16.):
                    key=f'{prefix}.race.{trackside}.{int(level)}'
                    def circuit(d,key=key,trackside=trackside,level=level,pose=pose):
                        return bundle([part(f'{key}.ball.{i:02d}',ball,'steel','raceway_balls',
                            pose@translation(*f.race_point(spec,trackside,level,(i+.5)/spec.balls_per_circuit)),
                            'Full sphere on an actual closed native loaded/return raceway') for i in range(spec.balls_per_circuit)],
                            circuit_length_mm=4*spec.race_half_length+2*pi*spec.race_return_radius,balls=spec.balls_per_circuit)
                    features[key]=Feature((),circuit)
            key=prefix+'.mounting'
            def mounts(d,key=key,pose=pose,axis=axis):
                seat={'y':68.5,'x':84.,'z':56.}[axis];length=seat+1-24
                bolt=f.plain_socket_bolt(5.,length);insert,_=f.mount_insert()
                pts=[]
                for n,(x,y) in enumerate([(x,y) for x in (-27,27) for y in (-12,12)]):
                    pts += [part(f'{key}.{n}.bolt',bolt,'steel','mounting_hardware',pose@translation(x,y,24)),
                       part(f'{key}.{n}.washer',f.lock_washer(),'steel','mounting_hardware',pose@translation(x,y,seat)),
                       part(f'{key}.{n}.insert',insert,'brass','mounting_hardware',pose@translation(x,y,24))]
                return bundle(pts)
            features[key]=Feature((),mounts)
            key=prefix+'.cap_screws'
            def capscrews(d,key=key,pose=pose):
                return bundle([part(f'{key}.{end}.{x}.{z}',f.plain_socket_bolt(3.,17.2),'steel','mounting_hardware',
                    pose@translation(x,end*16,z)@rotation((1,0,0),-90*end))
                    for end in (-1,1) for x in (-24,24) for z in (8,33)])
            features[key]=Feature((),capscrews)
    for axis,side,L,matrix,stations in _rail_layout():
        rows=f.rail_stations(L)
        for batch in range(0,len(rows),8):
            key=f'{axis}.rail.{side}.fastening.{batch//8}'
            def mounts(d,key=key,rows=rows[batch:batch+8],matrix=matrix):
                insert,_=f.mount_insert();bolt=f.plain_socket_bolt(5.,21.)
                return bundle([p for i,y in enumerate(rows) for p in (
                  part(f'{key}.{i}.bolt',bolt,'steel','rail_hardware',matrix@translation(0,y,-8)),
                  part(f'{key}.{i}.washer',f.annulus(4.2,2.75,.8),'steel','rail_hardware',matrix@translation(0,y,12.2)),
                  part(f'{key}.{i}.insert',insert,'brass','rail_hardware',matrix@translation(0,y,-8)))])
            features[key]=Feature((),mounts)


def _chains(features):
    # Each path is an explicitly installed U-loop with exact20mm pin spacing.
    # The three entire carriers are placed from their end/pin authorities.
    paths={
      'y':translation(345,-260,187)@rotation((0,0,1),90),
      'x':translation(-300,150,271),
      'z':translation(158,260,860)@rotation((0,1,0),90),
    }
    points=f.chain_points();count=len(points)-1
    for axis,base in paths.items():
        for i in range(count):
            a=np.array(points[i]);b=np.array(points[i+1]);delta=b-a
            assert abs(float(np.linalg.norm(delta))-20)<1e-8
            matrix=base@translation(*a)@rotation((0,1,0),-degrees(atan2(delta[2],delta[0])))
            key=f'carrier.{axis}.link.{i:02d}'
            def link(d,key=key,i=i,matrix=matrix):
                g=f.chain_link_geometry(i%2);y=g['side_y']
                return bundle([
                 part(key+'.left',g['side'],'graphite','cable_carriers',matrix@translation(0,-y,0)),
                 part(key+'.right',g['side'],'graphite','cable_carriers',matrix@translation(0,y,0)@rotation((1,0,0),180)),
                 part(key+'.upper_bar',g['bar'],'satin_black','cable_carriers',matrix),
                 part(key+'.lower_bar',g['low'],'satin_black','cable_carriers',matrix),
                 part(key+'.pin',g['pin'],'steel','carrier_pins',matrix)])
            features[key]=Feature((),link)
        key=f'carrier.{axis}.last_pin'
        features[key]=Feature((),lambda d,key=key,base=base:bundle([part(key,f.chain_link_geometry(0)['pin'],'steel','carrier_pins',base@translation(*points[-1]))]))
        key=f'carrier.{axis}.cables'
        features[key]=Feature((),lambda d,key=key,base=base:bundle([
            part(key+'.power',f.chain_cable_geometry(-7.,2.6),'rubber','routed_cables',base),
            part(key+'.encoder',f.chain_cable_geometry(7.,2.3),'mill_blue','routed_cables',base)]))
        # Installed end anchors use the same terminalpinlocations.
        for end,point in enumerate((points[0],points[-1])):
            key=f'carrier.{axis}.anchor.{end}'
            def anchor(d,key=key,point=point,base=base):
                cq=f._cq();stock=f.rounded_box(36,64,10,3.,(-18,-32,-17))
                stock=stock.cut(f.cyl(2.2,66,(0,-33,0),(0,1,0)),*[f.cyl(2.8,12,(0,y,-18)) for y in (-20,20)])
                # The support's two ears own the actual terminal pin bores.
                ears=[f.cyl(7,4,(0,y,0),(0,1,0)).cut(f.cyl(2.2,6,(0,y-1,0),(0,1,0))) for y in (-29,25)]
                bridges=[f.box(10,4,13,(-5,y,-13)) for y in (-29,25)]
                native=f.Solid(stock.fuse(*ears,*bridges))
                return bundle([part(key,native,'mill_blue','carrier_anchors',base@translation(*point))])
            features[key]=Feature((),anchor)
            features[key+'.fastening']=Feature((),lambda d,key=key,point=point,base=base:bundle([p for y in (-20,20) for p in (part(key+f'.{y}.bolt',f.plain_socket_bolt(5.,19.),'steel','mounting_hardware',base@translation(*point)@translation(0,y,-25)),part(key+f'.{y}.washer',f.lock_washer(),'steel','mounting_hardware',base@translation(*point)@translation(0,y,-7)))]))


def _drives(features):
    layout={
      'y':(350.,169.,translation(0,-260,204)@rotation((1,0,0),-90)),
      'x':(780.,336.,translation(-390,-50,282)@rotation((0,1,0),90)),
      'z':(450.,201.,translation(0,170,400)),
    }
    for axis,(length,station,pose) in layout.items():
        g=f.axis_drive(length,station,axis)
        key=f'{axis}.drive'
        names=('screw','nut','carrier','coupling','support','support_cap','end_bearing')
        features[key]=Feature((),lambda d,key=key,pose=pose,g=g,length=length:bundle([
            part(key+'.'+n,g[n],'bronze' if n in ('nut','end_bearing') else 'mill_blue' if n in ('carrier','support','support_cap') else 'steel',
                 'feed_drives',pose) for n in names]+[part(key+'.free.'+n,g[n],'bronze' if n=='end_bearing' else 'mill_blue','feed_drives',pose@translation(0,0,length)@rotation((0,1,0),180)) for n in ('free_support','support_cap','end_bearing')],pitch_mm=g['pitch'],nut_station_mm=station))
        key=f'{axis}.drive.flange_bolts'
        features[key]=Feature((),lambda d,key=key,pose=pose,g=g,station=station:bundle([
            p for i,(x,y) in enumerate(g['bolt_centers']) for p in (
                part(f'{key}.{i}.bolt',f.plain_socket_bolt(5.,27.),'steel','mounting_hardware',pose@translation(x,y,station+26)@rotation((1,0,0),180)),
                part(f'{key}.{i}.washer',f.lock_washer(),'steel','mounting_hardware',pose@translation(x,y,station-1)))]))
        features[f'{axis}.drive.coupling_clamps']=Feature((),lambda d,axis=axis,pose=pose:bundle([
            part(f'{axis}.coupler.clamp.{i}',f.plain_socket_bolt(3.,L),'steel','mounting_hardware',pose@translation(x,0,z)@rotation((0,1,0),90)) for i,(x,z,L) in enumerate(((7.,-46.,8.),(5.,-28.,10.)))]))
        # Feed motor shaft axis is aligned with its actual receiving coupling.
        motor_pose=pose@translation(0,0,-152)
        motor=f.motor_geometry(94.)
        key=f'{axis}.motor'
        def buildmotor(d,key=key,motor=motor,motor_pose=motor_pose):
            p=[part(key+'.case',motor['case'],'satin_black','feed_motors',motor_pose),
               part(key+'.front',motor['end'],'aluminum','feed_motors',motor_pose@translation(0,0,94)),
               part(key+'.rear',motor['end'],'aluminum','feed_motors',motor_pose@translation(0,0,-8)),
               part(key+'.stator',motor['stator'],'steel','motor_internals',motor_pose),
               part(key+'.rotor',motor['rotor'],'steel','motor_internals',motor_pose)]
            p += [part(f'{key}.coil.{i:02d}',motor['winding'],'copper','motor_internals',motor_pose@rotation((0,0,1),i*22.5)) for i in range(16)]
            p += _motor_support_parts(key,motor,motor_pose)
            return bundle(p)
        features[key]=Feature((),buildmotor)
        key=f'{axis}.motor.hardware'
        features[key]=Feature((),lambda d,key=key,motor_pose=motor_pose:bundle([
             p for x in (-33,33) for y in (-33,33) for p in (part(f'{key}.{x}.{y}.bolt',f.plain_socket_bolt(5.,125.),'steel','mounting_hardware',motor_pose@translation(x,y,-16)),part(f'{key}.{x}.{y}.nut',f.mount_insert()[0],'steel','mounting_hardware',motor_pose@translation(x,y,-16)),part(f'{key}.{x}.{y}.washer',f.lock_washer(),'steel','mounting_hardware',motor_pose@translation(x,y,108)))]))


def _spindle_and_fixture(features):
    sp=translation(0,-42,f.SPINDLE_RAISE)
    carrier_mounts={'y':[(x,y,232.) for x in (-27,27) for y in (-65,-45)],
                    'x':[(x,y,307.) for x in (-35,-10) for y in (-70,-30)],
                    'z':[(x,162.,z) for x in (-27,27) for z in (620,644)]}
    for axis,points in carrier_mounts.items():
        key=axis+'.drive.parent_fastening'
        def parent_fasteners(d,key=key,axis=axis,points=points):
            length={'y':23.,'x':32.,'z':29.}[axis];R=rotation((1,0,0),90) if axis=='z' else translation()
            return bundle([p for i,(x,y,z) in enumerate(points) for p in (
                part(key+f'.{i}.bolt',f.plain_socket_bolt(5.,length),'steel','mounting_hardware',translation(x,y,z)@R),
                part(key+f'.{i}.washer',f.lock_washer(),'steel','mounting_hardware',translation(x,y,z)@R@translation(0,0,length-1)))])
        features[key]=Feature((),parent_fasteners)
    for k,z in enumerate((555.,690.)):
        key=f'spindle.bearing.{k}'
        def bearing(d,key=key,z=z):
            g=f.bearing_geometry();m=sp@translation(0,0,z)
            p=[part(key+'.'+n,g[n],'brass' if n=='cage' else 'steel','spindle_bearings',m) for n in ('outer','inner','cage')]
            p += [part(f'{key}.ball.{i:02d}',g['ball'],'steel','spindle_bearings',m@translation(g['radius']*cos(2*pi*i/g['count']),g['radius']*sin(2*pi*i/g['count']),0)) for i in range(g['count'])]
            return bundle(p)
        features[key]=Feature((),bearing)
    features['spindle.tool']=Feature(('tool_stickout',),lambda d:bundle([part('spindle.four_flute_end_mill',f.cutter_geometry(8.,d['tool_stickout']),'steel','tool',sp)],
        grip_interval_world_mm=[x+f.SPINDLE_RAISE for x in f.COLLET_GRIP],tip_world_z_mm=f.COLLET_GRIP[0]-d['tool_stickout']+f.SPINDLE_RAISE))
    features['spindle.flange_hardware']=Feature((),lambda d:bundle([p for x in (-49.5,49.5) for y in (-91.5,7.5) for p in (
        part(f'spindle.flange.{x}.{y}.bolt',f.plain_socket_bolt(5.,22.),'steel','mounting_hardware',translation(x,y,742)),
        part(f'spindle.flange.{x}.{y}.washer',f.lock_washer(),'steel','mounting_hardware',translation(x,y,763)))]))
    features['spindle.top_cover_fasteners']=Feature((),lambda d:bundle([p for x,y in ((45,0),(-45,0),(0,45),(0,-45)) for p in (
        part(f'spindle.top.{x}.{y}.bolt',f.plain_socket_bolt(4.,15.),'steel','mounting_hardware',sp@translation(x,y,739)),
        part(f'spindle.top.{x}.{y}.washer',f.lock_washer(4.),'steel','mounting_hardware',sp@translation(x,y,753)))]))
    features['spindle.nose_fasteners']=Feature((),lambda d:bundle([p for x,y in ((44,0),(-44,0),(0,44),(0,-44)) for p in (
        part(f'spindle.nose.{x}.{y}.bolt',f.plain_socket_bolt(3.,14.),'steel','mounting_hardware',sp@translation(x,y,488)@rotation((1,0,0),180)),
        part(f'spindle.nose.{x}.{y}.washer',f.lock_washer(3.),'steel','mounting_hardware',sp@translation(x,y,475)@rotation((1,0,0),180)))]))
    features['column.base_fasteners']=Feature((),lambda d:bundle([p for x in (-170,170) for y in (155,205,260) for p in (
        part(f'column.base.{x}.{y}.bolt',f.plain_socket_bolt(8.,34.),'steel','mounting_hardware',translation(x,y,162)),
        part(f'column.base.{x}.{y}.washer',f.lock_washer(8.),'steel','mounting_hardware',translation(x,y,195)))]))
    v=f.vise_geometry();base=translation(0,-50,0)
    features['vise.fixed']=Feature((),lambda d:bundle([part('vise.'+n,v[n],'steel' if n=='fixed_jaw' else 'mill_blue','vise',base) for n in ('base','fixed','fixed_jaw')]+[
        p for x in (-75,75) for p in (
        part(f'vise.fixed_jaw.{x}.bolt',f.plain_socket_bolt(6.,11.),'steel','vise_fasteners',base@translation(x,-42,410)@rotation((1,0,0),-90)),
        part(f'vise.fixed_jaw.{x}.washer',f.lock_washer(6.),'steel','vise_fasteners',base@translation(x,-32,410)@rotation((1,0,0),-90)))]))
    features['vise.moving']=Feature(('jaw_opening',),lambda d:bundle([
        part('vise.'+n,v[n],'steel' if n=='moving_jaw' else 'mill_blue','vise',base@translation(0,d['jaw_opening']-18,0)) for n in ('moving','moving_jaw')]+[
        p for x in (-75,75) for p in (
        part(f'vise.moving_jaw.{x}.bolt',f.plain_socket_bolt(6.,11.),'steel','vise_fasteners',base@translation(x,d['jaw_opening']-10,410)@rotation((1,0,0),90)),
        part(f'vise.moving_jaw.{x}.washer',f.lock_washer(6.),'steel','vise_fasteners',base@translation(x,d['jaw_opening']-20,410)@rotation((1,0,0),90)))],
        actual_jaw_face_gap_mm=d['jaw_opening']))
    # T-nuts lie in the actual lower24mm slot, below the12mm mouth.
    features['vise.table_clamps']=Feature((),lambda d:bundle([p for x in (-96,96) for y in (-85,-15) for p in (
        part(f'vise.clamp.{x}.{y}.bolt',f.plain_socket_bolt(8.,51.),'steel','vise_fasteners',translation(x,y,308)),
        part(f'vise.clamp.{x}.{y}.washer',f.lock_washer(8.),'steel','vise_fasteners',translation(x,y,358)),
        part(f'vise.clamp.{x}.{y}.t_nut',f.t_slot_nut(),'steel','vise_fasteners',translation(x,y,308)))]))
    features['identification']=Feature((),lambda d:bundle([
        part('head.atlas_label',f.native_label('ATLAS 640',12.,138.,26.),'aluminum','markings',translation(0,-127,676)),
        part('head.spindle_label',f.native_label('8 mm / ER',6.,68.,15.),'mill_warning','markings',translation(0,-127,584))]))


# Replaces the explicit preliminary primary-form entry point above. This is the
# completed source program; make_pilot remains independently callable.
def make_example():
    features=_main_form_features()
    _rolling_features(features);_chains(features);_drives(features);_spindle_and_fixture(features);_complete_torque_paths(features);_carrier_parent_brackets(features)
    graph=InterfaceGraph({'tool_stickout':Interface(44.,lambda x:isinstance(x,(float,int)) and 34<=x<=58),
                          'jaw_opening':Interface(60.,lambda x:isinstance(x,(float,int)) and 48<=x<=76)},
                         features,max_affected=32,max_edges=64)
    scopes={k:{'path':['mill',k.split('.')[0],k],'max_parts':32,
       'chord_mm':.06 if 'race.' not in k else .025,'angle_radians':.18 if 'race.' not in k else .2} for k in features}
    cameras=dict(CAMERAS)
    cameras['service']={**CAMERAS['hero'],'exclude_groups':['head_cover','service_panels'],'floor':False}
    cameras['spindle_section']={'eye':[230,-360,700],'target':[0,-42,663],'lens':65,'fit':False,'exposure':-1.1,'floor':False,
      'exclude_groups':['head_cover','service_panels']}
    cameras['raceway_section']={'eye':[290,-350,302],'target':[118,-130,205],'lens':68,'fit':False,'exposure':-1.0,'floor':False}
    edits=[{'name':'tool_stickout_44_to_38_mm','changes':{'tool_stickout':38.},'export':True,
            'verify':lambda g:g['spindle.tool'].metrics},
           {'name':'vise_opening_60_to_72_mm','kind':'kinematic','changes':{'jaw_opening':72.},'export':True,
            'verify':lambda g:g['vise.moving'].metrics}]
    return Example('ATLAS 640 / Three-axis native milling machine',graph,tuple(features),cameras,edits,
      {'feature_scopes':scopes,'native_geometry':'Native CYBR solids built from this branch; no imported product assets',
       'assembly_state':'Installed nominal rest pose; column, saddle and table seats share actual receiving patterns',
       'functional_scope':'Four closed loaded/return ball circuits per truck; actual threaded mount inserts and cap screws; retained spindle, four-flute tool, T-slot clamp nuts and pinned cable carriers',
       'not_qualified':['Axis continuous-motion collision-free envelope','Cutting stiffness or load capacity','Bearing preload/lubrication or contact stress','Motor winding power/commutation','Controller circuitry','Coolant pump and external hose supply'],
       'external_boundary':'Machine power/control and coolant supply terminate outside this native mechanical study',
       'counts_scope':'Placed physical component occurrences and shared native definitions are reported separately; no triangle-as-part or unique-topology claim'},MATERIALS)


INSPECTIONS=('section',)


def make_inspection(kind='section',base=None):
    if kind!='section':raise ValueError('Native service section only')
    base=base or make_example();features={}
    # Local half-cuts are operations on source BReps. Original scene stays intact.
    for key in base.outputs:
        original=base.graph[key];new=[]
        for p in original.parts:
            if key=='head' and 'cast_shell' in p.name:
                cut=f.box(240,340,330,(-240,-170,480));shape=p.solid.shape.cut(cut)
                new.append(replace(p,solid=f.Solid(shape)))
            elif key in ('spindle.housing','spindle.nose','spindle.top_cover'):
                cut=f.box(130,160,330,(-130,-80,440));new.append(replace(p,solid=f.Solid(p.solid.shape.cut(cut))))
            elif key.startswith('y.truck.1.0.housing') and not 'wiper' in p.name:
                cut=f.box(45,90,60,(0,-45,0));new.append(replace(p,solid=f.Solid(p.solid.shape.cut(cut))))
            else:new.append(p)
        b=Bundle(tuple(new),{**original.metrics,'inspection_operation':'Declared native housing half-section; other source parts retained'})
        features[key]=Feature((),lambda d,b=b:b)
    graph=InterfaceGraph({},features,max_affected=32,max_edges=64)
    return Example(base.title+' / Native service section',graph,base.outputs,base.cameras,[],
        {**base.limits,'inspection':'Actual half-section of native head, spindle housing and right Y cartridge; no source geometry substituted'},MATERIALS)


def _motor_support_parts(key,motor,pose):
    """All four motors use the same received cap/rotor/stator authorities."""
    specs=(('rear_bush','shaft_bush',-8.,'bronze'),('front_bush','shaft_bush',94.,'bronze'),
           ('rear_thrust','rotor_thrust',0.,'bronze'),('front_thrust','rotor_thrust',84.,'bronze'),
           ('rear_stator_spacer','stator_spacer',0.,'steel'),('front_stator_spacer','stator_spacer',86.,'steel'),
           ('stator_key','stator_key',0.,'steel'))
    return [part(key+'.'+name,motor[shape],material,'motor_internals',pose@translation(0,0,z)) for name,shape,z,material in specs]


def _complete_torque_paths(features):
    drive=f.spindle_drive_geometry();motor=f.motor_geometry(94.,32.);mp=translation(0,85,761)
    features['spindle.motor']=Feature((),lambda d:bundle([
      part('spindle.motor.case',motor['case'],'satin_black','spindle_motor',mp),
      part('spindle.motor.front',motor['end'],'aluminum','spindle_motor',mp@translation(0,0,94)),
      part('spindle.motor.rear',motor['end'],'aluminum','spindle_motor',mp@translation(0,0,-8)),
      part('spindle.motor.stator',motor['stator'],'steel','motor_internals',mp),
      part('spindle.motor.rotor',motor['rotor'],'steel','motor_internals',mp),
      *[part(f'spindle.motor.coil.{i:02d}',motor['winding'],'copper','motor_internals',mp@rotation((0,0,1),i*22.5)) for i in range(16)],
      *_motor_support_parts('spindle.motor',motor,mp)]))
    features['spindle.belt_drive']=Feature((),lambda d:bundle([
      part('spindle.drive.belt',drive['belt'],'rubber','spindle_drive'),
      *[part(f'spindle.drive.{i}.{n}',drive[n],'steel','spindle_drive',translation(0,y,0)) for i,y in enumerate((-42,85)) for n in ('pulley','key','clip')]]))
    features['spindle.motor.fastening']=Feature((),lambda d:bundle([
      p for x in (-33,33) for y in (-33,33) for p in (
       part(f'spindle.motor.{x}.{y}.bolt',f.plain_socket_bolt(5.,125.),'steel','mounting_hardware',mp@translation(x,y,-22)),
       part(f'spindle.motor.{x}.{y}.nut',f.mount_insert()[0],'steel','mounting_hardware',mp@translation(x,y,-22)),
       part(f'spindle.motor.{x}.{y}.washer',f.lock_washer(),'steel','mounting_hardware',mp@translation(x,y,102))) ]))
    features['spindle.motor.adapter']=Feature((),lambda d:bundle([part('spindle.motor.adapter',f.spindle_adapter(),'mill_blue','spindle_motor'),*[p for x in (-55,55) for y in (45,125) for p in (part(f'spindle.adapter.{x}.{y}.bolt',f.plain_socket_bolt(5.,14.),'steel','mounting_hardware',translation(x,y,740)),part(f'spindle.adapter.{x}.{y}.washer',f.lock_washer(),'steel','mounting_hardware',translation(x,y,753)))]]))
    # The lead screw phase follows jaw advance; the nut's orientation is fixed
    # by its real receiving flange and two retained side screws.
    v=f.vise_drive_geometry();vf=translation(0,-50,0)@v['axis_frame']
    def turning(d):
        angle=-360*(d['jaw_opening']-60)/v['pitch'];m=vf@rotation((0,0,1),angle)
        names=('lead_screw','wheel','wheel_key','wheel_pin','knob','shaft_clip')
        return bundle([part('vise.drive.'+n,v[n],'steel' if n!='knob' else 'satin_black','vise_drive',m) for n in names],
            lead_mm=v['pitch'],turn_angle_degrees=angle,declared_jaw_gap_mm=d['jaw_opening'])
    features['vise.turning_drive']=Feature(('jaw_opening',),turning)
    features['vise.journal_bushes']=Feature((),lambda d:bundle([part('vise.drive.'+n,v[n],'bronze','vise_drive',vf) for n in ('bush_front','bush_back')]))
    def movingnut(d):
        delta=d['jaw_opening']-60;m=vf@translation(0,0,delta)
        p=[part('vise.drive.nut',v['nut'],'bronze','vise_drive',m),part('vise.drive.nut_retainer',v['retainer'],'steel','vise_drive',m)]
        p += [part(f'vise.drive.retainer.{x}.screw',f.plain_socket_bolt(3.,12.),'steel','vise_drive',m@translation(x,0,48)@rotation((1,0,0),180)) for x in (-12,12)]
        p += [part(f'vise.drive.retainer.{x}.washer',f.lock_washer(3.),'steel','vise_drive',m@translation(x,0,36)) for x in (-12,12)]
        return bundle(p)
    features['vise.moving_nut']=Feature(('jaw_opening',),movingnut)
    # Service cover fasteners consume the same actual cut phase in head_geometry.
    features['head.cover_fasteners']=Feature((),lambda d:bundle([p for x in (-99,99) for z in (579,691) for p in (
       part(f'head.cover.{x}.{z}.screw',f.plain_socket_bolt(5.,15.),'steel','cover_fasteners',translation(x,-112,z)@rotation((1,0,0),90)),
       part(f'head.cover.{x}.{z}.washer',f.lock_washer(),'steel','cover_fasteners',translation(x,-126,z)@rotation((1,0,0),90)))]))


def _carrier_parent_brackets(features):
    bridges=f.carrier_bridges()
    positions={'y':[(272,-174,246),(288,-174,246)],'x':[(-316,80,330),(-284,80,330)],'z':[(100,110,745),(100,125,745)]}
    for axis,points in positions.items():
        features[f'carrier.{axis}.parent_bracket']=Feature((),lambda d,axis=axis,points=points:bundle([
            part(f'carrier.{axis}.parent_bracket',bridges[axis],'mill_blue','carrier_supports'),
            *[p for i,(x,y,z) in enumerate(points) for p in (
              part(f'carrier.{axis}.parent.{i}.bolt',f.plain_socket_bolt(5.,15.),'steel','mounting_hardware',translation(x,y,z)),
              part(f'carrier.{axis}.parent.{i}.washer',f.lock_washer(),'steel','mounting_hardware',translation(x,y,z+14)))]]))
    # Bearing cap screws retain the actual compact annular caps at both ends.
    layout={'y':(350.,translation(0,-260,204)@rotation((1,0,0),-90)),
            'x':(780.,translation(-390,-50,282)@rotation((0,1,0),90)),
            'z':(450.,translation(0,170,400))}
    for axis,(length,pose) in layout.items():
        for end,m in enumerate((pose,pose@translation(0,0,length)@rotation((0,1,0),180))):
            features[f'{axis}.drive.bearing_caps.{end}']=Feature((),lambda d,axis=axis,end=end,m=m:bundle([p for i,(x,y) in enumerate(((18,0),(-18,0),(0,18),(0,-18))) for p in (
                part(f'{axis}.drive.cap.{end}.{i}.bolt',f.plain_socket_bolt(3.,17.),'steel','mounting_hardware',m@translation(x,y,-7)@rotation((1,0,0),180)),
                part(f'{axis}.drive.cap.{end}.{i}.washer',f.lock_washer(3.),'steel','mounting_hardware',m@translation(x,y,-24)))]))
