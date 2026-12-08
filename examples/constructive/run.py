"""Construct, deliver and measure actual hierarchical native CAD examples.

Complete export is explicitly timed output work. Interactive edit delivery
visits only changed graph features and emits their native-derived resources.
The old exhaustive assembly entry points are instrumented and prohibited.
"""
from __future__ import annotations
import argparse
from contextlib import contextmanager,ExitStack
import dataclasses
import hashlib
import importlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time
import numpy as np
from .api import ROOT,MATERIALS
from cybrgeo.detail_scene import NativeScene,FeatureScope,DetailPolicy


def serial(value):
    if dataclasses.is_dataclass(value):return {k:serial(v) for k,v in dataclasses.asdict(value).items()}
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,(np.integer,np.floating)):return value.item()
    if isinstance(value,Path):return str(value)
    if isinstance(value,dict):return {str(k):serial(v) for k,v in value.items() if not callable(v)}
    if isinstance(value,(tuple,list)):return [serial(v) for v in value]
    return value


def write(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(serial(data),indent=2)+'\n')


def digest(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def source_record(module):
    """Finite imported-source provenance for this requested output job.

    This reads source files, never native parts or pair relationships. Recorded
    separately from the native-construction timer and the geometry graph.
    """
    import cybrgeo
    paths={Path(__file__).resolve(),Path(module.__file__).resolve(),
           Path(sys.modules[__package__+'.api'].__file__).resolve()}
    names=('cybrgeo.solid','cybrgeo.interface_graph','cybrgeo.presentation',
           'cybrgeo.detail_scene','cybrgeo.detail_features','cybrgeo.sweep_display')
    for key,value in tuple(sys.modules.items()):
        if key in names or key.startswith(__package__+'.features.'):
            filename=getattr(value,'__file__',None)
            if filename and Path(filename).suffix=='.py':paths.add(Path(filename).resolve())
    def git(*args):
        return subprocess.check_output(['git',*args],cwd=ROOT,text=True).strip()
    return {'repository_revision':git('rev-parse','HEAD'),
            'repository_branch':git('branch','--show-current'),
            'source_worktree_status':git('status','--porcelain','--',
                *(str(p.relative_to(ROOT)) for p in sorted(paths))).splitlines(),
            'imported_package':str(Path(cybrgeo.__file__).resolve()),
            'entry_point':str(Path(module.__file__).resolve()),
            'files':{str(p.relative_to(ROOT)):digest(p) for p in sorted(paths)},
            'scope':'HEAD is the checkout revision at job start; the finite hash map and worktree status identify actual imported sources, including any local edits. No model acceptance or pair audit.'}


@contextmanager
def construction_measurement():
    from cybrgeo.solid import Solid
    import cybrgeo.assembly as assembly
    from cybrgeo.graph import Graph
    counts={'intrinsic_native_results':0,'intrinsic_native_validity_seconds':0.,
            'forbidden_entry_calls':{},'unavailable_legacy_entry_points':[]}
    old=Solid.__post_init__;replacements=[]
    def measured(s):
        start=time.perf_counter()
        try:return old(s)
        finally:
            counts['intrinsic_native_results']+=1
            counts['intrinsic_native_validity_seconds']+=time.perf_counter()-start
    def forbid(key):
        def f(*args,**kwargs):
            counts['forbidden_entry_calls'][key]+=1
            raise RuntimeError('Exhaustive assembly operation is forbidden in this construction path: '+key)
        return f
    Solid.__post_init__=measured
    targets=[(assembly.Assembly,'build','Assembly.build'),(assembly,'_check','assembly._check'),
             (Graph,'build','Graph.build')]
    for module_name,attribute in [('cybrgeo._assembly_checks','_check'),('cybrgeo._assembly_motion','check_motion')]:
        key=module_name.rsplit('.',1)[-1]+'.'+attribute
        if importlib.util.find_spec(module_name) is None:
            counts['unavailable_legacy_entry_points'].append(key)
        else:
            targets.append((importlib.import_module(module_name),attribute,key))
    for host,name,key in targets:
        counts['forbidden_entry_calls'][key]=0
        replacements.append((host,name,getattr(host,name)));setattr(host,name,forbid(key))
    try:yield counts
    finally:
        Solid.__post_init__=old
        for host,name,previous in replacements:setattr(host,name,previous)


def make_scene(example):
    declared=example.limits.get('feature_scopes')
    if not declared or set(declared)!=set(example.outputs):
        raise ValueError('Every output feature must declare its actual representation hierarchy and finite output domain')
    scopes={name:FeatureScope(tuple(d['path']),d['max_parts'],
                             DetailPolicy(d.get('chord_mm',.025),d.get('angle_radians',.12)))
            for name,d in declared.items()}
    return NativeScene(scopes,max_bytes=384*1024*1024)


def cameras(example,instances):
    shots={}
    for name,source in example.cameras.items():
        cfg=dict(source)
        camera={k:cfg.pop(k) for k in ('eye','target','up') if k in cfg}
        camera['lens_mm']=cfg.pop('lens',60.)
        camera['exposure']=cfg.pop('exposure',-2.7)
        shots[name]={'camera':camera,'fit':True,'frame_fill':.84,'resolution':[1800,1400],
            'studio':{'world_color':[.70,.76,.86],'world_strength':.12,
                'floor_color':[.040,.047,.052],'lights':[
                {'name':'key strip','offset':[-1.1,.65,1.3],'size':[.45,1.8],
                 'watts_at_1m_span':500.,'color':[1.,.94,.86]},
                {'name':'broad fill','offset':[1.0,.40,1.5],'size':[.8,1.8],
                 'watts_at_1m_span':210.,'color':[.83,.91,1.]},
                {'name':'edge strip','offset':[-.15,.8,-1.3],'size':[1.4,.4],
                 'watts_at_1m_span':480.,'color':[1.,.97,.91]}]}}
        inc=cfg.pop('include_groups',None);exc=cfg.pop('exclude_groups',None)
        if inc is not None:shots[name]['include']=[x.identity for x in instances if x.group in inc]
        if exc is not None:shots[name]['exclude']=[x.identity for x in instances if x.group in exc]
        if 'floor' in cfg:shots[name]['studio']['floor']=bool(cfg.pop('floor'))
        if 'floor_z_mm' in cfg:shots[name]['studio']['floor_z_m']=float(cfg.pop('floor_z_mm'))*.001
        # Author names are qualified by their actual owner feature for export.
        transforms=cfg.get('component_transforms')
        if transforms:
            lookup={x.identity.split('/',1)[1]:x.identity for x in instances}
            cfg['component_transforms']={lookup.get(k,k):v for k,v in transforms.items()}
        for key in ('include','exclude'):
            if key in cfg:
                lookup={x.identity.split('/',1)[1]:x.identity for x in instances}
                cfg[key]=[lookup.get(k,k) for k in cfg[key]]
        shots[name].update(cfg)
    return shots


def deliver(example,scene,out,*,step=True):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    palette={**MATERIALS,**example.materials}
    start=time.perf_counter();instances=scene.requested_instances();resources={}
    for item in instances:resources[item.resource.identity]=item.resource
    arrays={};records=[]
    for key,r in resources.items():arrays[f'g{key}_v']=r.vertices;arrays[f'g{key}_t']=r.triangles
    for item in instances:
        key=item.resource.identity
        records.append({'name':item.identity,'archive':'meshes.npz','vertices':f'g{key}_v','triangles':f'g{key}_t',
                        'material':item.material,'transform':item.matrix.tolist(),'group':item.group,'role':item.role,
                        'source_geometry':key,'feature_path':list(item.path),
                        'geometry_authority':'CYBR native BRep of the same constructed feature',
                        'display_chord_mm':item.resource.policy.chord_mm,
                        'display_evidence':item.resource.evidence})
    np.savez(out/'meshes.npz',**arrays)
    manifest={'schema':'cybrgeo.functional_detail_scene.v1','title':example.title,'units':'mm',
              'materials':palette,'meshes':records,'shots':cameras(example,instances),
              'hierarchy':scene.hierarchy(),'revision':scene.revision,
              'source':{'imported_product_geometry':False,'native_geometry_completed':True,
                        'construction':'CYBR typed functional constructors and InterfaceGraph',
                        'limitations':example.limits}}
    write(out/'scene.json',manifest)
    serialized=time.perf_counter()-start
    step_seconds=0.
    if step:
        import cadquery as cq
        from OCP.gp import gp_Trsf
        from cadquery.occ_impl.exporters.assembly import exportAssembly
        tick=time.perf_counter();assembly=cq.Assembly(name=out.name)
        for item in instances:
            transform=gp_Trsf();transform.SetValues(*item.matrix[:3,:].ravel().tolist())
            assembly.add(item.resource.owner.shape,name=item.identity.replace('/','__'),
                         loc=cq.Location(transform),color=cq.Color(*palette[item.material]['color']))
        exportAssembly(assembly,str(out/(out.name+'.step')))
        step_seconds=time.perf_counter()-tick
    return {'component_occurrences':len(instances),
            'native_definition_objects':len({id(x.resource.owner) for x in instances}),
            'display_resources':len(resources),'display_triangles':sum(len(r.triangles) for r in resources.values()),
            'resident_display_bytes':sum(r.bytes for r in resources.values()),
            'scene_and_array_serialization_seconds':serialized,'step_seconds':step_seconds,
            'scene_sha256':digest(out/'scene.json'),'arrays_sha256':digest(out/'meshes.npz')}


def run(name,*,edits=True,inspection=True,step=True,live_preview=False,output_root=None):
    wall=time.perf_counter();module=importlib.import_module(__package__+'.'+name)
    out=(Path(output_root) if output_root is not None else ROOT/'build'/'constructive')/name
    source=source_record(module)
    with construction_measurement() as counters, ExitStack() as cleanup:
        tick=time.perf_counter();example=module.make_example();native_seconds=time.perf_counter()-tick
        example.materials={**getattr(module,'MATERIALS',{}),**example.materials}
        native_counters=serial(counters)
        print(json.dumps({'model':name,'phase':'native_complete','seconds':native_seconds}),flush=True)
        scene=make_scene(example);first=scene.initialize(example.graph)
        export=deliver(example,scene,out,step=step)
        result={'name':name,'title':example.title,'source':source,'complete_native_construction_seconds':native_seconds,
                'native_build_instrumentation':native_counters,'feature_construction':list(example.graph.evaluations),
                'initial_native_display':first.receipt(),'export':export,
                'metrics':{k:example.graph[k].metrics for k in example.outputs},
                'limits':example.limits,'edits':[],'inspections':[],
                'hardware':{'platform':platform.platform(),'python':platform.python_version(),
                            'logical_cpus':os.cpu_count(),'gpu_used':False}}
        write(out/'measurements.json',result)
        resident=None
        if live_preview:
            from tools.rendering.preview.local_delivery import ResidentDelivery
            resident=ResidentDelivery(out/'scene.json',scene,out/'resident')
            cleanup.callback(resident.close)
            result['resident_preview']={'conversion_seconds':resident.conversion_seconds,
                'process_to_ready_seconds':resident.startup_seconds,'ready':resident.initial,
                'first_frame':resident.render('baseline'),
                'warm_frames':[resident.render('warm_'+str(i)) for i in range(1,4)],
                'quality':'Reduced-material preview; not Cycles photographic quality',
                'construction_and_native_display_included':False}
        if edits:
            for test in example.edits:
                before={k:example.graph[k] for k in test['changes']}
                n0=counters['intrinsic_native_results'];v0=counters['intrinsic_native_validity_seconds']
                tick=time.perf_counter();receipt=example.graph.edit(test['changes']);construction=time.perf_counter()-tick
                delta=scene.update(example.graph,receipt)
                obs=test['verify'](example.graph) if callable(test.get('verify')) else {}
                row={'name':test['name'],'kind':test.get('kind','native_geometry'),'changes':test['changes'],'complete_native_edit_seconds':construction,
                     'transaction':receipt,'native_result_wrappers':counters['intrinsic_native_results']-n0,
                     'intrinsic_native_validity_seconds':counters['intrinsic_native_validity_seconds']-v0,
                     'display_delta':delta.receipt(),'native_and_display_seconds':construction+delta.elapsed_seconds,
                     'observations':obs}
                if resident:
                    row['resident_delivery']=resident.apply(delta)
                    row['preview']=resident.render(test['name'])
                    row['native_edit_through_preview_png_seconds']=(construction+delta.elapsed_seconds+
                        row['resident_delivery']['completed_packet_and_resident_update_seconds']+
                        row['preview']['request_through_completed_png_seconds'])
                if test.get('export',False):row['export']=deliver(example,scene,out/test['name'],step=step)
                result['edits'].append(row)
                restored=example.graph.edit(before);restored_delta=scene.update(example.graph,restored)
                if resident:resident.apply(restored_delta)
                write(out/'measurements.json',result)
                print(json.dumps({'model':name,'edit':test['name'],'native_seconds':construction,
                                  'display_delta_seconds':delta.elapsed_seconds}),flush=True)
        detail_target={'pen':'nib','brake':'gland.front.0'}.get(name)
        if detail_target in scene.scopes:
            before=scene.scopes[detail_target].policy
            refined=scene.refine(example.graph,detail_target,DetailPolicy(.005,.06))
            result['detail_refinement']={'feature':detail_target,'native_design_changed':False,
                'requested_chord_mm':.005,'native_display':refined.receipt(),
                'export':deliver(example,scene,out/'refined_detail',step=False)}
            scene.refine(example.graph,detail_target,before)
        if inspection and hasattr(module,'make_inspection'):
            for kind in getattr(module,'INSPECTIONS',('section',)):
                tick=time.perf_counter();view=module.make_inspection(kind=kind,base=example)
                construction=time.perf_counter()-tick
                view.materials={**getattr(module,'MATERIALS',{}),**example.materials,**view.materials}
                display=make_scene(view);delta=display.initialize(view.graph)
                delivery=deliver(view,display,out/('inspection_'+kind),step=step)
                result['inspections'].append({'name':kind,'source_native_construction_seconds':construction,
                                              'native_display':delta.receipt(),'export':delivery})
                write(out/'measurements.json',result)
        result['final_instrumentation']=serial(counters)
        result['source_unchanged_at_completion']=all(digest(ROOT/p)==h for p,h in source['files'].items())
        result['whole_job_seconds']=time.perf_counter()-wall
        write(out/'measurements.json',result)
    print(json.dumps({'model':name,'completed':True,'native_seconds':native_seconds,
                      'display_seconds':first.elapsed_seconds,'parts':export['component_occurrences'],
                      'job_seconds':result['whole_job_seconds']}),flush=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('models',nargs='+');p.add_argument('--no-edits',action='store_true')
    p.add_argument('--no-inspection',action='store_true');p.add_argument('--no-step',action='store_true')
    p.add_argument('--live-preview',action='store_true')
    p.add_argument('--output-root',type=Path,help='Separate requested output directory; preserves earlier deliveries')
    a=p.parse_args()
    for name in a.models:run(name,edits=not a.no_edits,inspection=not a.no_inspection,step=not a.no_step,live_preview=a.live_preview,output_root=a.output_root)
