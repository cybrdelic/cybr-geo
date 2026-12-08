"""Focused sharing/rebinding evidence using actual previously exported CAD arrays.

This synthetic display fixture repeats native washer geometry to exercise the
delivery layer. It is not an authored product or a unique-part CAD benchmark.
Run explicitly after building the optional Embree executable.
"""
from __future__ import annotations
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import struct
import subprocess
from types import SimpleNamespace,ModuleType
from time import perf_counter
import numpy as np
from cybrgeo.detail_scene import NativeResource,Instance,DetailPolicy
from .local_delivery import ResidentDelivery

ROOT=Path(__file__).resolve().parents[3]
BASE='ec9e66e70210e3665e778cbc6fdb1056344d2be7'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_arrays(path):
    scene=json.loads(path.read_text())
    record=next(r for r in scene['meshes'] if r['name']=='left.yoke/left.yoke.band_washer_left')
    other=next(r for r in scene['meshes'] if r['name']=='left.yoke/left.yoke.pivot_thrust_washer_0')
    with np.load(path.parent/record['archive'],allow_pickle=False) as a:
        v=a[record['vertices']].copy();t=a[record['triangles']].copy()
        w=a[other['vertices']].copy();u=a[other['triangles']].copy()
    resources=[NativeResource(i+1,None,DetailPolicy(),x,y,0.) for i,(x,y) in enumerate(((v,t),(w,u)))]
    return resources,{'scene_sha256':sha(path),'source_component':record['name'],
                     'replacement_component':other['name'],'triangles_per_definition':len(t)}


def fixture(out,count,resources,*,presentation=False):
    out.mkdir(parents=True,exist_ok=True);resource=resources[0]
    np.savez(out/'meshes.npz',v=resource.vertices,t=resource.triangles)
    instances=[];records=[]
    for i in range(count):
        matrix=np.eye(4);matrix[:3,3]=[0.,(i%64)*8.,(i//64)*8.]
        name=f'washer_{i:05d}';material='copper' if i%7==0 else 'steel'
        instances.append(Instance(name,resource,matrix,material,'fixture','washer','fixture',('fixture',)))
        records.append({'name':name,'archive':'meshes.npz','vertices':'v','triangles':'t',
                        'source_geometry':1,'material':material,'transform':matrix.tolist(),'group':'fixture'})
    shot={'camera':{'eye':[800.,180.,160.],'target':[0.,180.,160.],'up':[0,0,1],
                    'lens_mm':50.,'exposure':0},'fit':True,'frame_fill':.9,
          'studio':{'floor':False,'world_color':[1,1,1],'world_strength':.25,'lights':[]}}
    if presentation:shot['component_transforms']={instances[0].identity:{'translation':[1.25,2.5,3.75]}}
    scene={'units':'mm','materials':{'copper':{'color':[.6,.2,.08],'roughness':.25,'metallic':1},
           'steel':{'color':[.3,.4,.5],'roughness':.3,'metallic':.8}},'meshes':records,'shots':{'hero':shot}}
    path=out/'scene.json';path.write_text(json.dumps(scene))
    return path,SimpleNamespace(requested_instances=lambda:tuple(instances)),instances


def read_scene(path):
    with Path(path).open('rb') as f:
        def read(fmt):
            size=struct.calcsize(fmt);b=f.read(size);assert len(b)==size;return struct.unpack(fmt,b)
        assert f.read(8)==b'CYBRSCN1'
        nm,ng,ni,nl=read('<4I');environment=f.read(16);materials=f.read(nm*32)
        geometries={}
        for _ in range(ng):
            gid,revision,nv,nt=read('<QQII');vertices=f.read(nv*24);triangles=f.read(nt*16)
            geometries[gid]={'revision':revision,'nv':nv,'nt':nt,'vertices':vertices,'triangles':triangles}
        instances={}
        for _ in range(ni):
            iid,gid=read('<QQ');instances[iid]=(gid,read('<12f'))
        lights=f.read(nl*48);assert not f.read(1)
    return {'geometries':geometries,'instances':instances,'materials':materials,'environment':environment,'lights':lights}


def packet(path,definitions,updates):
    with path.open('wb') as f:
        f.write(b'CYBRREB1');f.write(struct.pack('<II',len(definitions),len(updates)))
        for gid,resource,material in definitions:
            v=np.asarray(resource.vertices,dtype='<f4')
            t=np.asarray(np.c_[resource.triangles,np.full(len(resource.triangles),material)],dtype='<u4')
            f.write(struct.pack('<QQII',gid,1,len(v),len(t)));f.write(v.tobytes());f.write(t.tobytes())
        for iid,gid,matrix in updates:
            f.write(struct.pack('<QQ',iid,gid));f.write(np.asarray(np.r_[matrix[:3,:3].T.ravel(),matrix[:3,3]],dtype='<f4').tobytes())


def rss(pid):
    fields={line.split(':')[0]:line.split(':')[1].strip() for line in Path(f'/proc/{pid}/status').read_text().splitlines() if ':' in line}
    return {name+'_bytes':int(fields[name].split()[0])*1024 for name in ('VmRSS','VmHWM')}


def old_adapter():
    source=subprocess.check_output(['git','show',BASE+':tools/rendering/preview/local_delivery.py'],cwd=ROOT,text=True)
    module=ModuleType('tools.rendering.preview.previous_local_delivery')
    module.__file__=str(Path(__file__).with_name('local_delivery.py'))
    module.__package__='tools.rendering.preview';exec(compile(source,module.__file__,'exec'),module.__dict__)
    return module.ResidentDelivery


def run(out,input_scene,sizes):
    out.mkdir(parents=True,exist_ok=True);resources,source=source_arrays(input_scene)
    path,native,items=fixture(out/'functional',40,resources,presentation=True)
    resident=ResidentDelivery(path,native,out/'functional/resident',width=320,height=240,spp=1)
    def save(label):
        p=resident.out/(label+'.cgs');resident.send('save_scene '+json.dumps(str(p)));return p,read_scene(p)
    checks=[]
    try:
        before_path,before=save('before');baseline=resident.render('baseline')
        assert len(before['geometries'])==2
        for i in range(40):
            stored=before['geometries'][before['instances'][i+1][0]]
            assert stored['vertices']==np.asarray(resources[0].vertices,dtype='<f4').tobytes()
        changed_matrix=items[0].matrix.copy();changed_matrix[1,3]+=1.
        edit=replace(items[0],resource=resources[1],matrix=changed_matrix)
        delta=lambda entries:SimpleNamespace(removed_instances=(),upserted_instances=tuple(entries))
        edit_receipt=resident.apply(delta([edit]));_,after=save('after')
        assert edit_receipt['geometry_resources_sent']==1 and edit_receipt['geometry_rebindings']==1
        assert len(after['geometries'])==3
        assert all(before['instances'][i]==after['instances'][i] for i in range(2,41))
        assert all(before['geometries'][i]==after['geometries'][i] for i in before['geometries'])
        new_id=after['instances'][1][0]
        assert after['geometries'][new_id]['vertices']==np.asarray(resources[1].vertices,dtype='<f4').tobytes()
        expected=changed_matrix.copy();expected[:3,3]+=[1.25,2.5,3.75]
        assert np.allclose(after['instances'][1][1],np.r_[expected[:3,:3].T.ravel(),expected[:3,3]])
        checks.append('One changed instance preserves39 siblings, old normals/materials and presentation transform')
        edited=resident.render('edited')
        restore_receipt=resident.apply(delta([items[0]]));_,restored=save('restored')
        assert restore_receipt['geometry_resources_sent']==0 and restore_receipt['cached_resources_reused']==1
        assert restored['instances']==before['instances']
        restored_frame=resident.render('restored')
        assert restored_frame['png_sha256']==baseline['png_sha256']
        checks.append('Restore reuses original geometry with zero upload and byte-identical rendered PNG')
        # Several malformed mixed transactions must fail before any publication.
        failures=[];before_error,_=save('before_error');unchanged=sha(before_error)
        mat=resident.records[items[0].identity]['material_id'];identity=np.eye(4)
        invalids=[('unknown_instance',[(99,resources[1],mat)],[(1,99,identity),(99999,1,identity)]),
                  ('unknown_geometry',[],[(1,2,identity),(2,99999,identity)]),
                  ('duplicate_instance',[],[(1,1,identity),(1,2,identity)]),
                  ('too_many_rebindings',[],[(i,before['instances'][i][0]%2+1,identity) for i in range(1,34)])]
        bad=identity.copy();bad[0,0]=2.
        invalids.append(('invalid_transform',[],[(1,2,identity),(2,1,bad)]))
        bad_vertices=resources[1].vertices.copy();bad_vertices[0,0]=np.nan
        invalids.append(('invalid_geometry',[(99,replace(resources[1],vertices=bad_vertices),mat)],[(1,99,identity)]))
        for label,definitions,updates in invalids:
            q=resident.out/(label+'.bin');packet(q,definitions,updates)
            revision=resident.send('clear')['scene_revision']
            try:resident.send('instance_group '+json.dumps(str(q)))
            except RuntimeError as error:failures.append({'case':label,'response':str(error)})
            else:raise AssertionError(label)
            observed,_=save('after_'+label)
            assert sha(observed)==unchanged
            assert resident.send('clear')['scene_revision']==revision
        checks.append('Six rejected mixed packets preserve exact scene bytes, revision and continued resident operation')
        # Two independent bindings from a shared prototype, then swapped back,
        # exercise O(1) reverse-membership maintenance and its swapped tail slot.
        pair=[replace(items[0],resource=resources[1]),replace(items[7],resource=resources[1])]
        pair_receipt=resident.apply(delta(pair));resident.apply(delta([items[7]]));resident.apply(delta([items[0]]))
        _,end=save('membership_restored');assert end['instances']==before['instances']
        checks.append('Shared-target and swapped-tail membership remain correct across partial restores')
        budget=resident.max_cached_bytes;resident.max_cached_bytes=resident.cached_geometry_bytes
        unseen=replace(resources[1],identity=100,vertices=resources[1].vertices.copy())
        try:resident.apply(delta([replace(items[1],resource=unseen)]))
        except ValueError:pass
        else:raise AssertionError('Unbounded retained resource cache')
        resident.max_cached_bytes=budget
        checks.append('Explicit retained payload budget rejects an uncached variant before publication')
        functional={'all_passed':True,'checks':checks,'edit':edit_receipt,'restore':restore_receipt,
                    'shared_pair':pair_receipt,'rejected_packets':failures,
                    'baseline_render':baseline,'edited_render':edited,'restored_render':restored_frame}
    finally:resident.close()
    previous=old_adapter();scaling=[]
    for count in sizes:
        path,native,items=fixture(out/f'scale_{count}',count,resources)
        row={'instances':count}
        for name,adapter in [('previous_per_instance',previous),('shared_rebinding',ResidentDelivery)]:
            started=perf_counter();r=adapter(path,native,out/f'scale_{count}'/name,width=320,height=240,spp=1)
            try:
                memory=rss(r.process.pid)
                d=SimpleNamespace(removed_instances=(),upserted_instances=(replace(items[0],resource=resources[1]),))
                local=r.apply(d);restore=r.apply(SimpleNamespace(removed_instances=(),upserted_instances=(items[0],)))
                conversion=json.loads((r.out/'conversion_receipt.json').read_text())
                row[name]={'conversion_seconds':r.conversion_seconds,'process_to_ready_seconds':r.startup_seconds,
                    'native_unique_meshes':conversion['native_unique_meshes'],
                    'native_unique_triangles':conversion['native_unique_triangles'],
                    'initial_scene_bytes':(r.out/'native_preview.cgs').stat().st_size,
                    **memory,'one_instance_edit':local,'restore':restore}
            finally:r.close()
        scaling.append(row)
    files=['local_delivery.py','renderer.hpp','renderer_embree.cpp','render_main.cpp']
    result={'schema':'cybrgeo.shared_resident_delivery.v1','source_native_arrays':source,
            'functional':functional,'scaling':scaling,
            'comparison':'Old adapter source at ec9e66e against current adapter; both execute the same current Embree binary/transport. Synthetic repeated actual-native washer display, no CAD construction benchmark.',
            'source_sha256':{f:sha(Path(__file__).with_name(f)) for f in files},
            'binary_sha256':sha(Path(__file__).with_name('cybr_render_embree')),
            'scope':'Shared display payload and resident renderer initialization/update only. Timings are local observations, not machine-independent guarantees.'}
    (out/'results.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=ROOT/'build/constructive/shared_delivery')
    parser.add_argument('--source',type=Path,default=ROOT/'build/constructive/headphones/scene.json')
    parser.add_argument('--sizes',type=int,nargs='+',default=[128,512,2048]);args=parser.parse_args()
    result=run(args.output,args.source,args.sizes)
    print(json.dumps({'all_passed':result['functional']['all_passed'],'checks':result['functional']['checks'],
        'scaling':result['scaling'],'output':str(args.output/'results.json')},indent=2))
