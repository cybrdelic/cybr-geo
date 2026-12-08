"""Render native-derived product geometry through a resident CPU path tracer.

This is an explicitly reduced-material preview, not a Cycles quality claim.
It preserves native arrays and declared poses, uses real mesh intersection,
area-light shadow rays and GGX multibounce transport, and measures PNG completion.
"""
from pathlib import Path
import argparse
import hashlib
import itertools
import json
import math
import queue
import re
import statistics
import struct
import subprocess
import threading
import time

import numpy as np
from PIL import Image

HERE=Path(__file__).resolve().parent


def sha(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def unit(v):
    v=np.asarray(v,dtype=float);return v/np.linalg.norm(v)


def selected(record,shot):
    name=record['name']
    return (shot.get('include') is None or name in shot['include']) and name not in shot.get('exclude',[]) \
      and (shot.get('include_patterns') is None or any(re.search(p,name)for p in shot['include_patterns'])) \
      and not any(re.search(p,name)for p in shot.get('exclude_patterns',[]))


def prepare(scene_path,shot_name,out,width,height,*,share_geometry=True):
    scene_path=Path(scene_path).resolve();out.mkdir(parents=True,exist_ok=True)
    source=json.loads(scene_path.read_text());shot=source['shots'][shot_name]
    if source.get('units')!='mm':raise ValueError('Native preview requires explicit mm source units')
    materials=source.get('materials',{});matnames=sorted(materials);matids={n:i for i,n in enumerate(matnames)}
    packed=[];approximations=[]
    for name in matnames:
        m=materials[name];color=m.get('color',[.3,.3,.3])[:3]
        packed.append((*color,max(.025,min(1.,m.get('roughness',.3))),m.get('metallic',0.),*m.get('emission',[0.,0.,0.])))
        omitted={k:m[k]for k in ('transmission','ior','anisotropy','watch_finish','coat','microtexture','sheen','finish','grain_scale','grain_dark')if m.get(k)}
        if omitted:approximations.append({'material':name,'unsupported_in_preview':omitted})
    arrays={};geometries=[];instances=[];corners=[];source_ids=[];cache={};source_hashes={}
    for record in source['meshes']:
        if not selected(record,shot):continue
        archive=(scene_path.parent/record['archive']).resolve()
        if archive not in arrays:
            arrays[archive]=np.load(archive,allow_pickle=False);source_hashes[str(archive)]=sha(archive)
        data=arrays[archive]
        def read(key):
            value=record.get(key)
            return np.asarray(data[value] if isinstance(value,str) else value) if value is not None else None
        vertices=read('vertices');normals=read('normals');triangles=read('triangles')
        if normals is None and vertices.shape[1]==6:normals=vertices[:,3:]
        vertices=vertices[:,:3]
        if normals is None:raise ValueError('Preview requires the native export normals')
        material=matids[record['material']]
        key=(str(archive),str(record['vertices']),str(record['triangles']),str(record.get('normals')),material)
        if not share_geometry:key=(*key,record['name'])
        if key not in cache:
            geometry_id=len(geometries)+1;cache[key]=geometry_id
            vn=np.asarray(np.column_stack((vertices,normals)),dtype='<f4')
            tm=np.asarray(np.column_stack((triangles,np.full(len(triangles),material))),dtype='<u4')
            geometries.append((geometry_id,vn,tm))
        transform=np.asarray(record.get('transform',np.eye(4)),dtype=float)
        delta=shot.get('component_transforms',{}).get(record['name'],{})
        display=np.asarray(delta.get('matrix',np.eye(4)),dtype=float)
        if 'translation' in delta:display[:3,3]=delta['translation']
        transform=display@transform
        instances.append((len(instances)+1,cache[key],transform))
        local=np.array(list(itertools.product(*zip(vertices.min(axis=0),vertices.max(axis=0)))))
        corners.append(local@transform[:3,:3].T+transform[:3,3])
        source_ids.append({'name':record['name'],'instance_id':len(instances),'geometry_id':cache[key],
                           'source_geometry':record.get('source_geometry'),'material':record['material'],'material_id':material,
                           'native_triangles':len(triangles),'source_transform':record.get('transform'),
                           'display_delta':delta})
    for archive in arrays.values():archive.close()
    corners=np.concatenate(corners);low=corners.min(axis=0);high=corners.max(axis=0)
    cfg=shot.get('camera',{});target=np.asarray(cfg.get('target',(low+high)/2),dtype=float)
    eye=np.asarray(cfg.get('eye',[42,-58,76]),dtype=float)
    direction=unit(eye-target);preferred_up=unit(cfg.get('up',[0,0,1]))
    right=unit(np.cross(preferred_up,direction));up=np.cross(direction,right)
    lens=float(cfg.get('lens_mm',74.));tangent_h=18./lens;tangent_v=tangent_h*height/width
    if shot.get('fit',True):
        if shot.get('center_visible',True):target=(low+high)/2
        relative=corners-target;depth=relative@direction;margin=float(shot.get('frame_fill',.82))
        distance=max(np.max(abs(relative@right)/(tangent_h*margin)+depth),np.max(abs(relative@up)/(tangent_v*margin)+depth))
        eye=target+direction*distance
    vertical_fov=math.degrees(2*math.atan(tangent_v));span=float(max(high-low))
    style=shot.get('studio',{});environment=np.array(style.get('world_color',[.7,.75,.82]))*style.get('world_strength',.18)
    lights=[]
    for light in style.get('lights',[]):
        rx,uy,bz=light['offset'];center=target+span*(rx*right+uy*up+bz*direction)
        normal=unit(target-center)
        # Rectangles face the same target as the Cycles lights. Their roll is
        # explicitly recorded; camera and geometry remain exact source values.
        light_right=unit(np.cross([0.,0.,1.],normal)) if abs(normal[2])<.999 else np.array([1.,0.,0.])
        light_up=np.cross(normal,light_right)
        sx,sy=light['size'];half_u=light_right*sx*span*.5;half_v=light_up*sy*span*.5
        radiance=np.array(light.get('color',[1.,1.,1.]))*light['watts_at_1m_span']/(math.pi*sx*sy)
        lights.append((center,half_u,half_v,radiance))
    if style.get('floor',True):
        z=float(style.get('floor_z_m',low[2]*.001-max(.0001,span*.001*.001)))*1000.
        half=max(3000.,span*200.)/2.;center=(low+high)/2
        positions=np.array([[center[0]-half,center[1]-half,z],[center[0]+half,center[1]-half,z],
                            [center[0]+half,center[1]+half,z],[center[0]-half,center[1]+half,z]])
        material=len(packed);packed.append((*style.get('floor_color',[.17,.18,.20]),.56,0.,0.,0.,0.))
        gid=len(geometries)+1
        geometries.append((gid,np.asarray(np.c_[positions,np.tile([0,0,1],(4,1))],dtype='<f4'),
                           np.asarray([[0,1,2,material],[0,2,3,material]],dtype='<u4')))
        instances.append((len(instances)+1,gid,np.eye(4)))
    path=out/'native_preview.cgs'
    with path.open('wb')as f:
        f.write(b'CYBRSCN1');f.write(struct.pack('<4I',len(packed),len(geometries),len(instances),len(lights)))
        f.write(struct.pack('<4f',*environment,1.))
        for material in packed:f.write(struct.pack('<8f',*material))
        for gid,vn,tm in geometries:
            f.write(struct.pack('<QQII',gid,1,len(vn),len(tm)));f.write(vn.tobytes());f.write(tm.tobytes())
        for iid,gid,t in instances:
            f.write(struct.pack('<QQ',iid,gid));f.write(np.asarray(np.r_[t[:3,:3].T.ravel(),t[:3,3]],dtype='<f4').tobytes())
        for light in lights:f.write(np.asarray(np.concatenate(light),dtype='<f4').tobytes())
    camera={'eye':eye.tolist(),'target':target.tolist(),'up':up.tolist(),'vertical_fov_degrees':vertical_fov,
            'exposure_scale':2**float(cfg.get('exposure',shot.get('exposure',0.))),'lens_mm':lens}
    receipt={'schema':'cybrgeo.native_product_preview_conversion.v1','source_scene':str(scene_path),
       'source_scene_sha256':sha(scene_path),'source_arrays_sha256':source_hashes,'output_scene':str(path),
       'output_sha256':sha(path),'camera':camera,'resolution':[width,height],
       'native_component_count':len(source_ids),'native_component_records':source_ids,
       'native_unique_meshes':len(geometries)-int(style.get('floor',True)),
       'native_unique_triangles':sum(len(x[2])for x in geometries)-2*int(style.get('floor',True)),
       'geometry_sharing':share_geometry,
       'studio_floor_is_product':False,'product_geometry_created':0,
       'analytic_area_lights_visible_to_primary_camera':False,
       'material_approximations':approximations,
       'preview_scope':'GGX RGB metals/diffuse, area-light shadows, multibounce transport. Refraction, anisotropy and microfinish are omitted, not claimed equivalent to Cycles.',
       'light_roll_policy':'Explicit target-facing rectangles with world-Z vertical roll; camera and native source geometry are shared with the reference.',
       'units':'mm','ray_offset_mm':.0001}
    (out/'conversion_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    reference=json.loads(json.dumps(source))
    for record in reference['meshes']:record['archive']=str((scene_path.parent/record['archive']).resolve())
    refshot=reference['shots'][shot_name];refshot['fit']=False
    refshot['camera'].update({'eye':camera['eye'],'target':camera['target'],'up':camera['up']})
    refshot['resolution']=[width,height]
    reference['shots']={shot_name:refshot}
    (out/'cycles_reference_scene.json').write_text(json.dumps(reference,indent=2)+'\n')
    return path,camera,receipt


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scene',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--shot',default='hero')
    p.add_argument('--width',type=int,default=1024);p.add_argument('--height',type=int,default=1024)
    p.add_argument('--spp',type=int,default=4);p.add_argument('--repeats',type=int,default=3)
    p.add_argument('--threads',type=int,default=8);p.add_argument('--bounces',type=int,default=4)
    p.add_argument('--denoise',type=int,default=2);p.add_argument('--prepare-only',action='store_true')
    args=p.parse_args();args.output=args.output.resolve()
    conversion_begin=time.perf_counter();scene,camera,conversion=prepare(args.scene,args.shot,args.output,args.width,args.height)
    conversion_seconds=time.perf_counter()-conversion_begin
    if args.prepare_only:
        print(json.dumps({'prepared':str(scene),'conversion_seconds':conversion_seconds}));return
    started=time.perf_counter();responses=queue.Queue();log=(args.output/'renderer.stderr.log').open('w')
    command=[str(HERE/'cybr_render_embree'),'--scene',str(scene),'--threads',str(args.threads)]
    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1)
    def reader():
        for line in process.stdout:
            try:responses.put(json.loads(line))
            except Exception:responses.put({'error':'Unrecognized renderer output','line':line})
    thread=threading.Thread(target=reader,daemon=True);thread.start()
    def receive():
        r=responses.get(timeout=55.)
        if r.get('event')=='request_error' or 'error'in r:raise RuntimeError(r)
        return r
    def send(line):
        process.stdin.write(line+'\n');process.stdin.flush();return receive()
    initial=receive();startup=time.perf_counter()-started
    cam='camera '+' '.join(str(v)for v in [*camera['eye'],*camera['target'],*camera['up'],camera['vertical_fov_degrees'],camera['exposure_scale']])
    shots=[]
    try:
        send(cam)
        for i in range(args.repeats+1):
            output=args.output/('first.png'if i==0 else f'warm_{i:02d}.png');t=time.perf_counter()
            result=send(f'render {json.dumps(str(output))} {args.width} {args.height} {args.spp} {args.bounces} {args.denoise} 19 0 0')
            if i==0:first_png_from_process_start_seconds=time.perf_counter()-started
            result.update({'pipe_request_to_completed_png_ms':(time.perf_counter()-t)*1000.,'first_render':i==0,
                           'png_sha256':sha(output),'quality_label':'Reduced-material path-traced preview'})
            shots.append(result)
        send('light_scale 0');black=args.output/'emitter_off.png'
        control=send(f'render {json.dumps(str(black))} {args.width} {args.height} 1 {args.bounces} 0 19 0 0')
        with Image.open(black)as im:maximum=int(np.asarray(im).max())
        control.update({'all_rgb_black':maximum==0,'maximum_rgb8':maximum,'png_sha256':sha(black)})
        send('light_scale 1')
    finally:
        process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=5.);log.close()
    result={'schema':'cybrgeo.native_product_resident_preview.v1','quality':'Reduced-material CPU path-traced preview, not Cycles photographic quality',
       'command':command,'conversion_seconds':conversion_seconds,'cold_process_to_ready_seconds':startup,
       'cold_process_through_first_png_seconds':first_png_from_process_start_seconds,
       'renderer_executable_sha256':sha(HERE/'cybr_render_embree'),
       'renderer_source_sha256':{name:sha(HERE/name) for name in ('renderer_embree.cpp','renderer.hpp','render_main.cpp')},
       'total_observation_seconds':time.perf_counter()-started,'initial':initial,'shots':shots,'emitter_off_control':control,
       'warm_median_request_to_png_ms':statistics.median(x['pipe_request_to_completed_png_ms']for x in shots[1:]),
       'all_warm_under_one_second':all(x['pipe_request_to_completed_png_ms'] < 1000. for x in shots[1:]),
       'resolution':[args.width,args.height],'samples_per_pixel':args.spp,'bounces':args.bounces,
       'spatial_filter_iterations':args.denoise,'geometry_arrays_preserved':True,'gpu_executed':False,
       'native_construction_included':False,'material_scope':conversion['preview_scope']}
    (args.output/'preview_receipt.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items()if k not in ('initial','shots','emitter_off_control','command')},indent=2))


if __name__=='__main__':main()
