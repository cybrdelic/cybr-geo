"""Actual Cycles render of native CYBR triangles, with semantic finishes.

No product geometry, bevel modifier, imported asset or generated image is added.
The photographic floor and area emitters belong to the presentation scene.
"""
from pathlib import Path
import argparse
import hashlib
import json
import os
import sys
import time
import bpy
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import cad_render_base as base
sys.path.insert(0,str(HERE.parent))
from view_overrides import load_view_overrides,apply_view_override

original_material=base.material


def material(name,definition,**kwargs):
    mat,receipt=original_material(name,definition,**kwargs)
    if 'sheen' in definition:
        bsdf=mat.node_tree.nodes.get('Principled BSDF')
        socket=bsdf.inputs.get('Sheen Weight')
        if socket is None:
            raise ValueError('This Blender version does not provide the requested material sheen input')
        socket.default_value=float(definition['sheen'])
        receipt['sheen_weight']=float(definition['sheen'])
    if definition.get('finish')=='wood':
        tree=mat.node_tree;bsdf=tree.nodes.get('Principled BSDF')
        bsdf.inputs['Specular IOR Level'].default_value=.16
        bsdf.inputs['Coat Weight'].default_value=0.
        tex=tree.nodes.new('ShaderNodeTexCoord')
        scale=tree.nodes.new('ShaderNodeVectorMath');scale.operation='MULTIPLY'
        scale.inputs[1].default_value=definition.get('grain_scale',[10,10,.7])
        tree.links.new(tex.outputs['Generated'],scale.inputs[0])
        grain=tree.nodes.new('ShaderNodeTexNoise');grain.inputs['Scale'].default_value=6.
        grain.inputs['Detail'].default_value=3.;grain.inputs['Roughness'].default_value=.68
        tree.links.new(scale.outputs['Vector'],grain.inputs['Vector'])
        ramp=tree.nodes.new('ShaderNodeValToRGB')
        ramp.color_ramp.elements[0].position=.25
        ramp.color_ramp.elements[0].color=(*definition['grain_dark'],1.)
        ramp.color_ramp.elements[1].position=.76
        ramp.color_ramp.elements[1].color=(*definition['color'],1.)
        tree.links.new(grain.outputs['Fac'],ramp.inputs[0]);tree.links.new(ramp.outputs['Color'],bsdf.inputs['Base Color'])
        bump=tree.nodes.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.13
        bump.inputs['Distance'].default_value=.000025
        tree.links.new(grain.outputs['Fac'],bump.inputs['Height']);tree.links.new(bump.outputs['Normal'],bsdf.inputs['Normal'])
        receipt['appearance_only']={'type':'procedural wood grain','bump_m':.000025,'changes_geometry':False}
    return mat,receipt


def main():
    p=argparse.ArgumentParser();p.add_argument('--scene',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--shots',nargs='+');p.add_argument('--samples',type=int,default=32);p.add_argument('--width',type=int,default=1600)
    p.add_argument('--view-overrides',type=Path,help='Presentation-only JSON patches keyed by existing shot names')
    p.add_argument('--height',type=int,default=1400);p.add_argument('--threads',type=int,default=8);p.add_argument('--save-blend',action='store_true')
    p.add_argument('--quick',action='store_true')
    p.add_argument('--clay',action='store_true')
    argv=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
    args=p.parse_args(argv);args.scene=args.scene.resolve();args.output=args.output.resolve();args.output.mkdir(parents=True,exist_ok=True)
    args.threshold=.025;args.seed=83;args.no_microtexture=False
    python = os.environ.get('CYBR_RENDER_PYTHON')
    if not python:raise ValueError('Set CYBR_RENDER_PYTHON to the Python interpreter with NumPy and OIDN; the studio wrapper configures it automatically')
    args.python=Path(python)
    args.oidn_root=Path(os.environ.get('CYBR_OIDN_ROOT',str(HERE.parent/'oidn_runtime')));args.keep_buffers=False
    base.material=material
    start=time.perf_counter();scene_bytes=args.scene.read_bytes();manifest=json.loads(scene_bytes)
    source_scene_sha256=hashlib.sha256(scene_bytes).hexdigest()
    overrides,override_info=load_view_overrides(args.view_overrides,manifest['shots'])
    scene=base.setup_scene(args)
    if args.clay:
        manifest['materials']={name:{'color':[.42,.45,.48],'roughness':.6,'metallic':0.}
                               for name in manifest['materials']}
    scene.cycles.max_bounces=10;scene.cycles.diffuse_bounces=3;scene.cycles.glossy_bounces=4;scene.cycles.transmission_bounces=8
    scene.cycles.use_denoising=False
    loader=base.GeometryLoader(scene,manifest,args.scene.parent,args).load()
    load_seconds=time.perf_counter()-start
    records=[]
    for name in args.shots or manifest['shots']:
        patch=overrides.get(name,{})
        shot=apply_view_override(manifest['shots'][name],patch);tick=time.perf_counter()
        visible,transforms=loader.pose(shot)
        camera,target,low,high=base.place_camera(scene,shot,visible,loader.unit)
        scene.camera.data.clip_end=max(scene.camera.data.clip_end,float(max(high-low))*500.)
        lights=base.light_studio(scene,shot,target,low,high)
        scene.render.resolution_x=args.width;scene.render.resolution_y=args.height
        scene.cycles.samples=args.samples;scene.cycles.adaptive_min_samples=min(16,args.samples)
        scene.render.image_settings.file_format='PNG';scene.render.image_settings.color_mode='RGB'
        output=args.output/(name+'.png');scene.render.filepath=str(args.output/(name+'_raw.png'))
        prep=time.perf_counter()-tick;render_start=time.perf_counter()
        bpy.ops.render.render(write_still=True)
        work=args.output/(name+'_work');work.mkdir(exist_ok=True)
        raw=work/'raw.exr'
        scene.render.image_settings.file_format='OPEN_EXR';scene.render.image_settings.color_depth='32'
        bpy.data.images['Render Result'].save_render(str(raw),scene=scene)
        denoise_receipt=base.denoise(scene,raw,output,work,args)
        finish=time.perf_counter()-render_start
        if args.save_blend and not records:
            bpy.ops.wm.save_as_mainfile(filepath=str(args.output/(args.scene.parent.name+'.blend')),compress=True)
        receipt={'shot':name,'resolution':[args.width,args.height],'samples_max':args.samples,
                 'device':'CPU','renderer':'Blender Cycles '+bpy.app.version_string,'threads':args.threads,
                 'setup_seconds':prep,'actual_trace_denoise_and_png_seconds':finish,'geometry_load_seconds':load_seconds,
                 'camera':camera,'lights':lights,'component_count':len(visible),'presentation_transforms':transforms,
                 'new_product_geometry':0,'geometry_modifiers':[],'source_scene_sha256':source_scene_sha256,
                 'source_geometry_archives':{os.path.relpath(path,args.scene.parent):value for path,value in loader.hashes.items()},
                 'renderer_source_sha256':base.digest(__file__),
                 'renderer_base_source_sha256':base.digest(base.__file__),
                 'geometry_delivery':loader.mesh_reuse_receipt,
                 'image_sha256':base.digest(output),'denoising':denoise_receipt,
                 'material_scope':('Neutral clay override for structural inspection' if args.clay else
                                   'Explicit semantic material roles; procedural grain is appearance only'),
                 'material_mode':'neutral_clay' if args.clay else 'authored_materials'}
        if override_info:
            receipt['view_overrides']={**override_info,'shot_patch':patch}
            receipt['effective_shot']=shot
        base.write_json(args.output/(name+'.json'),receipt);records.append(receipt)
        print('CYBR_RENDER '+json.dumps(receipt),flush=True)
    base.write_json(args.output/'batch.json',{'total_seconds':time.perf_counter()-start,'geometry_load_seconds':load_seconds,'shots':records})


if __name__=='__main__':main()
