"""Run explicit Cycles studio views from an exported native scene."""
from pathlib import Path
import argparse
import json
import os
import subprocess
import sys
import time

if __package__:
    from .view_overrides import load_view_overrides
else:
    from view_overrides import load_view_overrides


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--shots',nargs='+')
    parser.add_argument('--view-overrides',type=Path,help='Presentation-only JSON patches keyed by existing shot names')
    parser.add_argument('--width',type=int,default=1600)
    parser.add_argument('--height',type=int,default=1200)
    parser.add_argument('--samples',type=int,default=32)
    parser.add_argument('--threads',type=int,default=8)
    parser.add_argument('--clay',action='store_true',help='Neutral material override for structural inspection')
    parser.add_argument('--blender',default='blender')
    parser.add_argument('--oidn-root',type=Path,default=Path(__file__).parent/'oidn_runtime')
    args=parser.parse_args()
    if min(args.width,args.height,args.samples,args.threads)<1:
        parser.error('Dimensions, samples and threads must be positive')
    scene=args.scene.resolve();manifest=json.loads(scene.read_text())
    shots=args.shots or list(manifest['shots'])
    if any(name not in manifest['shots'] for name in shots):
        parser.error('A requested shot is not declared in the native scene')
    try:
        _,override_info=load_view_overrides(args.view_overrides,manifest['shots'])
    except (OSError,ValueError) as error:
        parser.error(str(error))
    output=(args.output or scene.parent/'renders').resolve();output.mkdir(parents=True,exist_ok=True)
    command=[args.blender,'--background','--factory-startup','-t',str(args.threads),
        '--python',str(Path(__file__).parent/'cycles/render_examples.py'),'--',
        '--scene',str(scene),'--output',str(output),'--shots',*shots,
        '--width',str(args.width),'--height',str(args.height),'--samples',str(args.samples),
        '--threads',str(args.threads)]
    if args.clay:command.append('--clay')
    if override_info:command.extend(('--view-overrides',override_info['path']))
    env=dict(os.environ,CYBR_RENDER_PYTHON=sys.executable,CYBR_OIDN_ROOT=str(args.oidn_root.resolve()))
    started=time.perf_counter()
    with (output/'blender.log').open('w') as log:
        subprocess.run(command,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    completed=time.perf_counter()-started
    for shot in shots:
        shot_receipt=output/(shot+'.json')
        if not shot_receipt.is_file():raise RuntimeError('Missing completed render receipt: '+shot)
        if override_info and json.loads(shot_receipt.read_text()).get('view_overrides',{}).get('sha256')!=override_info['sha256']:
            raise RuntimeError('Renderer used a different view override file: '+shot)
    receipt={'scene':str(scene),'shots':shots,'subprocess_wall_seconds':completed,'command':command,
             'material_mode':'neutral_clay' if args.clay else 'authored_materials'}
    if override_info:receipt['view_overrides']=override_info
    (output/'studio_job.json').write_text(json.dumps(receipt,indent=2)+'\n')
    print(json.dumps(receipt,indent=2))


if __name__=='__main__':main()
