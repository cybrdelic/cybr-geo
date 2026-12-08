"""Finite Blender loader fixture; no native CAD construction or image render.

Run with the ordinary Python interpreter. A single small Blender process loads
synthetic arrays twice: the old fresh-mesh behavior and exact-key mesh reuse.
The resulting receipt is development evidence, not a product benchmark.
"""
import time
SCRIPT_STARTED_NS = time.monotonic_ns()

import argparse
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def fixture(output):
    import bpy
    import numpy as np
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import cad_render_base as base

    checks = []

    def check(name, passed):
        if not passed:
            raise AssertionError(name)
        checks.append(name)

    def snapshot(loader):
        objects = {}
        for name, obj in loader.objects.items():
            mesh = obj.data
            vertices = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
            mesh.vertices.foreach_get('co', vertices)
            loops = np.empty(len(mesh.loops), dtype=np.int32)
            mesh.loops.foreach_get('vertex_index', loops)
            smooth = np.empty(len(mesh.polygons), dtype=bool)
            mesh.polygons.foreach_get('use_smooth', smooth)
            normals = np.empty(len(mesh.corner_normals) * 3, dtype=np.float32)
            mesh.corner_normals.foreach_get('vector', normals)
            uv_layers = {}
            for layer in mesh.uv_layers:
                uv = np.empty(len(layer.data) * 2, dtype=np.float32)
                layer.data.foreach_get('uv', uv)
                uv_layers[layer.name] = uv.tolist()
            objects[name] = {
                'vertices': vertices.tolist(), 'loops': loops.tolist(),
                'smooth': smooth.tolist(), 'corner_normals': normals.tolist(),
                'custom_normals': bool(mesh.has_custom_normals), 'uv_layers': uv_layers,
                'matrix': [list(row) for row in obj.matrix_world],
                'hidden': bool(obj.hide_render),
                'materials': [{'link': slot.link, 'material': slot.material.name}
                              for slot in obj.material_slots],
            }
        return objects

    with tempfile.TemporaryDirectory(prefix='cybr_exact_mesh_fixture_') as temporary:
        folder = Path(temporary)
        vertices = np.array([[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 0]], dtype=np.float32)
        triangles = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32)
        normals = np.tile([0., 0., 1.], (4, 1)).astype(np.float32)
        alternate_normals = np.tile([0., .6, .8], (4, 1)).astype(np.float32)
        uv = vertices[:, :2] / 10
        np.savez(folder / 'mesh.npz', v=vertices, t=triangles, n=normals,
                 n2=alternate_normals, uv=uv, uv2=1-uv)
        np.savez(folder / 'other.npz', v=vertices * 2, t=triangles, n=normals, uv=uv)
        archive_hashes = {name: digest(folder / name) for name in ('mesh.npz', 'other.npz')}

        def record(name, translation=0., **fields):
            transform = np.eye(4)
            transform[0, 3] = translation
            result = {'name': name, 'archive': 'mesh.npz', 'vertices': 'v', 'triangles': 't',
                      'normals': 'n', 'uv': 'uv', 'material': 'red',
                      'transform': transform.tolist(), 'authority': {'fixture_member': name}}
            result.update(fields)
            return result

        projection = {'space': 'local', 'origin_mm': [0., 0., 0.],
                      'u_axis': [1., 0., 0.], 'v_axis': [0., 1., 0.],
                      'width_mm': 10., 'height_mm': 10.}
        world_projection = {**projection, 'space': 'world'}
        records = [
            record('base_red'), record('base_blue', 20., material='blue'),
            record('path_alias', 30., archive='./mesh.npz'),
            record('separate_archive', archive='other.npz'),
            record('other_normals', normals='n2'), record('other_uv', uv='uv2'),
            record('flat', normals=None, normal_policy='flat'),
            record('smooth', normals=None, normal_policy='smooth'),
            record('local_uv_0', uv=None, uv_projection=projection),
            record('local_uv_1', 10., uv=None, uv_projection=projection),
            record('world_uv_0', uv=None, uv_projection=world_projection),
            record('world_uv_1', 10., uv=None, uv_projection=world_projection),
            record('inline_0', vertices=np.column_stack((vertices, normals)).tolist(),
                   triangles=triangles.tolist(), normals=None, uv=None),
            record('inline_1', vertices=np.column_stack((vertices, normals)).tolist(),
                   triangles=triangles.tolist(), normals=None, uv=None),
        ]
        # Exercise an ordinary object rotation without changing the shared data.
        records[2]['transform'] = [[0., -1., 0., 30.], [1., 0., 0., 0.],
                                   [0., 0., 1., 0.], [0., 0., 0., 1.]]
        manifest = {'units': 'mm', 'meshes': records, 'materials': {
            'red': {'color': [.7, .05, .04], 'roughness': .4},
            'blue': {'color': [.04, .06, .7], 'roughness': .6}}}
        original_manifest = deepcopy(manifest)
        shot = {'exclude': ['flat'],
                'component_transforms': {'base_blue': {'translation': [0., 7., 0.]}}}

        def load(reuse):
            bpy.ops.wm.read_factory_settings(use_empty=True)
            loader = base.GeometryLoader(bpy.context.scene, manifest, folder,
                                         SimpleNamespace(no_microtexture=True))
            if not reuse:
                # A cache miss for every record reproduces the former loop.
                loader._mesh_cache_key = lambda record: None
            loader.load()
            before = snapshot(loader)
            identities = {name: obj.data.as_pointer() for name, obj in loader.objects.items()}
            visible, poses = loader.pose(shot)
            after = snapshot(loader)
            return {'before': before, 'after': after, 'identities': identities,
                    'records': deepcopy(loader.records), 'reuse': deepcopy(loader.mesh_reuse_receipt),
                    'visible': [obj.name for obj in visible], 'poses': poses,
                    'archives_closed': not loader.archives}

        original = load(False)
        reused = load(True)
        same = lambda a, b: reused['identities'][a] == reused['identities'][b]
        check('uncached reference creates 14 independent mesh datablocks', original['reuse']['created_meshes'] == 14)
        check('reuse creates 11 meshes for 14 instances', reused['reuse']['created_meshes'] == 11 and reused['reuse']['reused_occurrences'] == 3)
        check('exact array identities share across material/placement/path aliases', same('base_red', 'base_blue') and same('base_red', 'path_alias'))
        check('separate archive identities remain separate', not same('base_red', 'separate_archive'))
        check('different native normal selectors remain separate', not same('base_red', 'other_normals'))
        check('different explicit UV selectors remain separate', not same('base_red', 'other_uv'))
        check('different normal policies remain separate', not same('flat', 'smooth'))
        check('local UV projection shares across placements', same('local_uv_0', 'local_uv_1'))
        check('world UV projection remains instance-dependent', not same('world_uv_0', 'world_uv_1') and reused['before']['world_uv_0']['uv_layers'] != reused['before']['world_uv_1']['uv_layers'])
        check('inline arrays retain independent mesh path', not same('inline_0', 'inline_1'))
        check('positions/topology/normals/UV/materials/placements match uncached reference', original['before'] == reused['before'])
        check('posed geometry and visibility match uncached reference', original['after'] == reused['after'] and original['visible'] == reused['visible'] and original['poses'] == reused['poses'])
        check('per-component source receipts unchanged by sharing', original['records'] == reused['records'])
        check('all material slots remain object-linked', all(item['materials'][0]['link'] == 'OBJECT' for item in reused['before'].values()))
        check('shared geometry preserves distinct red and blue material assignments', reused['before']['base_red']['materials'][0]['material'] == 'red' and reused['before']['base_blue']['materials'][0]['material'] == 'blue')
        check('original input manifest and archives remain unchanged', manifest == original_manifest and archive_hashes == {name: digest(folder / name) for name in archive_hashes})
        check('archive handles released after both loads', original['archives_closed'] and reused['archives_closed'])

        receipt = {
            'schema': 'cybrgeo.exact_mesh_reuse_fixture.v1',
            'scope': 'Finite synthetic Blender loader fixture; no product/native/render performance evidence',
            'blender_version': bpy.app.version_string,
            'blender_version_tuple': list(bpy.app.version),
            'source_hashes': {'cad_render_base.py': digest(Path(base.__file__)),
                              'qualify_mesh_reuse.py': digest(Path(__file__))},
            'passed_checks': len(checks), 'checks': checks,
            'uncached_reference': original['reuse'], 'exact_reuse': reused['reuse'],
            'material_slots': {name: reused['before'][name]['materials'] for name in ('base_red', 'base_blue', 'path_alias')},
            'native_jobs': 0, 'render_jobs': 0,
            'source_array_hashes_before_and_after': archive_hashes,
            'startup_to_fixture_script_seconds': (SCRIPT_STARTED_NS-int(os.environ['CYBR_FIXTURE_LAUNCH_NS']))/1e9,
        }
    output.write_text(json.dumps(receipt, indent=2) + '\n')
    print('CYBR_MESH_REUSE_FIXTURE ' + json.dumps({'passed_checks': len(checks),
          'original_meshes': 14, 'shared_meshes': 11, 'blender': bpy.app.version_string}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--blender', default='blender')
    parser.add_argument('--fixture-child', action='store_true', help=argparse.SUPPRESS)
    argv = sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else sys.argv[1:]
    args = parser.parse_args(argv)
    args.output = args.output.resolve()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.fixture_child:
        fixture(args.output)
        return
    command = [args.blender, '--background', '--factory-startup', '-t', '1',
               '--python-exit-code', '1', '--python', str(Path(__file__).resolve()),
               '--', '--fixture-child', '--output', str(args.output)]
    started = time.monotonic_ns()
    env = dict(os.environ, CYBR_FIXTURE_LAUNCH_NS=str(started))
    with args.output.with_suffix('.log').open('w') as log:
        subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    receipt = json.loads(args.output.read_text())
    receipt['blender_subprocess_wall_seconds'] = (time.monotonic_ns()-started)/1e9
    receipt['command'] = command
    args.output.write_text(json.dumps(receipt, indent=2) + '\n')
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    main()
