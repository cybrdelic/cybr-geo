r"""Package completed native CAD examples, actual renders and measured evidence.

This is explicit delivery work. It never constructs a native model, launches a
renderer, imports a product constructor, or runs mechanical admission checks.

Before the final native/render jobs:
    python -m examples.constructive.package_showcase \
        --capture-source build/constructive/final_source.json

After the completed jobs and source commit:
    python -m examples.constructive.package_showcase \
        --source-snapshot build/constructive/final_source.json \
        --revision HEAD --output build/constructive/delivery/new_products \
        --render headphones=build/constructive/headphones/renders \
        --render headphones=build/constructive/headphones/inspection_section/renders \
        --render umbrella=build/constructive/umbrella/renders \
        --render umbrella=build/constructive/umbrella/inspection_section/renders

Use --shot MODEL:STATE:SHOT to select a subset. STATE is baseline or the exact
export directory name. Qualification JSONs are accepted with
--qualification MODEL=PATH. Source snapshots record a finite explicit file list.
Existing delivery directories are preserved unless --replace is requested;
even then the previous directory is kept beside the replacement.
"""
from __future__ import annotations

import argparse
import base64
from collections import Counter
from datetime import datetime, timezone
import hashlib
import html
import importlib.metadata
import json
import math
from pathlib import Path
import platform
import re
import shutil
import statistics
import struct
import subprocess
import sys
import tempfile
import time
from urllib.parse import quote
import zipfile


ROOT = Path(__file__).resolve().parents[2]
MODELS = {
    'headphones': ('AURIS', 'Compound-shell wired headphones'),
    'umbrella': ('PLUVIA', 'Eight-gore open umbrella'),
    'piano': ('CANTOR88', '88-key grand piano with action and stringing'),
    'mill': ('ATLAS640', 'Three-axis mill with received drives and tooling'),
}
REPOSITORY = 'https://github.com/cybrdelic/cybr-geo'
SOURCE_FILES = (
    'pyproject.toml',
    'cybrgeo/__init__.py', 'cybrgeo/solid.py', 'cybrgeo/detail_features.py',
    'cybrgeo/interface_graph.py', 'cybrgeo/presentation.py',
    'cybrgeo/detail_scene.py', 'cybrgeo/sweep_display.py',
    'examples/constructive/api.py', 'examples/constructive/run.py',
    'examples/constructive/headphones.py', 'examples/constructive/umbrella.py',
    'examples/constructive/features/headphone_features.py',
    'examples/constructive/features/umbrella_features.py',
    'examples/constructive/piano.py', 'examples/constructive/mill.py',
    'examples/constructive/features/piano_features.py',
    'examples/constructive/features/mill_features.py',
    'examples/constructive/qualify_piano_strings.py',
    'tools/rendering/studio.py', 'tools/rendering/cycles/render_examples.py',
    'tools/rendering/view_overrides.py',
    'examples/constructive/views/mill_sections.json',
    'tools/rendering/cycles/cad_render_base.py',
    'tools/rendering/cycles/watch_finish.py', 'tools/rendering/cycles/oidn_filter.py',
    'tools/rendering/cycles/tonemap.py',
    'tools/rendering/preview/local_delivery.py',
    'tools/rendering/preview/render_preview.py',
    'tools/rendering/preview/renderer.hpp',
    'tools/rendering/preview/renderer_embree.cpp',
    'tools/rendering/preview/render_main.cpp',
    'tools/rendering/preview/Makefile',
    'examples/constructive/package_showcase.py',
    'tools/rendering/export_glb.py', 'tools/rendering/make_inspector.py',
)
DELIVERY_TOOLS = (
    'examples/constructive/package_showcase.py',
    'tools/rendering/export_glb.py', 'tools/rendering/make_inspector.py',
)
EARLIER_INTEGRATION_CI = {
    'revision': 'a32a1a44d7cdfc871c1e24885017338a8605a7c5',
    'url': REPOSITORY + '/actions/runs/48076521449',
    'passed_tests': 269,
    'unittest_seconds': 52.145,
    'scope': 'Earlier integration run; not a qualification of subsequent new-model changes.',
}


def digest(path: Path) -> str:
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def write(path: Path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def git(*arguments: str) -> str:
    return subprocess.check_output(['git', *arguments], cwd=ROOT, text=True).strip()


def safe_name(value: str) -> str:
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', value):
        raise ValueError(f'Expected a single safe artifact name, received {value!r}')
    return value


def number(value):
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
        return float(value)
    return None


def seconds(value) -> str:
    value = number(value)
    return 'not recorded' if value is None else f'{value:.6f}'


def cell(value) -> str:
    return str(value).replace('|', r'\|').replace('\n', ' ')


def table(headers, rows):
    return '\n'.join([
        '| ' + ' | '.join(headers) + ' |',
        '| ' + ' | '.join('---' for _ in headers) + ' |',
        *('| ' + ' | '.join(cell(value) for value in row) + ' |' for row in rows),
    ])


def mapping(spec: str):
    model, separator, value = spec.partition('=')
    if separator != '=' or model not in MODELS or not value:
        raise ValueError(f'Expected MODEL=PATH for a registered example, received {spec!r}')
    return model, Path(value).resolve()


def environment():
    versions = {}
    for package in ('cybr-geo-core-experiment', 'cadquery', 'cadquery-ocp',
                    'numpy', 'scipy', 'Pillow', 'oidn'):
        try:
            versions[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            versions[package] = None
    return {'python': platform.python_version(), 'python_executable': sys.executable,
            'platform': platform.platform(), 'package_versions': versions,
            'scope': 'Observed Python environment; actual Blender version comes from render receipts.'}


def source_snapshot():
    missing = [relative for relative in SOURCE_FILES if not (ROOT / relative).is_file()]
    if missing:
        raise FileNotFoundError('Final model/render sources are not ready: ' + ', '.join(missing))
    return {
        'schema': 'cybrgeo.constructive_source_snapshot.v1',
        'captured_at_utc': datetime.now(timezone.utc).isoformat(),
        'capture_revision': git('rev-parse', 'HEAD'),
        'capture_branch': git('rev-parse', '--abbrev-ref', 'HEAD'),
        'source_sha256': {relative: digest(ROOT / relative) for relative in SOURCE_FILES},
        'source_status_at_capture': git('status', '--porcelain', '--', *SOURCE_FILES).splitlines(),
        'environment': environment(),
        'scope': 'Finite explicit source inventory captured before output jobs; no native geometry evaluation.',
    }


def collect_provenance(args):
    current = source_snapshot()
    prior = read(args.source_snapshot) if args.source_snapshot else None
    if prior:
        if prior.get('schema') != current['schema']:
            raise ValueError('Unsupported source snapshot schema')
        if set(prior.get('source_sha256', {})) != set(SOURCE_FILES):
            raise ValueError('Source snapshot does not contain this explicit source inventory')
        changed = [name for name, expected in prior['source_sha256'].items()
                   if current['source_sha256'][name] != expected]
        if changed:
            raise ValueError('Sources changed after the supplied snapshot: ' + ', '.join(changed))
    revision = git('rev-parse', '--verify', '--end-of-options', args.revision + '^{commit}')
    mismatches = []
    for relative, expected in current['source_sha256'].items():
        try:
            committed = subprocess.check_output(['git', 'show', revision + ':' + relative],
                                                cwd=ROOT, stderr=subprocess.DEVNULL)
        except subprocess.CalledProcessError:
            mismatches.append(relative + ' (not in selected commit)')
            continue
        if hashlib.sha256(committed).hexdigest() != expected:
            mismatches.append(relative)
    if mismatches:
        raise ValueError('Selected source revision does not contain the delivered source. '
                         'Commit the final sources before packaging: ' + ', '.join(mismatches))
    return {
        'repository': args.repository.rstrip('/'),
        'branch': args.branch,
        'branch_url': args.repository.rstrip('/') + '/tree/' + quote(args.branch, safe=''),
        'revision': revision,
        'revision_url': args.repository.rstrip('/') + '/commit/' + revision,
        'source_snapshot': prior or current,
        'sources_match_supplied_pre_job_snapshot': bool(prior),
        'sources_match_selected_commit': True,
        'capture_scope': ('Supplied source snapshot still matches the collected sources. '
                         'Individual jobs retain their original checkout revision and imported-source hashes.'
                         if prior else 'Packaging-time observation only; no pre-job snapshot supplied.'),
        'delivery_tool_sha256': {name: digest(ROOT / name) for name in DELIVERY_TOOLS},
        'collection_environment': current['environment'],
        'earlier_integration_ci': EARLIER_INTEGRATION_CI,
        'supplied_ci_receipt': read(args.ci_receipt) if args.ci_receipt else None,
    }


def load_models(build_root: Path, selected, source_hashes=None):
    models = {}
    for name in selected:
        folder = build_root / name
        measurements_path = folder / 'measurements.json'
        measured = read(measurements_path)
        if number(measured.get('whole_job_seconds')) is None or 'final_instrumentation' not in measured:
            raise ValueError(f'{measurements_path}: construction/delivery job has no completion receipt')
        if source_hashes is not None:
            observed=measured.get('source',{}).get('files',{})
            if not observed or measured.get('source_unchanged_at_completion') is not True:
                raise ValueError(f'{measurements_path}: job has no unchanged imported-source record')
            mismatches=[path for path,value in observed.items() if source_hashes.get(path)!=value]
            if mismatches:
                raise ValueError(f'{measurements_path}: imported job sources differ from the selected '
                                 'delivery source: '+', '.join(mismatches))
        specifications = [('baseline', 'baseline', folder, measured['export'])]
        specifications.extend((safe_name(row['name']), 'edit', folder / row['name'], row['export'])
                              for row in measured.get('edits', []) if row.get('export'))
        specifications.extend(('inspection_' + safe_name(row['name']), 'inspection',
                               folder / ('inspection_' + row['name']), row['export'])
                              for row in measured.get('inspections', []))
        if not any(kind == 'inspection' for _, kind, _, _ in specifications):
            raise ValueError(f'{name}: no completed declared native inspection is recorded')
        states = []
        for slug, kind, path, receipt in specifications:
            scene_path = path / 'scene.json'
            manifest = read(scene_path)
            scene_hash = digest(scene_path)
            if scene_hash != receipt.get('scene_sha256'):
                raise ValueError(f'{scene_path}: scene differs from its completed export receipt')
            arrays = path / 'meshes.npz'
            if digest(arrays) != receipt.get('arrays_sha256'):
                raise ValueError(f'{arrays}: arrays differ from their completed export receipt')
            step = path / (path.name + '.step')
            if not step.is_file():
                raise FileNotFoundError(f'Native STEP output is missing; construct/export it first: {step}')
            if len(manifest['meshes']) != receipt['component_occurrences']:
                raise ValueError(f'{scene_path}: output membership differs from its export receipt')
            states.append({'slug': slug, 'kind': kind, 'path': path,
                           'scene_path': scene_path, 'scene': manifest,
                           'scene_sha256': scene_hash, 'arrays_sha256': receipt['arrays_sha256'],
                           'step_path': step, 'export_receipt': receipt})
        models[name] = {'name': name, 'brand': MODELS[name][0], 'folder': folder,
                        'measurements_path': measurements_path,
                        'measurements': measured, 'states': states}
    return models


def png_dimensions(path: Path):
    with path.open('rb') as stream:
        header = stream.read(24)
    if len(header) != 24 or header[:8] != b'\x89PNG\r\n\x1a\n' or header[12:16] != b'IHDR':
        raise ValueError(f'Completed PNG is missing or malformed: {path}')
    return list(struct.unpack('>II', header[16:24]))


def collect_renders(args, models):
    directories = [mapping(spec) for spec in args.render]
    if not directories:
        directories = [(name, state['path'] / 'renders') for name, model in models.items()
                       for state in model['states'] if (state['path'] / 'renders').is_dir()]
    wanted = set(args.shot)
    found = {}
    batches = []
    for model_name, folder in directories:
        if model_name not in models:
            raise ValueError(f'Render directory refers to an unselected model: {model_name}')
        if not folder.is_dir():
            raise FileNotFoundError(folder)
        states = {(state['scene_sha256'],state['arrays_sha256']): state
                  for state in models[model_name]['states']}
        used = False
        for path in sorted(folder.glob('*.json')):
            receipt = read(path)
            if not isinstance(receipt, dict) or 'image_sha256' not in receipt or 'shot' not in receipt:
                continue
            if not str(receipt.get('renderer', '')).startswith('Blender Cycles '):
                continue
            state = states.get((receipt.get('source_scene_sha256'),
                                receipt.get('source_geometry_archives',{}).get('meshes.npz')))
            if state is None:
                raise ValueError(f'{path}: render scene and native-array hashes do not match a completed '
                                 'selected state; legacy receipts without array hashes need a current render')
            shot = safe_name(receipt['shot'])
            key = f'{model_name}:{state["slug"]}:{shot}'
            if wanted and key not in wanted:
                continue
            if shot not in state['scene'].get('shots', {}):
                raise ValueError(f'{path}: shot is not declared in the matching native scene')
            override = receipt.get('view_overrides')
            if override is not None:
                from tools.rendering.view_overrides import load_view_overrides, apply_view_override
                override_path = Path(override['path']).resolve()
                patches, identity = load_view_overrides(override_path, state['scene']['shots'])
                patch = patches.get(shot, {})
                if identity['sha256'] != override.get('sha256') or patch != override.get('shot_patch'):
                    raise ValueError(f'{path}: presentation override differs from its completed receipt')
                effective = apply_view_override(state['scene']['shots'][shot], patch)
                if effective != receipt.get('effective_shot'):
                    raise ValueError(f'{path}: effective shot differs from its declared presentation override')
                prior = state.get('view_override_path')
                if prior is not None and prior != override_path:
                    raise ValueError(f'{path}: multiple presentation override files for one native state')
                state['view_override_path'] = override_path
            image = folder / (shot + '.png')
            image_hash = digest(image)
            if image_hash != receipt['image_sha256']:
                raise ValueError(f'{image}: image differs from its completed render receipt')
            resolution = png_dimensions(image)
            if resolution != receipt.get('resolution'):
                raise ValueError(f'{image}: PNG dimensions differ from render receipt')
            if number(receipt.get('actual_trace_denoise_and_png_seconds')) is None:
                raise ValueError(f'{path}: finished trace/filter/PNG timing is not recorded')
            if key in found and found[key]['receipt']['image_sha256'] != image_hash:
                raise ValueError(f'Multiple different renders selected for {key}; specify one source directory')
            found[key] = {'model': model_name, 'state': state['slug'], 'kind': state['kind'],
                          'shot': shot, 'image_path': image, 'receipt_path': path,
                          'receipt': receipt, 'resolution': resolution, 'quality': 'Cycles studio'}
            used = True
        if used:
            batches.append({'model': model_name, 'folder': folder,
                            'files': [folder / filename for filename in ('batch.json', 'studio_job.json')
                                      if (folder / filename).is_file()]})
    if wanted - found.keys():
        raise ValueError('Selected studio views were not found: ' + ', '.join(sorted(wanted - found.keys())))
    images = list(found.values())
    if not args.min_studio_images <= len(images) <= args.max_studio_images:
        raise ValueError(f'Found {len(images)} completed studio views; requested '
                         f'{args.min_studio_images}..{args.max_studio_images}. '
                         'Supply the completed render directories or select views with --shot.')
    for name in models:
        if not any(row['model'] == name for row in images):
            raise ValueError(f'No completed studio view selected for {name}')
    return images, batches


def collect_previews(models):
    previews = []
    for name, model in models.items():
        resident = model['measurements'].get('resident_preview')
        image = model['folder'] / 'resident' / 'baseline.png'
        if not resident and not image.exists():
            continue
        if not resident or not image.is_file():
            raise ValueError(f'{name}: resident baseline image and measurement receipt must both exist')
        receipt = resident.get('first_frame', {})
        if digest(image) != receipt.get('png_sha256'):
            raise ValueError(f'{image}: resident preview hash differs from its receipt')
        conversion_path = image.parent / 'conversion_receipt.json'
        conversion = read(conversion_path)
        if conversion.get('source_scene_sha256') != model['states'][0]['scene_sha256']:
            raise ValueError(f'{conversion_path}: preview uses another native scene')
        previews.append({'model': name, 'state': 'baseline', 'kind': 'preview',
                         'shot': 'resident_preview', 'image_path': image,
                         'receipt': receipt, 'resident': resident,
                         'conversion_path': conversion_path, 'resolution': png_dimensions(image),
                         'quality': 'Reduced-material CPU preview'})
    return previews


def copy_file(source: Path, destination: Path):
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)


def copy_media(stage: Path, models, renders, previews, batches):
    for row in [*renders, *previews]:
        brand = models[row['model']]['brand']
        stem = f'{row["state"]}__{row["shot"]}'
        relative = Path('renders' if row['kind'] != 'preview' else 'previews') / brand / (stem + '.png')
        copy_file(row['image_path'], stage / relative)
        row['image'] = relative.as_posix()
        row['receipt_file'] = relative.with_suffix('.json').as_posix()
        if row['kind'] == 'preview':
            write(stage / row['receipt_file'], {
                'quality': row['quality'], 'source_first_frame_receipt': row['receipt'],
                'source_resident_measurements': row['resident'],
                'source_conversion_receipt': read(row['conversion_path']),
            })
        else:
            copy_file(row['receipt_path'], stage / row['receipt_file'])
    for index, group in enumerate(batches, 1):
        brand = models[group['model']]['brand']
        group['copied_files'] = []
        for path in group['files']:
            relative = Path('evidence') / brand / f'studio_job_{index:02d}' / path.name
            copy_file(path, stage / relative)
            group['copied_files'].append(relative.as_posix())


def build_geometry_delivery(stage: Path, models):
    from tools.rendering.export_glb import export
    from tools.rendering.make_inspector import build

    receipts = {}
    for name, model in models.items():
        brand = model['brand']
        copy_file(model['measurements_path'], stage / 'evidence' / brand / 'measurements.json')
        state_receipts = []
        for state in model['states']:
            stem = brand if state['kind'] == 'baseline' else brand + '__' + state['slug']
            step_relative = Path('native') / (stem + '.step')
            glb_relative = Path('display') / (stem + '.glb')
            copy_file(state['step_path'], stage / step_relative)
            started = time.perf_counter()
            glb = export(state['scene_path'], stage / glb_relative)
            glb['file'] = glb_relative.as_posix()
            glb['completed_delivery_seconds'] = time.perf_counter() - started
            state_receipts.append({
                'state': state['slug'], 'kind': state['kind'],
                'native_step': step_relative.as_posix(), 'native_step_sha256': digest(stage / step_relative),
                'display_glb': glb, 'source_scene_sha256': state['scene_sha256'],
                'source_arrays_sha256': state['arrays_sha256'],
                'original_export_receipt': state['export_receipt'],
            })
            copy_file(state['scene_path'], stage / 'evidence' / brand / 'scene_manifests'
                      / state['slug'] / 'scene.json')
        inspector_relative = Path('inspectors') / (brand + '.html')
        views = {str(state['scene_path'].resolve()): state['view_override_path']
                 for state in model['states'] if state.get('view_override_path')}
        inspector = build([state['scene_path'] for state in model['states']], stage / inspector_relative,
                          view_overrides=views)
        inspector['output'] = inspector_relative.as_posix()
        receipts[name] = {'states': state_receipts, 'inspector': inspector}
    return receipts


def collect_qualifications(args, models, stage):
    records = []
    for index, spec in enumerate(args.qualification, 1):
        name, source = mapping(spec)
        if name not in models:
            raise ValueError(f'Qualification refers to an unselected model: {name}')
        data = read(source)
        relative = Path('evidence') / models[name]['brand'] / 'qualification' / f'{index:02d}_{safe_name(source.name)}'
        copy_file(source, stage / relative)
        records.append({'model': name, 'file': relative.as_posix(), 'sha256': digest(source),
                        'reported_status': data.get('all_passed', data.get('passed', data.get('qualification', 'see source receipt'))),
                        'reported_count': data.get('test_count', data.get('passed_tests')),
                        'scope': data.get('fixture_scope', data.get('scope', 'Named source receipt')),
                        'source': str(source)})
    return records


def collect_supporting_evidence(args, stage):
    records=[]
    for index, source in enumerate(args.evidence, 1):
        source=source.resolve()
        data=read(source)
        relative=Path('evidence')/'supporting'/f'{index:02d}_{safe_name(source.name)}'
        copy_file(source,stage/relative)
        records.append({'file':relative.as_posix(),'sha256':digest(source),
                        'scope':data.get('scope','Separate recorded development observation'),
                        'source':str(source)})
    return records


def model_report(name, model, delivery, renders, previews, qualifications):
    brand = model['brand']
    measured = model['measurements']
    limits = measured.get('limits', {})
    baseline = measured['export']
    lines = [f'## {brand} — {MODELS[name][1]}', '',
             measured.get('title', brand), '',
             str(limits.get('functional_scope', 'See the raw model limits and feature records.')), '',
             f'**{baseline["component_occurrences"]} native part occurrences; '
             f'{baseline["native_definition_objects"]} native definition objects; '
             f'{baseline["display_resources"]} baseline display resources; '
             f'{baseline["display_triangles"]:,} unique display triangles.** '
             'Placements are not counted as unique CAD designs.', '']
    source = measured.get('source', {})
    if source:
        lines += [f'Native job checkout: `{source.get("repository_revision", "not recorded")}` '
                  f'on `{source.get("repository_branch", "not recorded")}`. '
                  'The actual imported source hashes match this delivery’s selected source inventory; '
                  'the job retains its original revision when unrelated example files change.', '']
    if limits.get('assembly_state'):
        lines += ['Installed state: ' + str(limits['assembly_state']), '']
    if limits.get('external_boundary'):
        lines += ['External boundary: ' + str(limits['external_boundary']), '']
    lines += ['### Completed construction and delivery', '',
              table(('Stage', 'Seconds', 'Boundary'), [
                  ('Initial native construction', seconds(measured.get('complete_native_construction_seconds')),
                   'Model call completes native shapes; excludes later display and rendering'),
                  ('Initial native display', seconds(measured.get('initial_native_display', {}).get('completed_delta_seconds')),
                   'NativeScene initial population; no photographic renderer'),
                  ('Scene / array serialization', seconds(baseline.get('scene_and_array_serialization_seconds')),
                   'Explicit complete display-output traversal'),
                  ('Initial STEP export', seconds(baseline.get('step_seconds')), 'Explicit native output work'),
                  ('Whole recorded builder job', seconds(measured.get('whole_job_seconds')),
                   'Includes its requested edits, restorations, exports, inspections and preview work'),
              ]), '']
    edits = measured.get('edits', [])
    if edits:
        lines += ['### Declared edits', '',
                  table(('Edit', 'Kind', 'Native edit s', 'Display s', 'Rebuilt features',
                         'New display resources', 'Native → preview PNG s'), [
                      (row['name'], row.get('kind', 'native_geometry'),
                       seconds(row.get('complete_native_edit_seconds')),
                       seconds(row.get('display_delta', {}).get('completed_delta_seconds')),
                       len(row.get('transaction', {}).get('rebuilt', [])),
                       row.get('display_delta', {}).get('new_native_display_resources', 'not recorded'),
                       seconds(row.get('native_edit_through_preview_png_seconds'))) for row in edits
                  ]), '',
                  'Pose edits reuse native definitions. The native → preview column, when recorded, '
                  'includes the native edit, local display, resident update packet and completed '
                  'reduced-material preview PNG. It excludes later STEP/GLB exports and Cycles.', '']
    groups = Counter(item.get('group') or 'Unspecified' for item in model['states'][0]['scene']['meshes'])
    lines += ['### Published component groups', '',
              table(('Authored group', 'Native occurrences'), sorted(groups.items())), '',
              'These are authored presentation groups. Their names do not establish mechanical validity.', '']
    frames = [row for row in previews if row['model'] == name]
    lines += ['### Resident preview', '']
    if frames:
        preview = frames[0]
        resident = preview['resident']
        warm = [number(row.get('request_through_completed_png_seconds'))
                for row in resident.get('warm_frames', [])]
        warm = [value for value in warm if value is not None]
        lines += [table(('Stage', 'Seconds'), [
            ('Initial scene conversion', seconds(resident.get('conversion_seconds'))),
            ('Process → ready', seconds(resident.get('process_to_ready_seconds'))),
            ('First request → completed PNG', seconds(preview['receipt'].get('request_through_completed_png_seconds'))),
            ('Median warm request → completed PNG', seconds(statistics.median(warm) if warm else None)),
        ]), '',
            'The included baseline image is a **reduced-material CPU preview**. Native construction, '
            'initial display, scene conversion and process startup are outside the warm-frame timer. '
            'Its material model omits optical and surface-finish features used by the studio renderer.', '',
            f'![{brand} reduced-material preview]({preview["image"]})', '']
    else:
        lines += ['No completed resident-preview baseline was present in this delivery.', '']
    shots = [row for row in renders if row['model'] == name]
    lines += ['### Completed Cycles studio views', '',
              table(('State / shot', 'Pixels', 'Samples maximum', 'Trace / filter / PNG s', 'Setup s'), [
                  (row['state'] + ' / ' + row['shot'], ' × '.join(map(str, row['resolution'])),
                   row['receipt'].get('samples_max', 'not recorded'),
                   seconds(row['receipt'].get('actual_trace_denoise_and_png_seconds')),
                   seconds(row['receipt'].get('setup_seconds'))) for row in shots
              ]), '',
              'These per-shot timings exclude renderer startup and shared geometry loading. '
              'Studio subprocess and batch receipts are included separately where available. '
              'Rendering uses the completed native-derived scene recorded in each receipt.', '']
    lines += ['### CAD and inspection states', '',
              table(('State', 'Native STEP', 'Native-derived GLB'), [
                  (row['state'], f'[STEP]({row["native_step"]})',
                   f'[GLB]({row["display_glb"]["file"]})') for row in delivery['states']
              ]), '',
              f'[Open the self-contained {brand} inspector]({delivery["inspector"]["output"]}). '
              'It contains the assembled baseline, every completed declared exported edit and the '
              'recorded native inspection states. An inspection can be a requested native cut or '
              'an isolated assembly subset; its exact scope is recorded in the scene. The assembled '
              'baseline remains unchanged. The WebGL inspector is not a photographic-render benchmark.', '']
    qual = [row for row in qualifications if row['model'] == name]
    lines += ['### Constructor evidence and limits', '']
    if qual:
        for row in qual:
            lines += [f'- [{Path(row["file"]).name}]({row["file"]}): '
                      f'{row["scope"]}. Reported result: {row["reported_status"]}.']
        lines += ['']
    else:
        lines += ['No separate named-constructor qualification receipt was supplied to this packager.', '']
    instrumentation = measured.get('final_instrumentation', {})
    calls = instrumentation.get('forbidden_entry_calls', {})
    if calls:
        lines += [table(('Instrumented legacy entry point', 'Observed calls'), sorted(calls.items())), '',
                  'These counters describe the named entry points in this recorded run. '
                  'They do not assert that every possible predicate in the library was absent. '
                  'Intrinsic native-solid validity and constructor domain admission remain active.', '']
    unavailable = instrumentation.get('unavailable_legacy_entry_points', [])
    if unavailable:
        lines += ['Unavailable historical private entry points: ' + ', '.join(map(str, unavailable)) + '.', '']
    for boundary in limits.get('not_qualified', []):
        lines.append('- ' + str(boundary))
    lines += ['', f'[Raw model measurements](evidence/{brand}/measurements.json).', '']
    return '\n'.join(lines)


def report(provenance, models, geometry, renders, previews, qualifications, batches, supporting=()):
    ci = provenance['earlier_integration_ci']
    title=' and '.join(model['brand'] for model in models.values())
    lines = [f'# {title} — constructive native delivery', '',
             f'**{len(renders)} completed Cycles studio views and {len(previews)} separately '
             'labeled resident-preview baselines accompany native CAD, portable displays and '
             'self-contained inspectors.** All timings below come from completed operation receipts.', '',
             '[Open the self-contained image gallery](GALLERY.html).', '',
             '## Source and evidence', '',
             f'[Feature branch]({provenance["branch_url"]}) · '
             f'[Exact source revision {provenance["revision"]}]({provenance["revision_url"]})', '',
             provenance['capture_scope'], '',
             'The explicit constructor/package/runner/render source hashes match the selected commit. '
             'Image, source-scene and actual native-array hashes were matched to their completed receipts during '
             'packaging. This artifact association is output provenance, not a mechanical finalizer. '
             'No native construction or rendering is performed by this delivery generator.', '',
             'Explicit presentation overrides change cameras, lighting or visible selections while '
             'retaining the completed native scene and arrays. Their file hashes, exact patches and '
             'effective views are recorded in the render receipts and also applied to the corresponding '
             'offline inspector views. Isolating a subassembly does not create new product geometry.', '',
             '[Source/environment provenance](provenance.json) records Python and native-package '
             'versions, the finite source inventory, and the packaging tool hashes. '
             'The repository supplies the source; no vendored or duplicate source tree is bundled.', '',
             f'Earlier integration CI at [{ci["revision"]}]({ci["url"]}) reported '
             f'{ci["passed_tests"]} passing tests in {ci["unittest_seconds"]} s. '
             'That earlier run is distinct from the new model constructor receipts below.', '',
             '## Measurement boundaries', '',
             'Native construction, native display, complete export, resident preview, studio setup, '
             'studio tracing/filtering/PNG and whole subprocess wall time are separate operations. '
             'They must not be compared as if they measured the same path. A warm preview image '
             'does not establish a subsecond photographic render or a subsecond cold native build.', '',
             'Count budgets constrain graph discovery and published scope; display budgets constrain '
             'committed display arrays. They do not bound arbitrary native-kernel execution time or '
             'temporary memory. These product studies do not establish million-unique-component '
             'scaling, all-feature coverage, a comparable 100× speedup, universal mechanical correctness '
             'or manufacturing readiness.', '']
    final_ci=provenance.get('supplied_ci_receipt')
    if final_ci:
        matches=final_ci.get('revision')==provenance['revision']
        lines += ['## Supplied CI observation', '',
                  f'[{final_ci.get("workflow", "Workflow")}]({final_ci["url"]}): '
                  f'{final_ci.get("conclusion", "not recorded")}; '
                  f'{final_ci.get("passed_tests", "not recorded")} tests; '
                  f'revision `{final_ci.get("revision", "not recorded")}`. '
                  f'Matches this delivery source revision: **{matches}**.', '']
    if supporting:
        lines += ['## Supporting observations', '',
                  'These explicitly requested development records are separate from ordinary '
                  'model construction. Each receipt states its observed source and scope.', '']
        for row in supporting:
            lines += [f'- [{Path(row["file"]).name}]({row["file"]}): {row["scope"]}']
        lines += ['']
    for name, model in models.items():
        lines.append(model_report(name, model, geometry[name], renders, previews, qualifications))
    lines += ['## Studio job receipts', '']
    job_rows = []
    for group in batches:
        for source, copied in zip(group['files'], group.get('copied_files', [])):
            data = read(source)
            elapsed = data.get('subprocess_wall_seconds', data.get('total_seconds'))
            job_rows.append((models[group['model']]['brand'], f'[{source.name}]({copied})',
                             seconds(elapsed),
                             'Subprocess wall' if source.name == 'studio_job.json' else 'Renderer batch wall'))
    lines += [table(('Model', 'Receipt', 'Seconds', 'Boundary'), job_rows)
              if job_rows else 'No separate studio batch/subprocess receipt was supplied.', '',
              '## Delivery contents', '',
              '- Native STEP files preserve the requested completed CAD states.',
              '- GLBs and offline inspectors use the original exported native display arrays.',
              '- Renders and their raw receipts remain paired in the archive.',
              '- Raw construction measurements, qualification receipts, scene manifests and source hashes '
              'are included under evidence and provenance.',
              '- Scene manifests under evidence are provenance records; their original NPZ arrays are '
              'represented in the supplied GLBs/inspectors rather than duplicated in this archive.', '',
              'The ZIP is a delivery of those completed artifacts. Its creation time is packaging work '
              'and is not counted as native geometry or rendering performance.', '']
    return '\n'.join(lines)


def gallery(stage: Path, models, renders, previews, provenance):
    cards = []
    for row in [*renders, *previews]:
        brand = models[row['model']]['brand']
        data = base64.b64encode((stage / row['image']).read_bytes()).decode('ascii')
        duration = (row['receipt'].get('request_through_completed_png_seconds') if row['kind'] == 'preview'
                    else row['receipt'].get('actual_trace_denoise_and_png_seconds'))
        boundary = 'Request → completed PNG' if row['kind'] == 'preview' else 'Trace + filter + PNG'
        caption = f'{brand} · {row["state"].replace("_", " ")} · {row["shot"].replace("_", " ")}'
        details = f'{row["quality"]} · {" × ".join(map(str, row["resolution"]))} · {boundary}: {seconds(duration)} s'
        cards.append(
            f'<figure data-model="{row["model"]}" data-quality="{"preview" if row["kind"] == "preview" else "studio"}">'
            f'<button class="picture" aria-label="Enlarge {html.escape(caption, quote=True)}">'
            f'<img loading="lazy" src="data:image/png;base64,{data}" alt="{html.escape(caption, quote=True)}"></button>'
            f'<figcaption><strong>{html.escape(caption)}</strong><span>{html.escape(details)}</span>'
            f'<a href="{html.escape(row["receipt_file"], quote=True)}">Raw receipt</a></figcaption></figure>')
    inspectors = ' '.join(f'<a href="inspectors/{model["brand"]}.html">{model["brand"]} inspector</a>'
                          for model in models.values())
    document = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__ | Constructive native geometry</title>
<style>
:root{color-scheme:dark;font:16px/1.55 system-ui,sans-serif;background:#101315;color:#e9eceb}
*{box-sizing:border-box}body{margin:0}header,main,footer{max-width:1480px;margin:auto;padding:38px 30px}
header{padding-top:64px}h1{font-size:clamp(2.4rem,5vw,5rem);line-height:1.05;letter-spacing:-.055em;margin:.3em 0}
.eyebrow{color:#b2d4c2;letter-spacing:.2em;text-transform:uppercase;font-size:.8rem}
p{max-width:900px;color:#b7c0c0}.links{display:flex;gap:20px;flex-wrap:wrap;margin:25px 0}
a{color:#b2d4c2;text-underline-offset:4px}nav{display:flex;flex-wrap:wrap;gap:8px}
nav button,.close{border:1px solid #43504f;border-radius:30px;padding:10px 18px;color:inherit;background:#1b2324;cursor:pointer}
nav button[aria-pressed=true]{background:#c5ddcf;color:#102019}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:28px}
figure{margin:0;background:#192021;border:1px solid #303b3c;border-radius:15px;overflow:hidden}
.picture{display:block;width:100%;padding:0;border:0;background:#121718;cursor:zoom-in}
img{display:block;width:100%;height:auto;aspect-ratio:4/3;object-fit:contain}
figcaption{padding:17px 20px}figcaption strong,figcaption span{display:block}figcaption span{font-size:.85rem;color:#aebabc;margin:4px 0 10px}
figcaption a{font-size:.83rem}figure[hidden]{display:none}dialog{width:min(96vw,1500px);max-height:96vh;padding:12px;background:#101718;border:1px solid #61716d;color:inherit}
dialog::backdrop{background:#000d}dialog img{max-height:82vh;aspect-ratio:auto;object-fit:contain}.close{float:right;margin-bottom:10px}
.dialog-caption{padding:8px}footer{border-top:1px solid #354142;font-size:.9rem;color:#aebabc}
@media(max-width:760px){header,main,footer{padding:25px 16px}.grid{grid-template-columns:1fr;gap:20px}}
</style></head><body>
<header><div class="eyebrow">CYBR GEO · Constructive native geometry</div><h1>__TITLE__</h1>
<p>Original assemblies, their actual native construction and completed rendered views.
Studio views and resident previews remain separately labeled. Every image below is embedded;
this gallery needs no network connection.</p><div class="links">__LINKS__</div>
<nav aria-label="Gallery filters"><button data-filter="all" aria-pressed="true">All views</button>
__MODEL_FILTERS__
<button data-filter="studio" aria-pressed="false">Cycles studio</button><button data-filter="preview" aria-pressed="false">Resident previews</button></nav>
</header><main><div class="grid">__CARDS__</div></main>
<dialog id="lightbox"><button class="close">Close</button><img alt=""><div class="dialog-caption"></div></dialog>
<footer><p>Per-shot studio times cover tracing, filtering and finished PNG output; they exclude startup and shared geometry loading.
Resident preview times cover their stated request boundary and use a reduced material model.
The native CAD, offline inspectors, raw measurements and source provenance accompany the complete ZIP.</p>
<p>Source revision: <a href="__REVISION_URL__">__REVISION__</a>. <a href="REPORT.md">Read the complete report</a>.</p></footer>
<script>
for(const b of document.querySelectorAll('nav button')) b.onclick=()=>{
 for(const other of document.querySelectorAll('nav button'))other.setAttribute('aria-pressed',String(other===b));
 for(const f of document.querySelectorAll('figure'))f.hidden=!(b.dataset.filter==='all'||f.dataset.model===b.dataset.filter||f.dataset.quality===b.dataset.filter);
};
const dialog=document.querySelector('dialog');
for(const b of document.querySelectorAll('.picture'))b.onclick=()=>{
 const source=b.querySelector('img'),target=dialog.querySelector('img');target.src=source.src;target.alt=source.alt;
 dialog.querySelector('.dialog-caption').textContent=b.parentElement.querySelector('figcaption').textContent;
 dialog.showModal();
};
dialog.querySelector('.close').onclick=()=>dialog.close();
dialog.onclick=e=>{if(e.target===dialog)dialog.close()};
</script></body></html>
"""
    document = (document.replace('__CARDS__', '\n'.join(cards))
                .replace('__TITLE__', html.escape(' + '.join(model['brand'] for model in models.values())))
                .replace('__MODEL_FILTERS__', ''.join(
                    f'<button data-filter="{html.escape(name, quote=True)}" aria-pressed="false">{html.escape(model["brand"])}</button>'
                    for name,model in models.items()))
                .replace('__LINKS__', '<a href="REPORT.md">Measurements and report</a> ' + inspectors)
                .replace('__REVISION_URL__', html.escape(provenance['revision_url'], quote=True))
                .replace('__REVISION__', html.escape(provenance['revision'])))
    (stage / 'GALLERY.html').write_text(document, encoding='utf-8')


def package(args):
    started = time.perf_counter()
    output = args.output.resolve()
    archive = Path(str(output) + '.zip')
    if (output.exists() or archive.exists()) and not args.replace:
        raise FileExistsError('Delivery already exists; choose a new --output or explicitly use --replace')
    provenance = collect_provenance(args)
    models = load_models(args.build_root.resolve(), args.models,
                         provenance['source_snapshot']['source_sha256'])
    renders, batches = collect_renders(args, models)
    previews = collect_previews(models)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.' + output.name + '.stage-', dir=output.parent) as temporary:
        stage = Path(temporary) / output.name
        stage.mkdir()
        write(stage / 'provenance.json', provenance)
        geometry = build_geometry_delivery(stage, models)
        copy_media(stage, models, renders, previews, batches)
        qualifications = collect_qualifications(args, models, stage)
        supporting = collect_supporting_evidence(args, stage)
        (stage / 'REPORT.md').write_text(report(provenance, models, geometry, renders, previews,
                                               qualifications, batches, supporting), encoding='utf-8')
        gallery(stage, models, renders, previews, provenance)
        receipt = {
            'schema': 'cybrgeo.constructive_showcase_delivery.v1',
            'created_at_utc': datetime.now(timezone.utc).isoformat(),
            'source_revision': provenance['revision'],
            'models': list(models),
            'studio_images': len(renders), 'resident_preview_images': len(previews),
            'geometry_delivery': geometry,
            'qualification_records': qualifications,
            'supporting_evidence': supporting,
            'native_construction_performed': False, 'renderers_launched': False,
            'scope': 'Explicit requested packaging/export of completed native outputs and associated media.',
            'source_scene_manifests_are_metadata_only': True,
            'selected_views': [{'model': row['model'], 'state': row['state'], 'shot': row['shot'],
                                'quality': row['quality'], 'image': row['image'],
                                'receipt': row['receipt_file']} for row in [*renders, *previews]],
            'files': {str(path.relative_to(stage)): {'bytes': path.stat().st_size, 'sha256': digest(path)}
                      for path in sorted(stage.rglob('*')) if path.is_file()},
        }
        receipt['delivery_seconds_before_zip'] = time.perf_counter() - started
        write(stage / 'delivery_manifest.json', receipt)
        staged_zip = Path(temporary) / 'delivery.zip'
        with zipfile.ZipFile(staged_zip, 'w', compression=zipfile.ZIP_DEFLATED,
                             compresslevel=4, allowZip64=True) as bundle:
            for path in sorted(stage.rglob('*')):
                if path.is_file():
                    compression = zipfile.ZIP_STORED if path.suffix.lower() == '.png' else zipfile.ZIP_DEFLATED
                    bundle.write(path, arcname=str(Path(output.name) / path.relative_to(stage)),
                                 compress_type=compression)
        backup = None
        if output.exists():
            backup = output.with_name(output.name + '.previous-' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
            output.rename(backup)
        try:
            stage.rename(output)
            staged_zip.replace(archive)
        except BaseException:
            if backup is not None and not output.exists():
                backup.rename(output)
            raise
    finished = {'output': str(output), 'zip': str(archive), 'zip_bytes': archive.stat().st_size,
                'zip_sha256': digest(archive), 'completed_packaging_seconds': time.perf_counter() - started,
                'studio_images': len(renders), 'resident_preview_images': len(previews),
                'source_revision': provenance['revision'],
                'scope': 'Packaging time only; no native construction or renderer execution.'}
    write(Path(str(output) + '.receipt.json'), finished)
    return finished


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--capture-source', type=Path, help='Write the finite pre-job source/environment snapshot and exit')
    parser.add_argument('--source-snapshot', type=Path, help='Require the supplied pre-job source snapshot to remain unchanged')
    parser.add_argument('--build-root', type=Path, default=ROOT / 'build' / 'constructive')
    parser.add_argument('--output', type=Path, default=ROOT / 'build' / 'constructive' / 'delivery' / 'new_products')
    parser.add_argument('--models', nargs='+', choices=tuple(MODELS), default=['headphones','umbrella'])
    parser.add_argument('--ci-receipt', type=Path, help='Observed workflow receipt; source match reported explicitly')
    parser.add_argument('--render', action='append', default=[], metavar='MODEL=DIR')
    parser.add_argument('--qualification', action='append', default=[], metavar='MODEL=JSON')
    parser.add_argument('--evidence', action='append', default=[], type=Path, metavar='JSON',
                        help='Include a separately scoped development or display-performance receipt')
    parser.add_argument('--shot', action='append', default=[], metavar='MODEL:STATE:SHOT')
    parser.add_argument('--min-studio-images', type=int, default=10)
    parser.add_argument('--max-studio-images', type=int, default=14)
    parser.add_argument('--repository', default=REPOSITORY)
    parser.add_argument('--branch', default='feat/constructive-features')
    parser.add_argument('--revision', default='HEAD')
    parser.add_argument('--replace', action='store_true', help='Preserve the previous delivery directory and replace the current path')
    args = parser.parse_args(argv)
    if args.min_studio_images < 1 or args.max_studio_images < args.min_studio_images:
        parser.error('Require 1 <= min-studio-images <= max-studio-images')
    if len(set(args.models)) != len(args.models):
        parser.error('Select each model at most once')
    try:
        if args.capture_source:
            if args.capture_source.exists():
                raise FileExistsError('Preserve the existing source snapshot; choose a new snapshot path')
            snapshot = source_snapshot()
            write(args.capture_source, snapshot)
            print(json.dumps({'snapshot': str(args.capture_source.resolve()),
                              'source_files': len(snapshot['source_sha256']),
                              'capture_revision': snapshot['capture_revision']}, indent=2))
        else:
            print(json.dumps(package(args), indent=2))
    except (ValueError, FileNotFoundError, FileExistsError, KeyError) as error:
        parser.exit(2, f'Packaging could not complete: {error}\n')


if __name__ == '__main__':
    main()
