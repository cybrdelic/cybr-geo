"""Pure presentation overrides for shots in an unchanged exported scene.

``load_view_overrides(path, shots)`` returns (patches, provenance), with
provenance containing the resolved path and SHA-256 of the exact file bytes.
``apply_view_override(shot, patch)`` returns an independent effective shot.
Camera/studio fields merge; lists and scalar fields replace. Native geometry,
materials, component transforms and source provenance cannot be overridden.
"""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import re


SHOT_FIELDS = frozenset(('camera', 'studio', 'fit', 'center_visible',
    'frame_fill', 'exposure', 'include', 'exclude', 'include_patterns', 'exclude_patterns'))
CAMERA_FIELDS = frozenset(('eye', 'location', 'target', 'up', 'projection',
    'lens_mm', 'fov', 'fstop', 'focus_distance', 'exposure'))
STUDIO_FIELDS = frozenset(('world_color', 'world_strength', 'lights',
    'floor', 'floor_z_m', 'floor_color'))
LIGHT_FIELDS = frozenset(('name', 'offset', 'size', 'watts_at_1m_span', 'color'))


def _object(value, allowed, label):
    if not isinstance(value, dict):
        raise ValueError(f'{label} must be a JSON object')
    unknown = set(value) - allowed
    if unknown:
        raise ValueError(f'{label}: unsupported fields {sorted(unknown)}')


def _number(value, label, minimum=None, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label} must be a finite number')
    if (positive and value <= 0) or (minimum is not None and value < minimum):
        raise ValueError(f'{label} is outside its admitted range')


def _vector(value, length, label, minimum=None, positive=False):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError(f'{label} must contain {length} numbers')
    for item in value:
        _number(item, label, minimum, positive)


def _validate_camera(camera):
    _object(camera, CAMERA_FIELDS, 'camera')
    for pair in (('eye', 'location'), ('lens_mm', 'fov')):
        if all(key in camera for key in pair):
            raise ValueError(f'camera: specify only one of {pair}')
    for key in ('eye', 'location', 'target', 'up'):
        if key in camera:
            _vector(camera[key], 3, 'camera.' + key)
    for key in ('lens_mm', 'focus_distance', 'fov'):
        if key in camera:
            _number(camera[key], 'camera.' + key, positive=True)
    if 'fov' in camera and camera['fov'] >= 180:
        raise ValueError('camera.fov must be below 180 degrees')
    if 'fstop' in camera and camera['fstop'] is not None:
        _number(camera['fstop'], 'camera.fstop', minimum=0)
    if 'exposure' in camera:
        _number(camera['exposure'], 'camera.exposure')
    if 'projection' in camera and camera['projection'] not in ('PERSP', 'ORTHO'):
        raise ValueError('camera.projection must be PERSP or ORTHO')


def _validate_studio(studio):
    _object(studio, STUDIO_FIELDS, 'studio')
    for key in ('world_color', 'floor_color'):
        if key in studio:
            _vector(studio[key], 3, 'studio.' + key, minimum=0)
    if 'world_strength' in studio:
        _number(studio['world_strength'], 'studio.world_strength', minimum=0)
    if 'floor_z_m' in studio:
        _number(studio['floor_z_m'], 'studio.floor_z_m')
    if 'floor' in studio and not isinstance(studio['floor'], bool):
        raise ValueError('studio.floor must be a boolean')
    if 'lights' in studio:
        if not isinstance(studio['lights'], list):
            raise ValueError('studio.lights must be a list')
        for light in studio['lights']:
            _object(light, LIGHT_FIELDS, 'studio light')
            if not {'name', 'offset', 'size', 'watts_at_1m_span'} <= set(light):
                raise ValueError('Each studio light requires name, offset, size and watts_at_1m_span')
            if not isinstance(light['name'], str) or not light['name']:
                raise ValueError('Studio light name must be a nonempty string')
            _vector(light['offset'], 3, 'studio light offset')
            _vector(light['size'], 2, 'studio light size', positive=True)
            _number(light['watts_at_1m_span'], 'studio light watts_at_1m_span', minimum=0)
            if 'color' in light:
                _vector(light['color'], 3, 'studio light color', minimum=0)


def _validate_patch(patch):
    _object(patch, SHOT_FIELDS, 'shot override')
    if 'camera' in patch:
        _validate_camera(patch['camera'])
    if 'studio' in patch:
        _validate_studio(patch['studio'])
    for key in ('fit', 'center_visible'):
        if key in patch and not isinstance(patch[key], bool):
            raise ValueError(f'{key} must be a boolean')
    if 'frame_fill' in patch:
        _number(patch['frame_fill'], 'frame_fill', positive=True)
    if 'exposure' in patch:
        _number(patch['exposure'], 'exposure')
    for key in ('include', 'exclude', 'include_patterns', 'exclude_patterns'):
        if key not in patch:
            continue
        value = patch[key]
        if value is None and key in ('include', 'include_patterns'):
            continue
        if not isinstance(value, list) or any(not isinstance(item, str) for item in value):
            raise ValueError(f'{key} must be a list of strings')
        if key.endswith('_patterns'):
            for pattern in value:
                try:
                    re.compile(pattern)
                except re.error as error:
                    raise ValueError(f'{key}: invalid regular expression {pattern!r}') from error


def apply_view_override(shot, patch):
    """Merge one allowed patch without mutating the source shot or the patch."""
    _validate_patch(patch)
    effective = deepcopy(shot)
    for key in sorted(patch):
        value = patch[key]
        if key in ('camera', 'studio'):
            merged = deepcopy(effective.get(key, {}))
            if not isinstance(merged, dict):
                raise ValueError(f'Original shot {key} must be an object')
            if key == 'camera':
                for a, b in (('eye', 'location'), ('lens_mm', 'fov')):
                    if a in value:
                        merged.pop(b, None)
                    if b in value:
                        merged.pop(a, None)
            for field in sorted(value):
                merged[field] = deepcopy(value[field])
            effective[key] = merged
        else:
            effective[key] = deepcopy(value)
    # An explicit shot-level exposure must not be shadowed by the old camera.
    if 'exposure' in patch and 'exposure' not in patch.get('camera', {}):
        effective.get('camera', {}).pop('exposure', None)
    if patch:
        camera = effective.get('camera', {})
        up = camera.get('up', [0., 0., 1.])
        _vector(up, 3, 'effective camera.up')
        up_length = math.hypot(*up)
        if up_length == 0:
            raise ValueError('Camera up must be nonzero')
        eye = camera.get('eye', camera.get('location', [250., -350., 170.]))
        target = camera.get('target')
        if target is not None:
            _vector(eye, 3, 'effective camera.eye')
            _vector(target, 3, 'effective camera.target')
            direction = [a - b for a, b in zip(eye, target)]
            length = math.hypot(*direction)
            if not math.isfinite(length) or length == 0:
                raise ValueError('Camera eye and target must be distinct finite points')
            u = [x / up_length for x in up]
            v = [x / length for x in direction]
            cross = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
            if math.hypot(*cross) < 1e-6:
                raise ValueError('Camera up must not be parallel to viewing direction')
    return effective


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'Duplicate JSON field {key!r}')
        result[key] = value
    return result


def _reject_constant(value):
    raise ValueError(f'Non-finite JSON value {value!r}')


def load_view_overrides(path, shots):
    """Validate the entire file against existing shot names before applying any."""
    if path is None:
        return {}, None
    path = Path(path).resolve()
    raw = path.read_bytes()
    patches = json.loads(raw, object_pairs_hook=_unique_object, parse_constant=_reject_constant)
    if not isinstance(patches, dict):
        raise ValueError('View overrides must be an object keyed by existing shot names')
    unknown = set(patches) - set(shots)
    if unknown:
        raise ValueError(f'View overrides reference unknown shots: {sorted(unknown)}')
    for name, patch in patches.items():
        try:
            apply_view_override(shots[name], patch)
        except ValueError as error:
            raise ValueError(f'Shot {name!r}: {error}') from error
    return patches, {'path': str(path), 'sha256': hashlib.sha256(raw).hexdigest()}
