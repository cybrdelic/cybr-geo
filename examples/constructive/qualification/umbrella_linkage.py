"""Reproduce named PLUVIA linkage and latch development fixtures.

Run explicitly after construction benchmarks:
    python -m examples.constructive.qualification.umbrella_linkage

Only the canonical rib, stretcher, runner, shaft and their named pins are
constructed. No complete product graph, renderer, arbitrary part-pair search,
or runtime assembly gate is used. Volumes are summed over actual common
solids; an edge or face contact is never reported as cubic millimetres.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
from math import dist
from pathlib import Path
from time import perf_counter


ROOT = Path(__file__).resolve().parents[3]
DEFAULT_OUTPUT = ROOT / 'build' / 'constructive' / 'evidence' / 'umbrella_linkage.json'


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _contact(name, left, right, *, minimum_gap=None, seated=False,
             obstructed=False, overlap_tolerance=1e-6):
    common = left.intersect(right)
    common_solids = common.Solids()
    volume = sum(float(solid.Volume()) for solid in common_solids)
    distance = float(left.distance(right))
    if obstructed:
        passed = volume > 1e-4
    else:
        passed = volume <= overlap_tolerance
        if minimum_gap is not None:
            passed = passed and distance >= minimum_gap
        if seated:
            passed = passed and distance <= 5e-4
    return {
        'interface': name,
        'common_native_solids': len(common_solids),
        'sum_common_solid_volume_mm3': volume,
        'minimum_distance_mm': distance,
        'required_minimum_gap_mm': minimum_gap,
        'nominal_seat_contact_expected': seated,
        'positive_material_obstruction_expected': obstructed,
        'overlap_tolerance_mm3': overlap_tolerance,
        'passed': passed,
    }


def run():
    started = perf_counter()
    # Lazy imports keep --help and source compilation free of native work.
    from ..features import umbrella_features as family

    source = Path(family.__file__).resolve()
    before = _sha(source)
    spec = family.UmbrellaSpec()
    layout = family.layout(spec)
    rib = family.rib_geometry(spec)['rib']
    stretcher = family.stretcher_geometry(spec)['stretcher']
    runner = family.runner_geometry(spec)
    shaft = family.shaft_geometry(spec)['shaft']
    definitions = {
        'rib': rib,
        'stretcher': stretcher,
        'runner': runner['runner'],
        'shaft': shaft,
        'latch_leaf': runner['latch_leaf'],
        'latch_pin': runner['latch_pin'],
    }
    solid_counts = {name: solid.solid_count for name, solid in definitions.items()}
    checks = [
        _contact('round rib and owned eye / received stretcher outer fork',
                 rib.shape, stretcher.shape, minimum_gap=.149),
        _contact('runner clevis / stretcher inner eye',
                 runner['runner'].shape, stretcher.shape, minimum_gap=.299),
    ]
    placements = []
    # These are the two explicitly authored local pin interfaces. The widths
    # match the 7 mm outer fork and 6.4 mm runner fork, not inferred bounds.
    for name, key, width, counterpart, counterpart_gap in (
        ('outer_link', 'rib_link', 7., rib.shape, .099),
        ('runner', 'runner_link', 6.4, runner['runner'].shape, None),
    ):
        position = tuple(layout[key])
        native = family.rivet_geometry(width)
        pin = native.shape.translate(position)
        solid_counts[name + '_pin'] = native.solid_count
        placements.append({
            'pin': name,
            'layout_authority': key,
            'center_mm': position,
            'axis': [0., 1., 0.],
            'stem_width_mm': width,
            'stem_radius_mm': 1.,
            'receiving_bore_radius_mm': 1.1,
        })
        checks.append(_contact(
            name + ' pin / stretcher receiving bore and outer head seats',
            pin, stretcher.shape, minimum_gap=.099 if name == 'runner' else None,
            seated=name == 'outer_link'))
        checks.append(_contact(
            name + ' pin / ' + ('rib bore' if name == 'outer_link' else 'runner bore and head seats'),
            pin, counterpart, minimum_gap=counterpart_gap, seated=name == 'runner'))

    leaf = runner['latch_leaf'].shape
    body = runner['runner'].shape
    root_pin = runner['latch_pin'].shape
    checks.extend((
        _contact('latch leaf / actual shaft receiving window',
                 leaf, shaft.shape, minimum_gap=.199),
        _contact('installed latch ledge / runner pocket roof',
                 leaf, body, seated=True),
        _contact('runner sliding bore / shaft',
                 body, shaft.shape, minimum_gap=.199),
        _contact('latch root pin / shaft bore',
                 root_pin, shaft.shape, minimum_gap=.099),
        _contact('latch root pin / spring root bore',
                 root_pin, leaf, minimum_gap=.099),
        _contact('runner translated down 0.1 mm / actual latch ledge',
                 body.translate((0., 0., -.1)), leaf, obstructed=True),
    ))
    actual_length = dist(layout['rib_link'], layout['runner_link'])
    length_closed = abs(actual_length - spec.stretcher_length) < 1e-10
    unchanged = _sha(source) == before
    all_passed = (all(check['passed'] for check in checks)
                  and all(count == 1 for count in solid_counts.values())
                  and length_closed and unchanged)
    versions = {}
    for package in ('cadquery', 'cadquery-ocp'):
        versions[package] = importlib.metadata.version(package)
    return {
        'schema': 'cybrgeo.umbrella_named_linkage_qualification.v1',
        'fixture_scope': 'One canonical rib/stretcher, two named hinge pins, runner sliding bore '
                         'and installed latch with its root pin; no whole-product pair scan.',
        'all_passed': all_passed,
        'test_count': len(checks),
        'native_solid_counts': solid_counts,
        'declared_stretcher_length_mm': spec.stretcher_length,
        'constructed_pin_center_distance_mm': actual_length,
        'stretcher_length_closed': length_closed,
        'layout_authority': layout,
        'pin_placements': placements,
        'latch_root_pin_authority': {
            'center_mm': [0., 0., layout['latch_top'] - 31.],
            'axis': [1., 0., 0.],
            'stem_width_mm': 15.4,
            'stem_radius_mm': .75,
            'receiving_bore_radius_mm': .85,
        },
        'results': checks,
        'source_sha256': before,
        'source_unchanged_at_completion': unchanged,
        'qualification_source_sha256': _sha(Path(__file__)),
        'native_versions': versions,
        'elapsed_seconds': perf_counter() - started,
        'qualification_is_build_gate': False,
        'not_established': [
            'Full folding trajectory or cloth dynamics',
            'Spring force, friction, preload, strength or fatigue',
            'Other constructor families or arbitrary parameter combinations',
            'A continuous collision certificate from the single displaced latch sample',
        ],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args(argv)
    result = run()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result, indent=2), flush=True)
    if not result['all_passed']:
        parser.exit(1, f'Named linkage fixture failed; see {args.output}\n')


if __name__ == '__main__':
    main()
