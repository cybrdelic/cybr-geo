"""Focused library-development fixtures; ordinary builders do not call these."""
import importlib.util
import math
import unittest

from cybrgeo.detail_features import (
    FasteningSpec, GlandSpec, ThreadSpec, fastened_stack,
    form_thread_on_owned_boss, sealed_piston, socket_bolt, threaded_pair,
)
from cybrgeo.solid import Solid, _cq


def common_volume(a, b):
    common = a.shape.intersect(b.shape)
    return common.Volume() if common.Solids() else 0.


class ConstructorDomainTests(unittest.TestCase):
    def test_unsupported_thread_domains_fail_before_native_construction(self):
        invalid = [
            lambda: ThreadSpec(3., .25, 40.),  # exceeds 64 turns
            lambda: ThreadSpec(5., .8, 5., clearance=.3),
            lambda: ThreadSpec(5., .8, 5., female_length=3., female_z=3.),
        ]
        for construct in invalid:
            with self.subTest(construct=construct), self.assertRaises(ValueError):
                construct()

    def test_seal_domain_rejects_consumed_piston_and_negative_section(self):
        for construct in (lambda: GlandSpec(1.5, .03, 4., side='piston'),
                          lambda: GlandSpec(5., .05, -1.)):
            with self.assertRaises(ValueError):
                construct()


@unittest.skipUnless(importlib.util.find_spec('cadquery'), 'install the solid extra')
class NativeCounterpartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = ThreadSpec(5., .8, 7., clearance=.07, wall=1.8)
        cls.pair = threaded_pair(cls.spec)

    def test_shared_thread_and_derived_bolt_preserve_full_engagement(self):
        self.assertEqual(self.pair.male.solid_count, 1)
        self.assertEqual(self.pair.female.solid_count, 1)
        self.assertLess(abs(common_volume(self.pair.male, self.pair.female)), 1e-6)
        # A previous major-radius grip epsilon filled the last thread valleys.
        for grip in (0., 59.6):
            with self.subTest(grip=grip):
                bolt = socket_bolt(self.spec, grip=grip)
                self.assertEqual(bolt.solid_count, 1)
                self.assertLess(abs(common_volume(bolt, self.pair.female)), 1e-6)

    def test_owned_parent_stock_does_not_fill_thread_valleys(self):
        host = Solid(_cq().Solid.makeCylinder(3.5, self.spec.length + 2.))
        formed = form_thread_on_owned_boss(host, self.pair, outer_radius=3.5)
        self.assertEqual(formed.member.solid_count, 1)
        self.assertLess(abs(common_volume(formed.member, self.pair.female)), 1e-6)
        self.assertLess(formed.member.volume, host.volume)

    def test_fastened_stack_constructs_both_actual_receiving_bores(self):
        cq = _cq()
        spec = FasteningSpec(5., .8, 3., 4., nut_thickness=3.5)
        lower = Solid(cq.Solid.makeBox(20., 20., 3., (-10., -10., 0.)))
        upper = Solid(cq.Solid.makeBox(20., 20., 4., (-10., -10., 3.)))
        result = fastened_stack(lower, upper, spec)
        bore_area = math.pi * (2.5 + spec.through_clearance)**2
        self.assertAlmostEqual(result.lower.volume, (400. - bore_area) * 3., places=6)
        self.assertAlmostEqual(result.upper.volume, (400. - bore_area) * 4., places=6)
        self.assertLess(abs(common_volume(result.bolt, result.nut)), 1e-6)

    def test_radial_gland_constructs_the_installed_seal_and_its_receivers(self):
        for side, profile in (('bore', 'rect'), ('piston', 'ellipse')):
            with self.subTest(side=side, profile=profile):
                spec = GlandSpec(5., .06, 1., .15, 5., side, profile)
                result = sealed_piston(Solid.cylinder(5., 10.), Solid.cylinder(8., 10.),
                                       spec, bore_length=10.)
                self.assertLess(abs(common_volume(result.piston, result.seal)), 1e-6)
                self.assertLess(abs(common_volume(result.housing, result.seal)), 1e-6)
                section = (math.pi/4 if profile == 'ellipse' else 1.) * spec.section**2
                expected = 2 * math.pi * (spec.inner_radius + spec.outer_radius) / 2 * section
                self.assertAlmostEqual(result.seal.volume, expected, places=5)


if __name__ == '__main__':
    unittest.main()
