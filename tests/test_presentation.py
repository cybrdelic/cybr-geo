"""Rigid-placement and public-namespace compatibility fixtures."""
import importlib.util
import unittest

import numpy as np
import cybrgeo
from cybrgeo.interface_graph import Feature as ConstructiveFeature
from cybrgeo.mates import Feature as LegacyFeature
from cybrgeo.presentation import Part, rotation, translation
from cybrgeo.solid import Solid


class PublicNamespaceTests(unittest.TestCase):
    def test_existing_root_feature_keeps_its_meaning(self):
        self.assertIs(cybrgeo.Feature, LegacyFeature)
        self.assertIsNot(cybrgeo.Feature, ConstructiveFeature)

    def test_rotation_rejects_degenerate_or_nonfinite_axes(self):
        for axis, angle in (((0, 0, 0), 45.), ((1, 0, float('nan')), 10.), ((0, 0, 1), float('inf'))):
            with self.assertRaises(ValueError):
                rotation(axis, angle)
        with self.assertRaises(ValueError):
            translation(x=float('nan'))


@unittest.skipUnless(importlib.util.find_spec('cadquery'), 'install the solid extra')
class NativePlacementTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.solid = Solid.box((1., 2., 3.))

    def test_rigid_pose_is_copied_and_cannot_mutate_after_publication(self):
        frame = translation(1, 2, 3) @ rotation((1, 2, 3), 37.)
        part = Part('fixture', self.solid, 'steel', frame)
        frame[0, 3] = 20.
        self.assertEqual(part.matrix[0, 3], 1.)
        self.assertIs(part.solid, self.solid)
        with self.assertRaises(ValueError):
            part.matrix[0, 3] = 7.

    def test_scale_and_reflection_cannot_be_published_as_rigid_poses(self):
        for scale in (1.000001, -1.):
            frame = np.eye(4)
            frame[0, 0] = scale
            with self.assertRaises(ValueError):
                Part('fixture', self.solid, 'steel', frame)


if __name__ == '__main__':
    unittest.main()
