"""Focused development regressions, never called by product construction."""
import importlib.util
import unittest
import numpy as np
from cybrgeo.presentation import Part,Bundle,translation
from cybrgeo.solid import Solid
from cybrgeo.interface_graph import InterfaceGraph,Interface,Feature
from cybrgeo.detail_scene import NativeScene,DetailPolicy,FeatureScope,ResidencyExceeded


@unittest.skipUnless(importlib.util.find_spec('cadquery'), 'install the solid extra')
class SceneDeliveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.shape=Solid.box((4,6,8))

    def graph(self):
        self.calls={'moving':0,'fixed':0}
        def moving(d):
            self.calls['moving']+=1
            return Bundle((Part('moving',self.shape,'steel',translation(x=d['x'])),))
        def fixed(d):
            self.calls['fixed']+=1
            return Bundle((Part('fixed',self.shape,'steel',translation(y=20)),))
        return InterfaceGraph({'x':Interface(0.)},{'moving':Feature(('x',),moving),
                            'fixed':Feature((),fixed)},max_affected=1,max_edges=1)

    def scene(self,graph):
        scene=NativeScene({'moving':FeatureScope(('assembly','moving'),1),
                           'fixed':FeatureScope(('assembly','fixed'),1)},max_bytes=1048576)
        scene.initialize(graph)
        return scene

    def test_pose_delta_retains_other_scope_and_native_resource(self):
        graph=self.graph();scene=self.scene(graph)
        before={x.identity:x for x in scene.requested_instances()}
        receipt=graph.edit({'x':3.})
        delta=scene.update(graph,receipt)
        after={x.identity:x for x in scene.requested_instances()}
        self.assertEqual(delta.visited_features,('moving',))
        self.assertEqual(len(delta.new_resources),0)
        self.assertEqual(self.calls,{'moving':2,'fixed':1})
        self.assertIs(before['fixed/fixed'],after['fixed/fixed'])
        self.assertIs(before['moving/moving'].resource,after['moving/moving'].resource)
        self.assertEqual(after['moving/moving'].matrix[0,3],3.)

    def test_refine_one_feature_preserves_other_feature_identity(self):
        graph=self.graph();scene=self.scene(graph)
        fixed=scene.requested_instances(('assembly','fixed'))[0]
        delta=scene.refine(graph,'moving',DetailPolicy(.005,.06))
        self.assertEqual(delta.visited_features,('moving',))
        self.assertEqual(len(delta.new_resources),1)
        self.assertIs(fixed,scene.requested_instances(('assembly','fixed'))[0])
        self.assertEqual(scene.revision,0)

    def test_failed_publication_leaves_scene_revision(self):
        graph=self.graph();scene=self.scene(graph)
        fixed=scene.requested_instances(('assembly','fixed'))[0]
        scene.max_bytes=1024
        with self.assertRaises(ResidencyExceeded):
            scene.refine(graph,'moving',DetailPolicy(.005,.06))
        self.assertEqual(scene.revision,0)
        self.assertIs(fixed,scene.requested_instances(('assembly','fixed'))[0])
        self.assertEqual(scene.scopes['moving'].policy,DetailPolicy())

    def test_stale_edit_cannot_overwrite_scene(self):
        graph=self.graph();scene=self.scene(graph)
        old=graph.edit({'x':1.});graph.edit({'x':2.})
        with self.assertRaises(ValueError):scene.update(graph,old)
        self.assertEqual(scene.revision,0)

    def test_same_curve_display_has_explicit_finer_native_fallback(self):
        import cadquery as cq
        from cybrgeo.sweep_display import round_sweep_display
        from cybrgeo.detail_scene import representation_arrays
        edge=cq.Edge.makeLine((0,0,0),(0,0,5))
        body=Solid(cq.Solid.makeCylinder(1.,5.))
        display=round_sweep_display(edge,1.,segment_length=.25,sides=16,reference_axis=(1,0,0))
        part=Part('pipe',body,'steel',display=display)
        _,_,coarse=representation_arrays(part,DetailPolicy(.025,.4))
        _,_,fine=representation_arrays(part,DetailPolicy(.002,.06))
        self.assertEqual(coarse['method'],'same_native_curve_sampled_display')
        self.assertFalse(coarse['continuous_surface_error_bound_claim'])
        self.assertEqual(fine['method'],'native_brep_face_tessellation')
        self.assertIn('finer',fine['fallback_reason'])


if __name__=='__main__':unittest.main(verbosity=2)
