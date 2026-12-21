"""离线验证步骤 09，不需要 ROS、相机或模型权重。"""
import unittest
from unittest.mock import Mock

import numpy as np

from pick_geometry import View, grasp_moves, place_moves, pregrasp, transfer
from step09 import surface_point
from target_segmentation import segment


class Step09Test(unittest.TestCase):
    def setUp(self):
        self.image = np.zeros((120, 180, 3), np.uint8)
        self.image[30:71, 20:61, 2] = 190
        self.image[30:71, 120:161, 0] = 190
        self.red = self.image[:, :, 2] > 0
        self.blue = self.image[:, :, 0] > 0

    def test_both_layouts_and_commands(self):
        for image, red_x in [(self.image, 40), (self.image[:, ::-1], 139)]:
            with self.subTest(red_x=red_x):
                self.assertEqual(segment(image, 'red').uv, (red_x, 50))
                self.assertEqual(segment(image, 'blue').uv, (red_x + (100 if red_x == 40 else -100), 50))

    def test_yolo_selects_by_color_and_preserves_instance(self):
        larger = self.blue.copy()
        larger[30:71, 115:120] = True
        model = Mock()
        model.instances.return_value = [(self.red, .99), (larger, .81)]
        result = segment(self.image, 'blue', model)
        self.assertEqual(result.confidence, .81)
        np.testing.assert_array_equal(result.mask, larger)

    def test_no_fallback(self):
        model = Mock()
        for instances in [[], [(self.blue, .99)]]:
            model.instances.return_value = instances
            with self.assertRaises(ValueError):
                segment(self.image, 'red', model)

    def test_ambiguous_or_clipped(self):
        self.image[self.blue] = [0, 0, 190]
        with self.assertRaisesRegex(ValueError, '多个'):
            segment(self.image, 'red')
        self.image[self.blue] = 0
        self.image[:30, 20:61, 2] = 190
        with self.assertRaises(ValueError):
            segment(self.image, 'red')

    def test_depth_coverage_and_units(self):
        target = segment(self.image, 'red')
        info = dict(k=[500., 0., 90., 0., 500., 60., 0., 0., 1.], d=[0.]*5)
        frames = np.full((60, *self.red.shape), 250, dtype=np.uint16)
        frames[:12] = 65535
        result = surface_point(frames, info, target)
        self.assertEqual(result['depth_frames'], 48)
        np.testing.assert_allclose(result['camera_mm'], [-25, -5, 250])
        frames[12] = 0
        with self.assertRaises(ValueError):
            surface_point(frames, info, target)
        frames[:30] = 260
        with self.assertRaises(ValueError):
            surface_point(frames, info, target)
        with self.assertRaises(ValueError):
            surface_point(frames[:, :-1], info, target)


class PregraspTest(unittest.TestCase):
    def setUp(self):
        # 垂直俯视，桌面距相机 180 mm，圆柱顶面距相机 160 mm。
        v, u = np.indices((480, 640))
        self.mask = (u-440)**2 + (v-180)**2 <= 60**2
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[self.mask, 2] = 190
        k = np.array([[600., 0., 320.], [0., 600., 240.], [0., 0., 1.]])
        camera = np.diag([1., -1., -1., 1.])
        self.view = View(image, np.where(self.mask, 160., 180.), k, camera)
        self.args = np.array([0., 0., 1.]), camera[:3, :3], self.mask

    def test_local_table(self):
        top, height = self.view.pregrasp_cylinder(np.array([32., 16., -171.]), *self.args)
        np.testing.assert_allclose(top, [32., 16., -160.], atol=.3)
        self.assertAlmostEqual(height, 20.)

    def test_route_heights_follow_the_table(self):
        normal = np.array([0., .1, np.sqrt(.99)])
        rotation = np.diag([1., -1., -1.])
        top = np.array([190., -220., -52.])
        ring = np.array([120., -285., -72.])
        route = (pregrasp(top, rotation, normal), *grasp_moves(top, 21., rotation, normal),
                 transfer(ring, rotation, normal), *place_moves(ring, rotation, normal))
        self.assertEqual([m.name for m in route],
                         ['pre', 'near', 'pick', 'proof_lift', 'clear', 'transfer', 'lower', 'withdraw'])
        heights = [(m.position-m.base) @ normal for m in route]
        self.assertTrue(all(h > m.minimum for h, m in zip(heights, route)))
        np.testing.assert_allclose(heights[1:5], [40., 13., 28., 105.])
        np.testing.assert_allclose(heights[-2:], [29., 109.])

    def test_reject_shift_and_missing_depth(self):
        with self.assertRaisesRegex(ValueError, '目标位置变化'):
            self.view.pregrasp_cylinder(np.array([20., 16., -171.]), *self.args)
        self.view.cloud[self.mask] = self.view.origin
        with self.assertRaisesRegex(ValueError, '缺少圆柱顶面'):
            self.view.pregrasp_cylinder(np.array([32., 16., -171.]), *self.args)

    def test_no_deeper_search(self):
        with self.assertRaisesRegex(ValueError, '缺少圆柱顶面'):
            self.view.pregrasp_cylinder(np.array([32., 16., -149.]), *self.args)


if __name__ == '__main__':
    unittest.main()
