import unittest
import numpy as np
from perception.spatial import surface, relations


class SpatialTests(unittest.TestCase):
    def setUp(self):
        self.points = np.array([[x, y, 900.] for x in range(21) for y in range(11)])
        self.plane = dict(status='estimated', normal=[0, 0, -1], offset_mm=1000)

    def test_plane(self):
        s = surface(self.points, 1, self.plane)
        self.assertEqual(s['visible_extent_mm'], [20, 10])
        self.assertEqual(s['height_over_table_mm'], 100)
        self.assertEqual(s['long_axis_deg'], 0)
        self.assertNotIn('height_over_table_mm', surface(self.points, 1, {}))
        self.points[:, 1] *= 2
        self.assertIsNone(surface(self.points, 1, self.plane)['long_axis_deg'])

    def test_reject(self):
        for p, f in [(self.points[:0], 1), (self.points, .2)]:
            self.assertNotIn('sample_xyz_mm', surface(p, f, self.plane))
        self.points[:100, 2] += 100
        self.assertEqual(surface(self.points, 1, self.plane)['status'], 'large_depth_spread')

    def test_relative(self):
        a = dict(id='a', bbox_rgb_undistorted_xyxy=[0,0,10,10], surface=surface(self.points, 1, self.plane))
        b = dict(id='b', bbox_rgb_undistorted_xyxy=[20,0,30,10], surface={})
        pair = relations([a,b])[0]
        self.assertIsNone(pair['surface_delta_xyz_mm'])
        self.assertEqual(pair['image_box_center_direction'], ['right', 'aligned'])
        b['surface'] = surface(self.points+[20,0,-10], 1, self.plane)
        self.assertEqual(relations([a,b])[0]['surface_delta_xyz_mm'], [20,0,-10])
