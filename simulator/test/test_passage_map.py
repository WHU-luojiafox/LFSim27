"""Keep measured openings and semantic side-wall data consistent."""
from pathlib import Path
import math
import unittest

import msgpack
import numpy as np
import yaml

from description.model import load_config
from simulator.integration import navigation_overrides


class WestPassageMapTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package = Path(__file__).parents[1]
        cls.config = yaml.safe_load((package/'config/autonomy.yaml').read_text())
        data = msgpack.unpackb((package/'resource/maps/RMUC2027_V1.0.0.msgpack').read_bytes(), raw=False)
        cls.resolution = data['resolution']
        cls.terrain = np.frombuffer(data['terrain'], np.uint8).reshape(data['height'], data['width'])
        cls.direction = np.frombuffer(data['direction'], np.uint8).reshape(cls.terrain.shape)

    def test_physical_side_walls_are_obstacles_even_if_previously_labelled_hole(self):
        # Points are inside the two wall solids in the field collision STL.
        for x in (8.864476, 9.764478):
            row, col = int(2.91/self.resolution), int(x/self.resolution)
            self.assertEqual(self.terrain[row, col], 1)
            self.assertEqual(self.direction[row, col], 0)
        # The demo selector must still choose the real traversable opening.
        row, col = int(2.775/self.resolution), int(9.375/self.resolution)
        self.assertEqual(self.terrain[row, col], 6)

    def test_measured_clearance_reaches_native_navigation(self):
        model = load_config(Path(__file__).parents[2]/'description/config/desktop_robot.yaml')
        params, geometry = navigation_overrides(model, self.config)
        name = 'west_low_passage'
        self.assertIn(name, params.get('omni.tunnel_names', []))
        tunnel = self.config['navigation']['hole']['tunnels'][name]
        self.assertAlmostEqual(tunnel['width'], .8, places=5)
        self.assertGreater(tunnel['width'], geometry['width']+2*self.config['navigation']['clearance'])
        self.assertAlmostEqual(abs(tunnel['yaw']), math.pi/2)
        for key, value in tunnel.items():
            self.assertEqual(params['omni.tunnels.'+name+'.'+key], value)

        # Whole HOLE cells at the post section must remain within real inner walls.
        row = int(2.91/self.resolution)
        cols = np.flatnonzero(self.terrain[row, 175:201] == 6)+175
        self.assertGreater(len(cols), 0)
        self.assertGreaterEqual(cols.min()*self.resolution, tunnel['x']-tunnel['width']/2-1.e-6)
        self.assertLessEqual((cols.max()+1)*self.resolution, tunnel['x']+tunnel['width']/2+1.e-6)

    def test_all_measured_centers_clear_the_complete_folded_body(self):
        model = load_config(Path(__file__).parents[2]/'description/config/desktop_robot.yaml')
        _, geometry = navigation_overrides(model, self.config)
        margin = self.config['navigation']['clearance']
        hx, hy = geometry['length']/2+margin, geometry['width']/2+margin
        for name, tunnel in self.config['navigation']['hole']['tunnels'].items():
            with self.subTest(passage=name):
                c, s = abs(math.cos(tunnel['yaw'])), abs(math.sin(tunnel['yaw']))
                ex, ey = hx*c+hy*s, hx*s+hy*c
                left = math.floor((tunnel['x']-ex)/self.resolution)
                right = math.floor((tunnel['x']+ex)/self.resolution)
                bottom = math.floor((tunnel['y']-ey)/self.resolution)
                top = math.floor((tunnel['y']+ey)/self.resolution)
                footprint = self.terrain[bottom:top+1, left:right+1]
                self.assertEqual(int(np.count_nonzero(footprint == 1)), 0,
                                 'Obstacle labels intrude into the measured folded-body corridor')

    def test_actual_door_post_cells_stay_occupied(self):
        for name, tunnel in self.config['navigation']['hole']['tunnels'].items():
            normal = np.array([-math.sin(tunnel['yaw']), math.cos(tunnel['yaw'])])
            center = np.array([tunnel['x'], tunnel['y']])
            for side in (-1, 1):
                with self.subTest(passage=name, side=side):
                    point = center+side*(tunnel['width']/2+.012)*normal
                    row, col = np.floor(point/self.resolution).astype(int)[::-1]
                    self.assertEqual(self.terrain[row, col], 1)
                    self.assertEqual(self.direction[row, col], 0)

    def test_south_outer_approach_clears_reported_body_poses(self):
        # These poses were rejected before the fold point in the 2026-11-17
        # run. Posed collision STL confirms continuous platform support and
        # no obstacle above it within the complete upright body footprint.
        model = load_config(Path(__file__).parents[2]/'description/config/desktop_robot.yaml')
        _, geometry = navigation_overrides(model, self.config)
        margin = self.config['navigation']['clearance']
        hx, hy = geometry['length']/2+margin, geometry['width']/2+margin
        for x, y in ((12.43, 1.05), (12.40, 1.06), (12.38, 1.05)):
            with self.subTest(x=x, y=y):
                left = math.floor((x-hx)/self.resolution)
                right = math.floor((x+hx)/self.resolution)
                bottom = math.floor((y-hy)/self.resolution)
                top = math.floor((y+hy)/self.resolution)
                footprint = self.terrain[bottom:top+1, left:right+1]
                self.assertEqual(int(np.count_nonzero(footprint == 1)), 0,
                                 'False obstacles block the physical south outer approach')

    def test_inner_passages_share_stations_with_independent_control_lines(self):
        model = load_config(Path(__file__).parents[2]/'description/config/desktop_robot.yaml')
        params, _ = navigation_overrides(model, self.config)
        names = ['south_inner_low_passage', 'north_inner_low_passage']
        enabled = [name for name in params['omni.tunnel_names']
                   if params.get('omni.tunnels.'+name+'.ramp.enabled')]
        self.assertEqual(enabled, names)
        self.assertGreater(params['path_planner.ramp_passage.transform_time_estimate'], 0.)
        for name, desired_y in zip(names, (2.025, 13.975)):
            prefix = 'omni.tunnels.'+name+'.'
            self.assertEqual(params[prefix+'ramp.entry'], params['omni.tunnels.'+names[0]+'.ramp.entry'])
            self.assertEqual(params[prefix+'ramp.exit'], params['omni.tunnels.'+names[0]+'.ramp.exit'])
            self.assertAlmostEqual(params[prefix+'y']
                                   + math.cos(params[prefix+'yaw'])*params[prefix+'ramp.control_offset'],
                                   desired_y, places=6)
            self.assertEqual(params[prefix+'ramp.lateral_tolerance'], .004)

    def test_north_inner_ramp_boundary_matches_its_south_counterpart(self):
        start, stop = 288, 297
        north_boundary = self.terrain[273, start:stop]
        south_boundary = self.terrain[319-273, 560-stop:560-start][::-1]
        np.testing.assert_array_equal(north_boundary, south_boundary)
        np.testing.assert_array_equal(north_boundary, [2, 2, 2, 2, 2, 2, 0, 0, 0])
        self.assertTrue(np.all(self.terrain[272, start:stop] == 1))


if __name__ == '__main__':
    unittest.main()
