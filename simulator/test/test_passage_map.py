"""Keep the measured west opening and semantic side-wall data consistent."""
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


if __name__ == '__main__':
    unittest.main()
