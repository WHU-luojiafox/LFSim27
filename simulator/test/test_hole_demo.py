"""Selected semantic passage bounds used to verify the physical feedback sequence."""
from pathlib import Path
import tempfile
import unittest
import msgpack
import numpy as np
from simulator.hole_traversal_demo import passage_region


class PassageRegionTest(unittest.TestCase):
    def test_region_stays_on_selected_component_and_covers_cell_edges(self):
        terrain=np.zeros((10,10),dtype=np.uint8);terrain[3:6,4:7]=6;terrain[0,0]=6
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'map.msgpack'
            path.write_bytes(msgpack.packb(dict(width=10,height=10,resolution=.1,
                terrain=terrain.tobytes(),direction=bytes(100))))
            axis,entry,exit,cells,resolution=passage_region(path,[.55,.45])
            np.testing.assert_allclose(axis,[1.,0.])
            self.assertAlmostEqual(entry,.4);self.assertAlmostEqual(exit,.7)
            self.assertIn((5,4),cells);self.assertNotIn((0,0),cells)
            self.assertAlmostEqual(resolution,.1)
            with self.assertRaises(ValueError):passage_region(path,[.15,.15])


if __name__=='__main__':unittest.main()
