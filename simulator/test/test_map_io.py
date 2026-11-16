"""Coordinate and persistence contracts for reusable localization maps."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from simulator.map_io import atomic_json, export_aligned_map, read_xyz_pcd, write_xyz_pcd


class MapExportTest(unittest.TestCase):
    def test_export_applies_rotation_and_translation_and_preserves_original(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/'checkpoints/mapping_1.pcd'
            source.parent.mkdir()
            points = np.array([[1., 2., 3.], [-2., .5, 0.]])
            write_xyz_pcd(source, points, 'slam_odom')
            digest = hashlib.sha256(source.read_bytes()).hexdigest()
            atomic_json(str(source)+'.json', {'frame_id':'slam_odom','stamp_s':12.,'generation':1})
            transform = np.array([[0.,-1.,0.,4.],[1.,0.,0.,5.],[0.,0.,1.,.2],[0.,0.,0.,1.]])
            metadata = export_aligned_map(str(source),transform,'map',{'method':'test'})
            np.testing.assert_allclose(read_xyz_pcd(metadata['pcd']), [[2.,6.,3.2],[3.5,3.,.2]],atol=1.e-6)
            self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(),digest)
            self.assertEqual(metadata['source_frame'],'slam_odom')
            self.assertEqual(metadata['frame_id'],'map')
            self.assertEqual((source.parent.parent/'mapping_map.pcd').resolve(),Path(metadata['pcd']))
            self.assertEqual(json.loads(Path(metadata['pcd']+'.json').read_text())['T_target_source'],transform.tolist())

    def test_nonrigid_transform_and_truncated_pcd_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/'map.pcd'
            write_xyz_pcd(source,np.array([[1.,2.,3.]]),'slam_odom')
            atomic_json(str(source)+'.json',{'frame_id':'slam_odom'})
            with self.assertRaises(ValueError):
                export_aligned_map(source,np.diag([2.,1.,1.,1.]),'map',{})
            source.write_bytes(source.read_bytes()[:-4])
            with self.assertRaises(ValueError):
                read_xyz_pcd(source)


if __name__=='__main__':unittest.main()
