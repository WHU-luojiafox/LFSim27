"""Sensor layout edge cases relevant to Gazebo -> small_glim integration."""
import struct
import unittest
import numpy as np

from sensor_msgs.msg import PointCloud2, PointField
from simulator.lidar_preprocess import prepare_scan, collision_shapes


class ScanLayoutTest(unittest.TestCase):
    def test_organized_scan_with_padding_and_missing_returns(self):
        cloud = PointCloud2()
        cloud.header.frame_id = 'lidar_link'
        cloud.header.stamp.sec, cloud.header.stamp.nanosec = 13, 500000000
        cloud.height, cloud.width = 2, 3
        cloud.point_step, cloud.row_step = 16, 56
        cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
        raw = bytearray(cloud.height*cloud.row_step)
        values = [(1., 2., 3., 10.), (float('inf'), 0., 0., 20.),
                  (4., 5., 6., 30.), (7., 8., 9., 40.),
                  (0., float('nan'), 0., 50.), (10., 11., 12., 60.)]
        for i, value in enumerate(values):
            struct.pack_into('<4f', raw, (i//3)*56+(i%3)*16, *value)
        cloud.data = bytes(raw)
        output = prepare_scan(cloud)
        self.assertEqual((output.height, output.width, output.row_step), (1, 4, 80))
        self.assertEqual(output.header, cloud.header)
        self.assertEqual(bytes(cloud.data), bytes(raw))
        self.assertEqual([f.name for f in output.fields], ['x', 'y', 'z', 'intensity', 'time'])
        rows = [struct.unpack_from('<5f', bytes(output.data), i*20) for i in range(4)]
        self.assertEqual(rows, [values[i]+(0.,) for i in (0, 2, 3, 5)])
        self.assertTrue(output.is_dense)

    def test_truncated_buffer_is_rejected(self):
        cloud = PointCloud2(height=2, width=3, point_step=12, row_step=36)
        cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i, k in enumerate(('x', 'y', 'z'))]
        cloud.data = bytes(40)
        with self.assertRaises(ValueError):
            prepare_scan(cloud)

    def test_self_filter_uses_the_sensor_mount_transform(self):
        cloud=PointCloud2(height=1,width=2,point_step=12,row_step=24)
        cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
                      for i,k in enumerate(('x','y','z'))]
        cloud.data=struct.pack('<6f',.1,0.,.05,1.,0.,0.)
        mount=np.eye(4);mount[:3,3]=[.2,0.,.1]
        output=prepare_scan(cloud,mount,[.45,-.2,.3])
        self.assertEqual(output.width,1)
        self.assertAlmostEqual(struct.unpack_from('<f',bytes(output.data))[0],1.)

    def test_link_masks_follow_fold_and_preserve_near_wall(self):
        import xml.etree.ElementTree as ET
        from description.imported import resolve_resource
        from description.model import load_config
        from description.inspection import joint_transforms
        model = load_config(resolve_resource('package://description/config/desktop_robot.yaml'))
        shapes = collision_shapes(model)
        robot = ET.parse(model['_urdf_file']).getroot()
        for amount in (0., .5, 1.):
            angles = {model['roles'][role]['joint']: amount*value
                      for role, value in model['calibration']['fold_down'].items()}
            transforms = joint_transforms(robot, angles)
            sensor_body = np.linalg.inv(transforms[model['sensors']['lidar']['link']])
            masks, points = [], []
            for link, (pose, shape) in shapes.items():
                tf = sensor_body @ transforms[link] @ pose
                masks.append((tf, shape))
                centre = (shape['lo']+shape['hi'])/2. if shape['shape']=='mesh' else np.zeros(3)
                # Use a guaranteed interior convex combination of mesh vertices.
                if shape['shape']=='mesh':
                    from description.inspection import stl_vertices
                    centre = stl_vertices(resolve_resource(shape['uri'])).mean(axis=0)
                points.append(tf[:3,:3] @ centre + tf[:3,3])
            wall = sensor_body @ np.array([.40, 0., 0., 1.])
            points.append(wall[:3])
            cloud = PointCloud2(height=1, width=len(points), point_step=12, row_step=12*len(points))
            cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
                          for i,k in enumerate(('x','y','z'))]
            cloud.data = np.asarray(points, dtype='<f4').tobytes()
            output = prepare_scan(cloud, self_masks=masks)
            self.assertEqual(output.width, 1, 'own links removed, 40 cm wall retained at pose '+str(amount))
            np.testing.assert_allclose(struct.unpack_from('<3f', bytes(output.data)), wall[:3], atol=1.e-6)


if __name__ == '__main__':
    unittest.main()
