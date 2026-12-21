"""Run inside ROS 2 Humble with the workspace sourced, using only temporary bags."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry as OdomMsg
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField
from scipy.spatial.transform import Rotation
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import pipeline
from bag_to_pcd import export, pcd_data
from geometry import Odometry, StaticTree, fixed_offsets, transform


def samples():
    # Large epoch, unsorted odometry, one exact match, one interpolated match,
    # two unbracketed scans, one large gap and one empty scan.
    for ms in [20, 10, 51]:
        odom = OdomMsg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'front_mid360'
        odom.pose.pose.position.x = (ms - 10) / 10
        odom.pose.pose.orientation.w = 1.0
        if ms == 20:
            odom.pose.pose.orientation.w = 0.5
            odom.pose.pose.orientation.z = 3**0.5 / 2
        yield '/lidar_odometry', ms, odom
    xyz = np.array([[x / 10, y / 10, 0.5] for x in range(20, 41)
                    for y in range(10, 21)] + [[np.nan, 0, 0], [100, 0, 0]], dtype='<f4')
    for ms in [5, 10, 15, 20, 35, 55]:
        scan = PointCloud2()
        scan.header.frame_id = 'odom'
        scan.fields = [PointField(name=k, offset=i * 4, datatype=7, count=1)
                       for i, k in enumerate('xyz')]
        scan.point_step = 12
        scan.height = 1
        scan.width = 0 if ms == 20 else len(xyz)
        scan.row_step = scan.point_step * scan.width
        scan.data = xyz[:scan.width].tobytes()
        yield '/registered_scan', ms, scan


def write_bag(bag, static=False, with_mount=True):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic, name in [('/registered_scan', 'sensor_msgs/msg/PointCloud2'),
                        ('/lidar_odometry', 'nav_msgs/msg/Odometry')]:
        writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type=name, serialization_format='cdr'))
    if with_mount:
        writer.create_topic(rosbag2_py.TopicMetadata(name='/tf_static', type='tf2_msgs/msg/TFMessage',
                                                     serialization_format='cdr'))
        base = TransformStamped()
        base.header.frame_id = 'base_footprint'
        base.child_frame_id = 'chassis'
        base.transform.rotation.w = 1.0
        base.transform.translation.z = 0.0765
        tf = TransformStamped()
        tf.header.frame_id = 'chassis'
        tf.child_frame_id = 'front_mid360'
        rotation = Rotation.from_euler('xyz', [0, np.pi / 4, -np.pi / 4])
        q = tf.transform.rotation
        q.x, q.y, q.z, q.w = rotation.as_quat().tolist()
        tr = tf.transform.translation
        tr.x, tr.y, tr.z = 0.18789, -0.18789, 0.13221
        transforms = TFMessage(transforms=[base, tf])
        writer.write('/tf_static', serialize_message(transforms), 1699999999999999999)
    for index, (topic, ms, msg) in enumerate(samples()):
        if static and topic == '/lidar_odometry':
            msg.child_frame_id = 'chassis'
        msg.header.stamp.sec = 1700000000
        msg.header.stamp.nanosec = ms * 1000000 + 17
        writer.write(topic, serialize_message(msg), 1700000000000000000 + index)


class MappingTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.bag = self.root / 'bag'
        self.config = pipeline.load_config(pipeline.DEFAULT_CONFIG)

    def test_static_tree(self):
        tree = StaticTree()
        a = transform([1, 0, 0], Rotation.from_euler('z', 90, degrees=True).as_matrix())
        b = transform([1, 0, 0], np.eye(3))
        tree.add('base', 'joint', a)
        tree.add('joint', 'lidar', b)
        tree.add('joint', 'lidar', b)
        np.testing.assert_allclose(tree.lookup('base', 'lidar')[:3, 3], [1, 1, 0])
        np.testing.assert_allclose(tree.lookup('lidar', 'base'), np.linalg.inv(a @ b), atol=1e-9)
        with self.assertRaises(ValueError):
            tree.lookup('gimbal', 'lidar')
        with self.assertRaises(ValueError):
            tree.add('other', 'lidar', b)

    def test_validation(self):
        self.config['frames']['base'] = 'chassis'
        with self.assertRaises(ValueError):
            fixed_offsets(self.config)
        self.config['extrinsic_T'] = [0, 0, 0]
        self.config['extrinsic_R'][0] = -1
        with self.assertRaises(ValueError):
            fixed_offsets(self.config)
        index = Odometry({0: np.eye(4), 10: np.eye(4)}, 0)
        self.assertEqual(index.at(5)[1], 'gap')
        self.assertEqual(index.at(10)[1], 'exact')

    def test_sync_and_viewpoint(self):
        write_bag(self.bag)
        stats = export(self.bag, self.config, self.root)
        self.assertEqual([stats[k] for k in ('scans', 'exact', 'interpolated', 'outside',
                                             'gap', 'empty', 'frames', 'points')],
                         [6, 2, 1, 2, 1, 1, 2, 462])
        with (self.root / 'pcd/000001.pcd').open('rb') as stream:
            header = [stream.readline() for _ in range(10)]
            vp = np.fromstring(header[7].decode().removeprefix('VIEWPOINT '), sep=' ')
            np.testing.assert_allclose(vp[:3], [0.5 - 0.011 / 2 + 0.02329 * 3**0.5 / 2,
                                              -0.011 * 3**0.5 / 2 - 0.02329 / 2, 0.04412])
            np.testing.assert_allclose(vp[3:], [3**0.5 / 2, 0, 0, 0.5])
            np.testing.assert_allclose(np.fromfile(stream, '<f4', count=3), [2, 1, 0.5])
        self.config['frames']['world'] = 'wrong'
        with self.assertRaises(ValueError):
            export(self.bag, self.config)

    def test_bag_static_offset(self):
        write_bag(self.bag, static=True)
        self.config['frames']['base'] = 'chassis'
        self.config['extrinsic_T'] = [0, 0, 0]
        stats = export(self.bag, self.config)
        self.assertEqual(stats['base_from_sensor'][0][3], 0.18789)
        self.assertAlmostEqual(stats['base_from_sensor'][2][3], 0.13221)
        self.assertAlmostEqual(stats['mount_base_from_sensor'][2][3], 0.20871)
        self.config['topics']['tf_static'] = '/missing'
        with self.assertRaisesRegex(ValueError, '/missing'):
            export(self.bag, self.config)

    def test_missing_mount(self):
        write_bag(self.bag, with_mount=False)
        with self.assertRaisesRegex(ValueError, '/tf_static'):
            export(self.bag, self.config)

    def test_pipeline(self):
        write_bag(self.bag)
        old = pipeline.DATA
        pipeline.DATA = self.root
        self.addCleanup(setattr, pipeline, 'DATA', old)
        self.config['map_transform'] = [10, 20, 0, 0, 0, np.pi / 2]
        self.config['grid']['resolution'] = 0.125  # Include the exact maximum cell boundary.
        for enabled in (False, True):
            self.config['cleanup']['enabled'] = enabled
            pipeline.build(self.root, self.bag, self.config)
            result = self.root / 'current'
            stats = json.loads((result / 'report.json').read_text())
            output = result / 'output'
            with (output / 'map.pcd').open('rb') as stream:
                n, width = pcd_data(stream)
                prior = np.fromfile(stream, '<f4').reshape(n, width)
            with (result / 'intermediate/map_frame.pcd').open('rb') as stream:
                n, width = pcd_data(stream)
                points = np.fromfile(stream, '<f4').reshape(n, width)
            # Apply exactly the original loader's mounting transform to the prior.
            rotation = Rotation.from_euler('xyz', [0, np.pi / 4, -np.pi / 4])
            loaded = rotation.apply(prior) + [0.18789, -0.18789, 0.20871]
            np.testing.assert_allclose(loaded, points, rtol=0, atol=3e-6)
            self.assertEqual(stats['map_points'], len(points))
            np.testing.assert_allclose(points.min(axis=0), [8, 22, 0.5], atol=0.06)
            np.testing.assert_allclose(points.max(axis=0), [9, 24, 0.5], atol=0.06)
            grid = yaml.safe_load((output / 'map.yaml').read_text())
            np.testing.assert_allclose(grid['origin'], [8, 22, 0], atol=0.06)
            with (output / grid['image']).open('rb') as f:
                self.assertEqual(f.readline(), b'P5\n')
                w, h = map(int, f.readline().split())
                self.assertEqual(f.readline(), b'255\n')
                image = np.fromfile(f, 'u1').reshape(h, w)
            indices = np.floor((points[:, :2].astype(float) - grid['origin'][:2])
                               / grid['resolution']).astype(int)
            self.assertTrue(np.all(indices >= 0))
            self.assertTrue(np.all(indices < [w, h]))
            self.assertTrue(np.all(image[h - 1 - indices[:, 1], indices[:, 0]] == 0))
        good = (self.root / 'current').resolve()
        self.config['frames']['world'] = 'wrong'
        with self.assertRaises(ValueError):
            pipeline.build(self.root, self.bag, self.config)
        self.assertEqual((self.root / 'current').resolve(), good)
        self.assertEqual(len(list((self.root / 'builds').iterdir())), 2)


if __name__ == '__main__':
    unittest.main()
