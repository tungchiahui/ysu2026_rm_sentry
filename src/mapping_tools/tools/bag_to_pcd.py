"""Stream registered scans from a ROS 2 bag. Only odometry and fixed TF are indexed."""

import csv

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry as OdomMsg
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from scipy.spatial.transform import Rotation
import yaml

from geometry import Odometry, StaticTree, fixed_offsets, pose


def messages(bag, topics):
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    known = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for topic, cls in topics.items():
        expected = cls.__module__.split('.')[0] + '/msg/' + cls.__name__
        if known.get(topic) != expected:
            raise ValueError(f'{topic} 应为 {expected}，实际为 {known.get(topic, "未录制")}，可用话题 {known}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, topics[topic])


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def read_poses(bag, config):
    topics, frames = config['topics'], config['frames']
    offset, adjustment = fixed_offsets(config)
    required = {topics['odometry']: OdomMsg, topics['tf_static']: TFMessage}
    tree = StaticTree()
    poses = {}
    for topic, msg in messages(bag, required):
        if topic == topics['tf_static']:
            for tf in msg.transforms:
                tr = tf.transform
                tree.add(tf.header.frame_id, tf.child_frame_id, pose(tr.translation, tr.rotation))
            continue
        expected = (frames['world'], frames['base'])
        actual = (msg.header.frame_id, msg.child_frame_id)
        if actual != expected:
            raise ValueError(f'{topic} 期望父子坐标 {expected}，实际为 {actual}')
        p = msg.pose.pose
        matrix = pose(p.position, p.orientation)
        t = stamp(msg)
        if t in poses and not np.allclose(poses[t], matrix, rtol=0, atol=1e-7):
            raise ValueError(f'{topic} 时间戳 {t} 出现冲突位姿')
        poses[t] = matrix
    if frames['base'] != frames['sensor']:
        offset = tree.lookup(frames['base'], frames['sensor'])
    # The original re-localizer applies this fixed mounting TF when loading any PCD.
    # It is independent of the IMU offset used for per-scan ray origins.
    mounting = tree.lookup(frames['mount_base'], frames['sensor'])
    return Odometry(poses, config['max_sync_gap_ms']), offset, adjustment, mounting


def xyz(msg):
    fields = {f.name: f for f in msg.fields}
    if any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1 for k in 'xyz'):
        raise ValueError('点云必须包含 float32 x/y/z')
    dtype = np.dtype({'names': list('xyz'), 'formats': ['>f4' if msg.is_bigendian else '<f4'] * 3,
                      'offsets': [fields[k].offset for k in 'xyz'], 'itemsize': msg.point_step})
    cloud = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                       strides=(msg.row_step, msg.point_step))
    points = np.column_stack([cloud[k].ravel() for k in 'xyz'])
    return points[np.isfinite(points).all(axis=1)]


def viewpoint(matrix):
    x, y, z, w = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return [*matrix[:3, 3], w, x, y, z]


def write_header(stream, count, origin):
    stream.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
                  f'COUNT 1 1 1\nWIDTH {count}\nHEIGHT 1\n'
                  f'VIEWPOINT {" ".join(map(str, origin))}\nPOINTS {count}\nDATA binary\n').encode())


def export(bag, config, directory=None):
    odom, offset, adjustment, mounting = read_poses(bag, config)
    topic = config['topics']['cloud']
    world = config['frames']['world']
    stats = dict(scans=0, exact=0, interpolated=0, outside=0, gap=0, empty=0, frames=0, points=0)
    stats.update(odom_samples=len(odom.times), base_from_sensor=offset.tolist(),
                 map_from_world=adjustment.tolist(), mount_base_from_sensor=mounting.tolist())
    trajectory = []
    if directory:
        (directory / 'pcd').mkdir(parents=True)
    for _, msg in messages(bag, {topic: PointCloud2}):
        if msg.header.frame_id != world:
            raise ValueError(f'{topic} 期望 {world}，实际为 {msg.header.frame_id}')
        stats['scans'] += 1
        t = stamp(msg)
        body, method = odom.at(t)
        stats[method] += 1
        if body is None:
            continue
        sensor = body @ offset
        # XYZ are already registered in world. The offset affects the ray origin only.
        points = xyz(msg)
        distances = np.linalg.norm(points - sensor[:3, 3], axis=1)
        points = points[(distances > 0.2) & (distances < 50.0)]
        if not len(points):
            stats['empty'] += 1
            continue
        if directory:
            name = f"{stats['frames']:06d}.pcd"
            with (directory / 'pcd' / name).open('wb') as stream:
                write_header(stream, len(points), viewpoint(sensor))
                points.astype('<f4', copy=False).tofile(stream)
            trajectory.append([name, t, method, *viewpoint(adjustment @ sensor)])
        stats['points'] += len(points)
        stats['frames'] += 1
    print('点云 {scans} 帧，精确 {exact}，插值 {interpolated}，超出时段 {outside}，'
          '间隔过大 {gap}，空帧 {empty}，有效 {frames}'.format(**stats))
    stats['usable_fraction'] = stats['frames'] / max(stats['scans'], 1)
    print(f"有效比例 {stats['usable_fraction']:.2%}")
    if not stats['frames']:
        raise ValueError('无有效点云，检查帧名、时间戳、同步间隔和点云范围')
    if directory:
        with (directory / 'trajectory.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow('file stamp_ns sync map_x map_y map_z qw qx qy qz'.split())
            writer.writerows(trajectory)
    return stats


def pcd_data(stream):
    """Only the toolkit's own binary float32 XYZ and cleanup's XYZI are accepted."""
    fields = {}
    for line in stream:
        key, *values = line.decode('ascii').split()
        fields[key] = values
        if key == 'DATA':
            break
    width = len(fields['FIELDS'])
    if (fields['FIELDS'] not in [list('xyz'), [*'xyz', 'intensity']]
            or fields['DATA'] != ['binary'] or fields['TYPE'] != ['F'] * width
            or fields['SIZE'] != ['4'] * width or fields['COUNT'] != ['1'] * width):
        raise ValueError(f'不支持的中间点云格式 {stream.name}')
    return int(fields['POINTS'][0]), width


def write_map(directory, output, stats, cleaned):
    # Stream the cleaned map or uncleaned frames; no full-resolution concatenation.
    if cleaned:
        paths = [directory / 'cleaned' / 'map.pcd']
        with paths[0].open('rb') as source:
            count, _ = pcd_data(source)
    else:
        paths = sorted((directory / 'pcd').glob('*.pcd'))
        count = stats['points']
    adjust = np.asarray(stats['map_from_world'])
    # Rasterize in map coordinates; undo only the mounting transform for the
    # legacy loader. The order matters when map_transform includes a rotation.
    prior_from_map = np.linalg.inv(stats['mount_base_from_sensor'])
    with ((directory / 'map_frame.pcd').open('wb') as grid_cloud,
          (output / 'map.pcd').open('wb') as prior):
        for stream in (grid_cloud, prior):
            write_header(stream, count, [0, 0, 0, 1, 0, 0, 0])
        written = 0
        for path in paths:
            with path.open('rb') as source:
                remaining, width = pcd_data(source)
                while remaining:
                    n = min(remaining, 131072)
                    data = np.fromfile(source, dtype='<f4', count=n * width).reshape(n, width)
                    points = data[:, :3] @ adjust[:3, :3].T + adjust[:3, 3]
                    points.astype('<f4').tofile(grid_cloud)
                    local = points @ prior_from_map[:3, :3].T + prior_from_map[:3, 3]
                    local.astype('<f4').tofile(prior)
                    written += n
                    remaining -= n
        if count <= 0 or written != count:
            raise ValueError('输出地图为空或不完整')
    stats['map_points'] = count
