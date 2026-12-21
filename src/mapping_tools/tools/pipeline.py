"""Single-lidar recording, offline export, cleanup, grid generation and preview."""

import argparse
from contextlib import contextmanager
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / 'config' / 'mapping.yaml'
DATA = ROOT / 'data'


def load_config(path):
    from geometry import fixed_offsets

    config = yaml.safe_load(path.read_text())
    topics, frames = config['topics'], config['frames']
    # Old recording snapshots predate the explicit mounting reference.
    frames.setdefault('mount_base', 'base_footprint')
    names = [topics[k] for k in ('cloud', 'odometry', 'tf_static')]
    if len(set(names)) != 3 or not all(name.startswith('/') for name in names):
        raise ValueError('请指定三个不同的绝对话题名')
    if not all(frames[k].strip() for k in ('world', 'base', 'sensor', 'mount_base')):
        raise ValueError('坐标系名称不能为空')
    if frames['world'] in (frames['base'], frames['sensor']):
        raise ValueError('世界坐标系不能是雷达或机体坐标系')
    fixed_offsets(config)
    cleanup, grid = config['cleanup'], config['grid']
    if not isinstance(cleanup['enabled'], bool):
        raise ValueError('cleanup.enabled 应为 true 或 false')
    for field in [config['max_sync_gap_ms'], cleanup['map_voxel'], cleanup['voxel_resolution'],
                  grid['resolution'], grid['z_min'], grid['z_max'], grid['radius']]:
        if type(field) not in (float, int) or not math.isfinite(field):
            raise ValueError(f'无效的数值参数 {field}')
    if config['max_sync_gap_ms'] < 0 or cleanup['map_voxel'] < 0:
        raise ValueError('时间间隔和地图体素不能为负')
    if (not 0.05 <= cleanup['voxel_resolution'] <= 2
            or type(cleanup['free_observations']) is not int
            or not 1 <= cleanup['free_observations'] <= 1000):
        raise ValueError('清理体素应为 0.05~2 m，自由空间观测次数应为 1~1000')
    if (grid['z_min'] >= grid['z_max'] or grid['resolution'] <= 0 or grid['radius'] <= 0
            or type(grid['min_neighbors']) is not int or grid['min_neighbors'] < 1):
        raise ValueError('请检查栅格高度范围、分辨率、滤波半径和邻点数')
    return config


def link_latest(link, target):
    temp = link.with_name('.' + uuid.uuid4().hex)
    temp.symlink_to(os.path.relpath(target, link.parent), target_is_directory=True)
    try:
        temp.replace(link)
    finally:
        temp.unlink(missing_ok=True)


def record(run, config):
    from bag_to_pcd import export

    run.mkdir(parents=True, exist_ok=False)
    (run / 'mapping.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    topics = config['topics']
    qos = yaml.safe_load((ROOT / 'config' / 'record_bag_qos.yaml').read_text())
    profile = run / 'qos.yaml'
    profile.write_text(yaml.safe_dump({topics['tf_static']: qos['/tf_static']}))
    print(f'录制到 {run}，按 Ctrl+C 停止并检查')
    command = ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', run / 'bag',
               '--qos-profile-overrides-path', profile,
               topics['cloud'], topics['odometry'], topics['tf_static']]
    with subprocess.Popen(command, start_new_session=True, stdin=subprocess.DEVNULL) as process:
        def stop_recording(signum, _frame):
            process.send_signal(signal.SIGINT)

        handlers = {sig: signal.signal(sig, stop_recording) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            status = process.wait()
        finally:
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
    if status not in (0, -signal.SIGINT, 130):
        raise RuntimeError(f'录包失败，退出码 {status}')
    if not (run / 'bag' / 'metadata.yaml').is_file():
        raise RuntimeError('未生成 metadata.yaml，检查话题和 ROS_DOMAIN_ID')
    stats = export(run / 'bag', config)
    link_latest(DATA / 'latest', run)
    (run / 'check.json').write_text(json.dumps(stats, indent=2))
    print('录包检查通过，执行 ./map.sh build 生成地图')


def executable(package, name):
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError

    try:
        path = Path(get_package_prefix(package)) / 'lib' / package / name
    except PackageNotFoundError as exc:
        raise RuntimeError(f'缺少 {package}，请先执行 ./map.sh compile') from exc
    if not path.is_file():
        raise RuntimeError(f'找不到 {path}，请先执行 ./map.sh compile')
    return path


@contextmanager
def grid_node(pcd, grid):
    # An isolated topic prevents an online /map publisher from contaminating the saved grid.
    namespace = '/offline_map_' + uuid.uuid4().hex
    params = dict(pcd_file=str(pcd), map_topic_name=namespace + '/map',
                  map_resolution=float(grid['resolution']), thre_z_min=float(grid['z_min']),
                  thre_z_max=float(grid['z_max']), thre_radius=float(grid['radius']),
                  thres_point_count=grid['min_neighbors'], odom_to_lidar_odom=[0.0] * 6)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'grid.yaml'
        path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        command = [executable('pcd2pgm', 'pcd2pgm_node'), '--ros-args',
                   '--params-file', path, '-r', '__ns:=' + namespace]
        with subprocess.Popen(command) as process:
            try:
                yield namespace, process
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()


def save_grid(map_pcd, output, grid):
    import numpy as np
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init(args=[])
    try:
        with grid_node(map_pcd, grid) as (namespace, process):
            node = rclpy.create_node('save_grid', namespace=namespace)
            received = []
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(OccupancyGrid, 'map', received.append, qos)
            deadline = time.monotonic() + 180
            while not received:
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError('pcd2pgm 已退出或等待栅格超时')
                rclpy.spin_once(node, timeout_sec=0.5)
            msg = received[0]
            node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    w, h = msg.info.width, msg.info.height
    if not w or not h or len(msg.data) != w * h or 100 not in msg.data:
        raise ValueError('栅格为空，请检查地图变换、高度区间和邻域滤波参数')
    # OccupancyGrid starts at the lower left, PGM at the upper left.
    cells = np.asarray(msg.data).reshape(h, w)
    pixels = np.where(cells < 0, 205, np.where(cells == 0, 254, 0)).astype('uint8')
    with (output / 'map.pgm').open('wb') as stream:
        stream.write(f'P5\n{w} {h}\n255\n'.encode())
        stream.write(pixels[::-1].tobytes())
    origin = msg.info.origin.position
    metadata = dict(image='map.pgm', mode='trinary', resolution=msg.info.resolution,
                    origin=[origin.x, origin.y, 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.25)
    (output / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    return dict(width=w, height=h, **metadata)


def build(run, bag, config):
    from bag_to_pcd import export, write_map

    builds = run / 'builds'
    builds.mkdir(parents=True, exist_ok=True)
    destination = builds / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    with tempfile.TemporaryDirectory(dir=builds) as tmp:
        stage = Path(tmp) / 'result'
        intermediate, output = stage / 'intermediate', stage / 'output'
        output.mkdir(parents=True)
        (stage / 'mapping.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
        print('[1/4] 校验录包、同步里程计并导出逐帧 PCD')
        stats = export(bag, config, intermediate)
        cleanup = config['cleanup']
        if cleanup['enabled']:
            print('[2/4] 清理动态点云')
            subprocess.run([executable('cleanup', 'clean_map_bundle'),
                            '--in', intermediate / 'pcd', '--out', intermediate / 'cleaned',
                            '--pcd-frame', 'world', '--map-voxel', str(cleanup['map_voxel']),
                            '--voxel-resolution', str(cleanup['voxel_resolution']),
                            '--free-observations', str(cleanup['free_observations'])], check=True)
        else:
            print('[2/4] 已关闭动态清理，直接合并有效点云')
        print('[3/4] 生成地图点云与原版重定位兼容的先验点云')
        write_map(intermediate, output, stats, cleanup['enabled'])
        print('[4/4] 从地图坐标系点云生成并保存栅格')
        stats['grid'] = save_grid(intermediate / 'map_frame.pcd', output, config['grid'])
        stats['bag'] = str(bag)
        (stage / 'report.json').write_text(json.dumps(stats, indent=2))
        stage.rename(destination)
    link_latest(run / 'current', destination)
    link_latest(DATA / 'latest_build', destination)
    print(f'地图已保存到 {destination / "output"}')


def view(result):
    config = load_config(result / 'mapping.yaml')
    map_pcd = result / 'intermediate' / 'map_frame.pcd'
    if not map_pcd.is_file():
        raise ValueError('此构建缺少地图坐标系点云，请从原 bag 重新 build 后再预览和部署')
    with grid_node(map_pcd, config['grid']) as (ns, _):
        subprocess.run(['rviz2', '-d', ROOT / 'src/pcd2pgm/rviz/pcd2pgm.rviz',
                        '--ros-args', '-r', '/map:=' + ns + '/map',
                        '-r', '/pcd_cloud:=' + ns + '/pcd_cloud'], check=True)


def main():
    parser = argparse.ArgumentParser(prog='./map.sh', description='单雷达建图工具，首次使用先执行 ./map.sh compile')
    parser.add_argument('action', choices=['record', 'check', 'build', 'view'])
    parser.add_argument('name', nargs='?', help='数据名，check/build 也可指定已有 bag 目录')
    parser.add_argument('--config', type=Path, help='覆盖本次使用的 YAML 配置')
    args = parser.parse_args()
    if not Path('/opt/ros/humble/setup.bash').exists():
        parser.error('请在 ROS 2 Humble 环境运行')
    if args.action == 'record':
        name = args.name or datetime.now().strftime('%Y%m%d_%H%M%S')
        if name in ('.', '..', 'latest', 'latest_build') or Path(name).name != name:
            parser.error('录包请指定未使用的名称，不含路径分隔符')
        return record(DATA / name, load_config(args.config or DEFAULT_CONFIG))
    if args.action == 'view':
        if args.config:
            parser.error('view 使用建图时保存的配置，不接受 --config')
        result = DATA / args.name / 'current' if args.name else DATA / 'latest_build'
        return view(result.resolve(strict=True))
    external = args.name and (Path(args.name) / 'metadata.yaml').is_file()
    if external:
        bag = Path(args.name).resolve()
        run = bag.parent if bag.name == 'bag' and bag.parent.parent == DATA else DATA / bag.name
        if run.is_symlink() or (run.exists() and (run / 'bag').resolve() != bag):
            parser.error(f'已有同名数据 {run}，请指定不同的 bag 名称')
    else:
        if args.name and (args.name in ('.', '..', 'latest_build') or Path(args.name).name != args.name):
            parser.error('请指定数据名，或包含 metadata.yaml 的 bag 目录')
        run = (DATA / (args.name or 'latest')).resolve(strict=True)
        bag = run / 'bag'
    snapshot = run / 'mapping.yaml'
    config = load_config(args.config or (snapshot if snapshot.exists() else DEFAULT_CONFIG))
    if args.action == 'check':
        from bag_to_pcd import export
        export(bag, config)
    else:
        if external and not run.exists():
            run.mkdir(parents=True)
            (run / 'bag').symlink_to(bag, target_is_directory=True)
        build(run, bag, config)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (KeyError, TypeError, ValueError, RuntimeError, OSError, yaml.YAMLError,
            subprocess.CalledProcessError) as exc:
        sys.exit(f'建图失败：{exc}')
