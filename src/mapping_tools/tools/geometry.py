"""Rigid transforms use T_target_source and column vectors. ROS quaternions are xyzw."""

from bisect import bisect_left

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def transform(translation, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    if not np.isfinite(matrix).all():
        raise ValueError('位姿包含非有限值')
    return matrix


def pose(v, q):
    return transform([v.x, v.y, v.z], Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix())


def fixed_offsets(config):
    t = np.asarray(config['extrinsic_T'], dtype=float)
    r = np.asarray(config['extrinsic_R'], dtype=float)
    if t.shape != (3,) or r.shape != (9,):
        raise ValueError('extrinsic_T 和 extrinsic_R 分别需要 3、9 个数值')
    r = r.reshape(3, 3)
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(r), 1):
        raise ValueError('extrinsic_R 必须是正交且行列式为 +1 的旋转矩阵')
    internal = transform(t, r)
    f = config['frames']
    if f['base'] != f['sensor'] and not np.allclose(internal, np.eye(4)):
        raise ValueError('静态 TF 已定位雷达原点，请将 extrinsic_T/R 设为零平移和单位旋转')
    adjust = np.asarray(config['map_transform'], dtype=float)
    if adjust.shape != (6,):
        raise ValueError('map_transform 应为 [x,y,z,roll,pitch,yaw]')
    return internal, transform(adjust[:3], Rotation.from_euler('xyz', adjust[3:]).as_matrix())


class StaticTree:
    def __init__(self):
        self.parents = {}

    def add(self, parent, child, matrix):
        if not parent or not child:
            raise ValueError('静态 TF 坐标系不能为空')
        old_parent, old_matrix = self.parents.setdefault(child, (parent, matrix))
        if old_parent != parent or not np.allclose(matrix, old_matrix, rtol=0, atol=1e-7):
            raise ValueError(f'静态 TF 冲突，检查 {child} 的父坐标系及外参')

    def _ancestors(self, frame):
        chain = {frame: np.eye(4)}
        while frame in self.parents:
            parent, step = self.parents[frame]
            if parent in chain:
                raise ValueError(f'静态 TF 存在环路：{parent}')
            chain[parent] = step @ chain[frame]
            frame = parent
        return chain

    def lookup(self, target, source):
        left = self._ancestors(target)
        for ancestor, matrix in self._ancestors(source).items():
            if ancestor in left:
                return np.linalg.inv(left[ancestor]) @ matrix
        raise ValueError(f'缺少静态 TF 路径 {target} <- {source}，不支持活动关节')


class Odometry:
    def __init__(self, poses, max_gap_ms):
        if not poses:
            raise ValueError('里程计为空')
        self.times = sorted(poses)
        self.poses = poses
        self.max_gap = round(max_gap_ms * 1e6)

    def at(self, stamp):
        if stamp in self.poses:
            return self.poses[stamp], 'exact'
        i = bisect_left(self.times, stamp)
        if i == 0 or i == len(self.times):
            return None, 'outside'
        a, b = self.times[i - 1:i + 1]
        if b - a > self.max_gap:
            return None, 'gap'
        # Subtract integer nanoseconds before converting to float (epoch timestamps).
        alpha = (stamp - a) / (b - a)
        first, last = self.poses[a], self.poses[b]
        position = (1 - alpha) * first[:3, 3] + alpha * last[:3, 3]
        rotations = Rotation.from_matrix([first[:3, :3], last[:3, :3]])
        rotation = Slerp([0, 1], rotations)(alpha).as_matrix()
        return transform(position, rotation), 'interpolated'
