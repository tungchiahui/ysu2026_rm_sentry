# 单雷达离线建图

从已配准的单雷达点云和里程计生成一套供 small_gicp 和 Nav2 共用的地图。日常只用 [map.sh](map.sh) 和 [config/mapping.yaml](config/mapping.yaml)。原先的分步 Shell 脚本已合并。

## 快速开始

在 ROS 2 Humble 容器中，从导航工作区进入工具目录。第一次使用或更新 C++ 代码后先编译。

```bash
cd src/mapping_tools
./map.sh compile
```

先按车辆原有方式启动实车建图链路，使用 `slam:=True lidar_mode:=single`，确认已加载正确车型和雷达安装外参。录制终端需与导航节点使用相同的 ROS 域和网络配置。单独启动雷达驱动无法提供配准点云和位姿。

```bash
./map.sh record
# 走完场地后按 Ctrl+C，等录包写盘和检查完成
./map.sh build
```

**成图目录为 `data/latest_build/output/`。** 其中 `map.pcd` 用于重定位，`map.yaml` 和 `map.pgm` 用于 Nav2。迁移时一起复制这三个文件。地图保存使用独立的 ROS 话题，避免误存正在运行的导航系统发布的 `/map`。无需另开终端保存地图。

| 命令 | 用途 |
| --- | --- |
| `./map.sh record [名称]` | 录制 SQLite3 bag，默认按时间命名，拒绝覆盖已有目录 |
| `./map.sh check [名称或 bag 目录]` | 检查话题、帧名、外参、时间匹配和有效点数，不写 PCD |
| `./map.sh build [名称或 bag 目录]` | 导出、清理、变换和保存。省略名称时使用最近一次通过检查的录包 |
| `./map.sh view [名称]` | 用建图时的地图坐标系点云和配置重放栅格与滤波点云，打开 RViz |
| `./map.sh compile` | 仅编译工具内的 cleanup 和 pcd2pgm |

`record` 保存录制时的参数快照。默认 `check`、`build` 都使用该快照，外部 bag 无快照时使用工具默认配置。想用新参数重建同一份数据，显式指定 `--config`。

```bash
./map.sh record test01
./map.sh check test01
./map.sh build test01 --config config/mapping.yaml
./map.sh view test01
```

已有 bag 可以用 `./map.sh build /absolute/path/to/bag --config config/mapping.yaml`。目录须包含 `metadata.yaml`，数据通过符号链接引用，不复制原包。已有一张融合 PCD 时没有逐帧观测信息，不能还原清理所需的射线，单独生成栅格可参考 [pcd2pgm](src/pcd2pgm/README.md)。

## 2027 单雷达仿真

三个终端都从导航工作区执行 `source install/setup.bash`，使用同一个 ROS 域。先备份需要保留的 `src/pb2025_sentry_nav/point_lio/PCD/scans.pcd`。[原建图启动文件](../pb2025_sentry_nav/pb2025_nav_bringup/launch/slam_launch.py) 会强制开启 Point-LIO 存盘，退出时可能覆盖这个文件。离线工具的输出独立保存在 `data/`。

```bash
# 终端 1，等机器人加载完成后再点 Gazebo 播放
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py

# 终端 2
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py use_sim_time:=True use_joy:=False slam:=True

# 终端 3，等点云和里程计开始发布后录制
cd src/mapping_tools
./map.sh record --config config/simulation.yaml
# 控车走完后按 Ctrl+C，检查通过后执行
./map.sh build
```

[仿真配置](config/simulation.yaml) 使用 `/red_standard_robot1` 下的三个话题，仿真 IMU 与雷达共用 `front_mid360`，内部平移为零。安装位姿由静态 TF 提供。[仿真 Point-LIO 参数](../pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml) 按 20 Hz 雷达帧末发布里程计，避免同一时间戳出现多个不同位姿。

停止终端 2 的建图进程，保留 Gazebo。在终端 3 的工具目录运行原版导航，加载刚构建的地图。

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  use_sim_time:=True use_joy:=False slam:=False \
  map:="$PWD/data/latest_build/output/map.yaml" \
  prior_pcd_file:="$PWD/data/latest_build/output/map.pcd"
```

## 把新地图接入实车导航

停止本次建图链路后，按实车启动环境加载工作区。在 `src/mapping_tools` 目录执行：

```bash
source /opt/ros/humble/setup.bash
source ../../install/setup.bash
maps="$(realpath data/latest_build/output)"
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=False lidar_mode:=single \
  map:="$maps/map.yaml" prior_pcd_file:="$maps/map.pcd"
```

沿用原来的导航参数和文件路径即可。若已通过 `world` 选择成套地图，按原目录和命名方式部署，检查 YAML 中的 `image` 与实际 PGM 文件名一致。不要混用不同构建的地图。

### 为什么有两份点云

[原版重定位节点](../pb2025_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp) 加载先验 PCD 时，会把雷达安装变换 `A = base_footprint ← front_mid360` 应用到每一个点。工具在导出时自动适配这一步。

| 文件 | 坐标与用途 |
| --- | --- |
| `output/map.pcd` | 给原版 small_gicp 的先验。导出时计算 `A⁻¹ × 地图点`，原版加载后恢复为地图点 |
| `output/map.yaml`、`output/map.pgm` | Nav2 使用的地图坐标系栅格 |
| `intermediate/map_frame.pcd` | 已调平并完成地图变换的点云，供栅格生成、RViz 和离线检查使用 |

**只把 `output/map.pcd` 交给原版重定位节点。** 单独查看这份 PCD 时可见安装倾角，直接检查与栅格对齐情况请使用 `./map.sh view`。部署时机器人发布的安装 TF 需与导出依据的 TF 一致。如果曾用上一版工具导出过直接位于 map 系的先验，请用原 bag 重新构建，再给原版导航使用。

**初始位姿**需使用新地图坐标。small_gicp 的 `init_pose` 是 `map ← odom` 的配准初值。若导航与建图的里程计起点及方向相同，可以使用本次 `map_transform` 作为初值。若起点不同，按实际起始位置配置或在 RViz 使用 2D Pose Estimate。工具不会改写车辆初始位姿。

## 输入、同步和外参

### 录制哪些数据

| 配置项 | 默认值 | 要求 |
| --- | --- | --- |
| `topics.cloud` | `/registered_scan` | PointCloud2，float32 XYZ，已配准在 `frames.world` |
| `topics.odometry` | `/lidar_odometry` | Odometry，父帧为 `frames.world`，子帧为 `frames.base` |
| `topics.tf_static` | `/tf_static` | TFMessage，采用 transient-local QoS。导出先验需要完整的固定安装路径 |

使用命名空间时在 YAML 内填写实际绝对话题名。工具不录制动态 TF，也不从多雷达融合点云推断各雷达原点。要重跑 LIO 需另录原始雷达、IMU 等数据，可参考 [nav_bag_tools](../nav_bag_tools/launch/record_slam.launch.py)。

默认里程计提供 `odom → front_mid360`。实车的 `/odometry` 输出 `odom → gimbal_yaw`，2027 车型雷达固定在底盘上，不能把活动云台当成固定外参。

`frames.mount_base` 对应 [small_gicp 的 base_frame](../pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml)，默认 `base_footprint`。`frames.sensor` 对应其 `lidar_frame`，默认 `front_mid360`。工具按照 bag 中的 `base_footprint → chassis → front_mid360` 静态链计算安装外参。即使里程计子帧已经是雷达，导出兼容先验也需要这条链。查不到时会报错，检查录包时机器人模型、TF 发布节点和命名空间。单独的 IMU 内部外参不能代替整车安装变换。

### 如何决定雷达原点

1. **同名 base、sensor**。默认二者都是 `front_mid360`。按当前 [Point-LIO 的配置](../pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml) 处理 IMU 状态，右乘内部外参得到雷达原点。`extrinsic_T` 是雷达原点在 IMU 系下的位置，单位为米。`extrinsic_R` 是将雷达向量转到 IMU 系的旋转，按行展开。若上游已经补偿，必须改用零平移和单位旋转。更换标定后同步更新这份配置。
2. **不同的 base、sensor**。里程计表示底盘或其他刚性连接的机体位姿时，从静态 TF 树查找 `base ← sensor`，支持多级和反向查找。此模式下要求内部外参为单位变换，防止两份补偿叠加。缺失路径、多个父节点、冲突外参会报错。

例如里程计的子帧是 `chassis` 且静态 TF 给出真实雷达原点时，同时更换对应的里程计话题，并在配置中设置：

```yaml
frames:
  world: odom
  base: chassis
  mount_base: base_footprint
  sensor: front_mid360
extrinsic_T: [0.0, 0.0, 0.0]
extrinsic_R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
```

上述外参只用于逐帧 PCD 的 `VIEWPOINT` 和传感器距离过滤。已配准 XYZ 保持在原世界坐标。导出保留有限且距雷达原点大于 0.2 m、小于 50 m 的点。

### 时间匹配

使用消息 `header.stamp` 的整数纳秒时间，优先精确匹配。否则在前后两侧里程计之间执行平移线性插值和旋转 SLERP。默认 `max_sync_gap_ms: 20.0` 限制的是两侧样本之间的总间隔，设为 0 只接受完全相同的时间戳。超出时段、间隔过大时跳过该帧，不外推。

检查会报告有效比例。只要有有效帧即可继续，低匹配率仍需检查时钟和里程计发布频率。报告中 `exact` 和 `interpolated` 统计已匹配帧，`empty` 是其中过滤后无有效点的帧。实际写出的帧数为 `frames`。

## 地图方向和滤波参数

`map_transform` 定义最终 `map ← world`，格式为 `[x, y, z, roll, pitch, yaw]`，单位为米和弧度。先按 `Rz(yaw) Ry(pitch) Rx(roll)` 旋转，再平移。默认保持原方向。例如绕 Z 轴逆时针旋转 90° 后平移：

```yaml
map_transform: [1.5, 2.0, 0.0, 0.0, 0.0, 1.5707963267948966]
```

地图变换统一应用到地图坐标系点云和导出轨迹。栅格从这份点云直接生成，兼容先验在此基础上再逆向应用安装变换。pcd2pgm 的额外变换固定为单位变换。安装倾角已由上游处理，不能把雷达倾角再填入这里。栅格 YAML 的 `origin` 对应过滤后栅格的左下角，可能与地图平移量不同。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `cleanup.enabled` | true | 关闭时直接合并有效扫描，跳过动态清理和体素降采样 |
| `cleanup.map_voxel` | 0.10 m | 清理后地图降采样间距，0 保留所有点 |
| `cleanup.voxel_resolution` | 0.20 m | 自由空间证据体素边长 |
| `cleanup.free_observations` | 3 | 确认自由空间所需的观测次数 |
| `grid.resolution` | 0.05 m | 单个栅格边长 |
| `grid.z_min / z_max` | 0.10 / 2.00 m | 最终 map 系下的障碍物高度区间 |
| `grid.radius / min_neighbors` | 0.50 m / 10 | 半径滤波的搜索范围及最少邻点数 |

若栅格为空，先核对高度方向，再检查降采样间距与邻域滤波。当前栅格生成算法将没有障碍点的格子标为自由空间，未区分未观测区域。部署前检查场地边界和墙体是否连续。

## 目录和复现

```text
data/
├── test01/
│   ├── bag/                          原始数据
│   ├── mapping.yaml                  录包配置快照
│   ├── check.json                    录制结束时的检查结果
│   ├── builds/<构建时间>/
│   │   ├── mapping.yaml              此次构建的配置
│   │   ├── report.json               外参矩阵、同步统计、点数和栅格信息
│   │   ├── intermediate/
│   │   │   ├── pcd/                  world 系逐帧点云，带 VIEWPOINT
│   │   │   ├── map_frame.pcd         生成栅格和预览所用的地图坐标系点云
│   │   │   ├── trajectory.csv        原始时间戳、匹配方式和 map 系雷达位姿
│   │   │   └── cleaned/              可选的 cleanup 结果
│   │   └── output/                   map.pcd、map.pgm、map.yaml
│   └── current -> builds/<构建时间>
├── latest -> test01                  最近通过检查的录包
└── latest_build -> test01/builds/<构建时间>
```

重复构建保留历史版本。只有构建成功才会更新结果链接。导出逐帧处理，最终 PCD 分块写入。长时间录包仍需要为中间文件和 cleanup 的多帧处理预留磁盘及内存。

## 环境与测试

依赖 Ubuntu 22.04、ROS 2 Humble 和导航工作区的 C++ 依赖。使用 ROS 2 原生 `rosbag2_py` 读包，无需额外安装 `rosbags`。缺少 Python 依赖时可以安装：

```bash
sudo apt install python3-numpy python3-scipy python3-yaml \
  ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins ros-humble-rviz2
```

在工具目录编译后运行测试。测试使用临时 SQLite3 bag 和隔离的栅格话题，覆盖时间插值、静态 TF、外参、原版加载变换还原、清理开关、90° 地图旋转、栅格边界和失败后保留旧结果。

```bash
source /opt/ros/humble/setup.bash
source ../../install/setup.bash
python3 -B test/test_mapping.py -v
```

[cleanup](src/cleanup/README.md) 来自 z-localization，保留 [GPL-2.0-only](src/cleanup/LICENSE) 和 [NOTICE](src/cleanup/NOTICE)。[pcd2pgm](src/pcd2pgm/README.md) 保留 [Apache-2.0](src/pcd2pgm/LICENSE)。外层工具见 [LICENSE](LICENSE)。
