# behavior_manager

上层行为树使用 BehaviorTree.CPP 4 调度导航和底盘自旋。Nav2 负责规划、跟踪和恢复，[fake_vel_transform](../pb2025_sentry_nav/fake_vel_transform) 合成导航速度与附加自旋速度，向仿真底盘发布 `cmd_vel`。

**首次运行请显式选择 `navigation_test.xml`。** 省略 `bt_xml_file` 会执行原有的 `spin_test.xml`，底盘将以 1 rad/s 自旋，最长 10 分钟。

## 1. Gazebo 快速启动

以下命令在 ROS 2 Humble 工作区根目录执行。示例使用 [gz_world.yaml](../rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml) 中的 `rmuc_2025`、默认 2027 车型和命名空间 `red_standard_robot1`。

### 1.1 编译和环境

首次使用需先按 [导航工程说明](../pb2025_sentry_nav/README.md) 装好依赖并编译整个工作区。定位使用的 [先验点云](../pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/readme.md) 未纳入 Git，需确认 `rmuc_2025.pcd` 已放到对应目录。已有完整工作区时，单独编译本包即可。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select behavior_manager
```

每个仿真终端都先执行下面的命令。使用独立的 ROS 域和 Gazebo 分区，避免与其他机器人共用话题。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=182 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=ysu_bt_sim GZ_PARTITION=ysu_bt_sim
export IGN_IP=127.0.0.1 GZ_IP=127.0.0.1
```

### 1.2 启动场地和机器人

有图形界面时，在终端 1 启动仿真，等机器人加载完成后点击播放。无界面环境可改用[文末的分步启动方式](#headless)。

```bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

### 1.3 启动导航

终端 2 先确认时钟在走、雷达有数据，再启动 Point-LIO、small_gicp 和 Nav2。需要 RViz 时改为 `use_rviz:=True`。

```bash
ros2 topic echo --once /clock
ros2 topic echo --once /red_standard_robot1/livox/lidar --field header
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False
```

### 1.4 执行行为树

终端 3 确认 `bt_navigator` 已进入 `active [3]`，且存在 `/red_standard_robot1/navigate_to_pose`。确认机器人在地图中的位置正确后再执行测试。

```bash
ros2 lifecycle get /red_standard_robot1/bt_navigator --no-daemon --spin-time 2
ros2 action list -t | grep navigate_to_pose
```

```bash
tree=navigation_test.xml
ros2 launch behavior_manager behavior_manager_sim.launch.py \
  bt_xml_file:="$(ros2 pkg prefix --share behavior_manager)/behavior_trees/$tree"
```

[仿真入口](launch/behavior_manager_sim.launch.py) 设置 `use_sim_time:=true`，并调用[通用入口](launch/behavior_manager.launch.py) 启动行为树和自旋服务。导航成功时可看到 `导航任务已结束，结果状态码=4`。树退出后自旋服务仍会运行，按 Ctrl+C 结束该 launch，再切换 XML，避免启动两个同名服务。

调试 XML 时可直接指定 `bt_xml_file:="$PWD/src/behavior_manager/behavior_trees/$tree"`。三个单点示例使用同一个目标，连续测试前先把机器人移回起点附近，否则下一棵树可能立即到达。

## 2. 示例行为树

| 文件 | 执行过程 |
| --- | --- |
| [navigation_test.xml](behavior_trees/navigation_test.xml) | 前往 `(1.5, 0)`，把剩余距离、导航时间和恢复次数写入黑板 |
| [navigation_then_spin.xml](behavior_trees/navigation_then_spin.xml) | 导航成功后以 1 rad/s 自旋 10 秒，再取消自旋 |
| [navigation_with_spin.xml](behavior_trees/navigation_with_spin.xml) | 同时启动导航和自旋。导航到达后取消自旋，任一分支失败会中断另一分支 |
| [patrol_test.xml](behavior_trees/patrol_test.xml) | 循环访问 `(1.5, 0) → (1.5, -3.5) → (0, -3.5)`。每点等待 3 秒，任一点失败则退出 |
| [spin_test.xml](behavior_trees/spin_test.xml) | 仅自旋，验证自旋服务与取消流程，无需 Nav2 Action 服务 |

坐标均为 `map` 系下的米。更换场地后需重新选点。BT.CPP 的 `Sleep` 按主机时间计时，仿真暂停或运行较慢时，等待时间与 `/clock` 的增量会不同。

## 3. 叶子节点

### NavigateToPose

[导航叶子](include/behavior_manager/bt_nodes/navigate_to_pose_action.hpp) 使用相对 Action 名 `navigate_to_pose`，沿用 Nav2 配置的默认导航树。输入可以写常量，也可以从黑板读取。

```xml
<NavigateToPose x="{goal_x}" y="{goal_y}" yaw="1.57" frame_id="map"
                distance_remaining="{remaining_distance}"
                navigation_time="{nav_time}"
                number_of_recoveries="{recoveries}"/>
```

| 端口 | 方向与类型 | 含义 |
| --- | --- | --- |
| `x`、`y` | 输入 double | 必填，目标位置，m |
| `yaw` | 输入 double | 目标朝向，默认 0 rad |
| `frame_id` | 输入 string | 目标坐标系，默认 `map` |
| `distance_remaining` | 输出 float | 剩余距离，m |
| `navigation_time` | 输出 double | 已导航时间，s |
| `number_of_recoveries` | 输出 int16 | Nav2 恢复次数 |

输出按需绑定，收到反馈后才会更新。当前[仿真参数](../pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml) 的 `yaw_goal_tolerance` 为 6.28 rad，指定 `yaw` 不保证最终朝向。

### ChassisSpin

[自旋叶子](include/behavior_manager/bt_nodes/chassis_spin_action.hpp) 接收必填的 `spin_speed`，单位 rad/s。[服务端](src/servers/chassis_spin_server.cpp) 将指令限制在 ±3 rad/s，并持续发布 `cmd_spin`。该任务不会自行成功，速度设为 0 也不会结束。需要限时自旋时，用 `Parallel` 配合 `Sleep`，参考 [navigation_then_spin.xml](behavior_trees/navigation_then_spin.xml)。

### 中断与退出

[行为树入口](src/behavior_manager_node.cpp) 只等待当前 XML 用到的 Action 服务，每次发现上限为 5 秒。导航结果 `4` 表示成功，`5` 表示取消，`6` 表示中止。导航被拒绝、被外部取消或中止时，叶子返回 `FAILURE`。

树中断导航时只取消自己的目标。即使服务端延迟接受，回调也会补发取消请求。切换点位前等待旧目标结束，取消超过 3 秒仍未确认就拒绝下发新目标。正常导航没有这个 3 秒限制。

测试中断时，保持 Gazebo、导航及自旋服务运行，先给 launch 输出中 **behavior_manager_node** 对应的进程发送 `SIGINT`。入口停止 tick 后最多再等 3 秒处理结果。整组进程一起退出时，服务端可能先关闭，无法确认远端终态。

## 4. Gazebo 实测记录

2026-12-25，在 Humble、BehaviorTree.CPP 4.10.0、Gazebo Sim 6.18.0 下，用下面的无界面方式运行 `rmuc_2025`。使用仿真 MID360 和 IMU、Point-LIO、small_gicp、Nav2、项目自旋服务及麦轮底盘。未连接实车。各单点任务前通过临时导航目标返回原点附近，未强制重置位姿。

| 用例 | 观测结果 |
| --- | --- |
| 单点导航 | 两次均收到 `SUCCEEDED`，从发送到收到结果分别为 3.62 s、5.13 s 主机时间 |
| 导航后自旋 | 收到导航成功后下发自旋，约 10.02 s 后请求取消。同期仿真时钟前进约 3.08 s，底盘实际转过约 2.94 rad |
| 边导航边自旋 | 观测到平移和旋转同时发生，角速度峰值约 1.02 rad/s。Nav2 恢复后到达，服务端确认取消自旋，随后角速度回零 |
| 巡逻与中断 | 两次均按顺序完成首圈三个目标。第二圈首个目标接受后中断行为树，两次均收到 `CANCELED`，随后底盘停止 |
| 纯自旋 | 运行中中断行为树，收到服务端取消确认，`cmd_spin` 和底盘角速度均回零。未等待完整 10 分钟 |

### 到点和停车分开检查

本次按主机时间约 10 Hz 采样。用 Gazebo 的 `chassis_odometry_gt` 世界坐标减去出生点 `(3.4, 9.5)`，得到相对出生点的位置。该场景初始偏航为 0。下表以目标 `(1.5, 0)` 为参考，取最接近日志时刻的样本，单位为米。

| 单点测试 | 收到成功时的位置 | 成功约 3 秒后的位置 | 此时距目标 |
| --- | --- | --- | --- |
| 第一次 | (1.494, 0.000) | (1.708, 0.000) | 0.21 |
| 第二次 | (1.410, -0.071) | (1.672, -0.132) | 0.22 |

两次收到成功时底盘仍有约 0.90、1.07 m/s 的平移速度。Nav2 按估计位姿判定到达后，底盘仍会继续移动。两次后续偏差都超过配置的 `xy_goal_tolerance=0.15` m。需要停稳再执行下一步的任务，应额外检查实际速度和位置。

定位日志反复出现 `GICP did not converge`。边导航边自旋时，控制器查询的 TF 比最新数据超前 50–100 ms，`FollowPath` 两次中止后由 Nav2 重试成功。复跑巡逻时也出现了一次 TF 外推报错。上述结果仅验证了本次场景下的任务执行和取消，仍需排查定位收敛、TF 延迟和停车偏差。

本次结束测试后，Nav2 组件容器在关闭地图服务时未正常退出，已单独终止该测试进程。复测时可在独立终端分别观察以下话题。

```bash
ros2 topic echo /red_standard_robot1/cmd_spin
ros2 topic echo /red_standard_robot1/cmd_vel
ros2 topic echo /red_standard_robot1/chassis_odometry_gt
```

<a id="headless"></a>

## 5. 无界面启动 Gazebo

下面的命令替代第 1.2 节，不要同时启动两套 Gazebo。每个终端都先加载第 1.1 节的环境。本次使用服务器模式，单独启动时钟桥和机器人，未启动裁判系统。

**终端 A** 先加载场地并保持暂停。直接加 `-r` 时，本机两次出现 `light_bar_visual` 重名并导致渲染进程崩溃。

```bash
sim=$(ros2 pkg prefix --share rmu_gazebo_simulator)
env -u DISPLAY ign gazebo -s --headless-rendering -v 3 \
  "$sim/resource/worlds/rmuc_2025_world.sdf"
```

**终端 B** 启动时钟桥。

```bash
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

**终端 C** 生成机器人、底盘节点、TF 和传感器桥。

```bash
ros2 launch rmu_gazebo_simulator spawn_robots.launch.py
```

**终端 D** 看到 `OK creation of entity` 后，等渲染初始化完成再解除暂停。本次在启动终端 C 的命令约 7 秒后执行。返回 `data: true` 后继续第 1.3 节。

```bash
ign service -s /world/default/control \
  --reqtype ignition.msgs.WorldControl --reptype ignition.msgs.Boolean \
  --timeout 2000 --req 'pause: false'
```
