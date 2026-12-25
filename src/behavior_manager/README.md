# behavior_manager

上层行为树使用 BehaviorTree.CPP 4 调度导航、底盘自旋和云台扫描。Nav2 负责规划、跟踪和恢复，[fake_vel_transform](../pb2025_sentry_nav/fake_vel_transform) 合成导航速度与附加自旋速度，向底盘发布 `cmd_vel`。云台扫描通过 `cmd_gimbal_joint` 单独发布位置目标。

**首次运行请显式选择 `navigation_test.xml`。** 省略 `bt_xml_file` 会执行原有的 `spin_test.xml`，底盘将以 1 rad/s 自旋，最长 10 分钟。

## 1. Gazebo 快速启动

以下命令在 ROS 2 Humble 工作区根目录执行。示例使用 [gz_world.yaml](../rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml) 中的 `rmuc_2025`、默认 2027 车型和命名空间 `red_standard_robot1`。

### 1.1 编译和环境

首次使用需先按 [导航工程说明](../pb2025_sentry_nav/README.md) 装好依赖并编译整个工作区。定位使用的 [先验点云](../pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/readme.md) 未纳入 Git，需确认 `rmuc_2025.pcd` 已放到对应目录。已有完整工作区且已编译 `rmoss_interfaces` 时，单独编译本包即可。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to behavior_manager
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
  bt_xml_file:="$(ros2 pkg prefix --share behavior_manager)/behavior_trees/test/$tree"
```

[仿真入口](launch/behavior_manager_sim.launch.py) 设置 `use_sim_time:=true`，并调用[通用入口](launch/behavior_manager.launch.py) 启动行为树、底盘自旋和云台扫描服务。导航成功时可看到 `导航任务已结束，结果状态码=4`。树退出后两个服务仍会运行，按 Ctrl+C 结束该 launch，再切换 XML，避免启动两个同名服务。

调试 XML 时可直接指定 `bt_xml_file:="$PWD/src/behavior_manager/behavior_trees/test/$tree"`。各单点示例使用同一个目标，连续测试前先把机器人移回起点附近，否则下一棵树可能立即到达。

## 2. 示例行为树

| 文件 | 执行过程 |
| --- | --- |
| [navigation_test.xml](behavior_trees/test/navigation_test.xml) | 前往 `(1.5, 0)`，把剩余距离、导航时间和恢复次数写入黑板 |
| [navigation_then_spin.xml](behavior_trees/test/navigation_then_spin.xml) | 导航成功后以 1 rad/s 自旋 10 秒，再取消自旋 |
| [navigation_with_spin.xml](behavior_trees/test/navigation_with_spin.xml) | 同时启动导航和自旋。导航到达后取消自旋，任一分支失败会中断另一分支 |
| [patrol_test.xml](behavior_trees/test/patrol_test.xml) | 循环访问 `(1.5, 0) → (1.5, -3.5) → (0, -3.5)`。每点等待 3 秒，任一点失败则退出 |
| [spin_test.xml](behavior_trees/test/spin_test.xml) | 仅自旋，需运行 `fake_vel_transform`，无需导航目标 |
| [gimbal_scan_test.xml](behavior_trees/test/gimbal_scan_test.xml) | 保持初始俯仰角，以 1 rad/s 水平扫描 10 秒。仿真只需启动 Gazebo 并播放 |
| [navigation_with_scan.xml](behavior_trees/test/navigation_with_scan.xml) | 导航到 `(1.5, 0)`，同时水平扫描并在 ±0.2 rad 内往返俯仰 |
| [navigation_with_spin_scan.xml](behavior_trees/test/navigation_with_spin_scan.xml) | 导航到 `(1.5, 0)`，底盘附加自旋 1 rad/s，云台扫描 -1 rad/s |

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

[自旋叶子](include/behavior_manager/bt_nodes/chassis_spin_action.hpp) 接收必填的 `spin_speed`，单位 rad/s。[服务端](src/servers/chassis_spin_server.cpp) 将指令限制在 ±3 rad/s，并持续发布 `cmd_spin`。该任务不会自行成功，速度设为 0 也不会结束。需要限时自旋时，用 `Parallel` 配合 `Sleep`，参考 [navigation_then_spin.xml](behavior_trees/test/navigation_then_spin.xml)。

### GimbalScan

[扫描叶子](include/behavior_manager/bt_nodes/gimbal_scan_action.hpp) 发送 [GimbalScan](action/GimbalScan.action) 目标到相对 Action 名 `gimbal_scan`。[服务端](src/servers/gimbal_scan_server.cpp) 空闲时不发布指令，同一时刻只接受一个目标。测试时关闭手柄等其他向 `cmd_gimbal_joint` 发布指令的节点。

```xml
<GimbalScan yaw_speed="1.0" pitch_speed="0.3" pitch_min="-0.2" pitch_max="0.2"/>
```

| 输入 | 单位 | 说明 |
| --- | --- | --- |
| `yaw_speed` | rad/s | 必填，范围 [-10, 10]，正负号决定方向 |
| `pitch_speed` | rad/s | 范围 [-1, 1]，默认 0 保持起始俯仰角。非零时按初始方向往返 |
| `pitch_min`、`pitch_max` | rad | 默认 -0.46 和 0.46。区间不得超出这两个软件限位，下限须小于上限 |

非有限值、越界参数和抢占请求会被拒绝。每次从最新角度开始，俯仰初值在扫描区间外时按给定速率进入区间。服务端以 10 ms 为周期，按 ROS 时钟积分，跳过回跳和超过 0.1 秒的时间步。Action 反馈包含目标角、实测角及累计积分时间。

- **仿真**使用 `joint_states` 检查有效关节反馈，使用 `robot_base/gimbal_state` 获取 Gazebo 控制器的 IMU 角。启动时先等到两帧间隔不超过 200 ms 的有效控制器反馈。底盘旋转后，IMU 的连续 Yaw 与关节相对角会不同。
- **实车**使用 `serial/gimbal_joint_state` 中的机械关节角。串口发送前将 Yaw 归一化到 [-π, π)。两端的扫描角速度分别相对于各自的控制坐标系，反向等速指令不保证云台在世界系静止。

首次等待有效反馈最多 2 秒，运行中任一必需反馈中断超过 200 ms 后中止。两种超时都按单调时钟计时，恢复反馈后需重新发起任务。取消时若已开始扫描且反馈有效，服务端发送一次最新实测角作为保持目标，随后停止发布。反馈过期时直接停止发布。取消结果不代表机构已停稳。

三个扫描示例在首次下发任务前等待 1 秒，给 DDS 留出建立应答通道的时间，这段等待不计入扫描时长。扫描持续到取消或故障。两个并行导航扫描示例在到点后取消其余任务，任一分支失败或主机时间达到 30 秒时中断整棵树并请求取消。若目标答复丢失，客户端可能无法取得句柄，需另行确认服务端状态。

在已启动串口、确认云台反馈和控制权后，实车单独扫描使用以下命令。运行含导航的示例前请按实车地图调整坐标并启动 Nav2。

```bash
source install/setup.bash
ros2 launch behavior_manager behavior_manager.launch.py \
  bt_xml_file:="$PWD/src/behavior_manager/behavior_trees/test/gimbal_scan_test.xml"
```

在工作区根目录执行自动化测试。测试在独立命名空间模拟反馈，不连接实车。

```bash
colcon test --packages-select behavior_manager --ctest-args -R test_gimbal_scan --output-on-failure
```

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
