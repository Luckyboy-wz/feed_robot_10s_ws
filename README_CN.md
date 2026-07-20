# 饲喂机器人工作空间

这是基于 ROS 2 Humble 的兔舍自动投料机器人项目。项目包含 Gazebo/RViz/MoveIt 模型、碰撞模型、保存的演示轨迹，以及用于**上机械臂 1＋其 Z 轴**的带安全门禁真实执行后端。

## 当前范围

- Gazebo/MoveIt 模型：横移轴、三套 SCARA 机械臂、三条 Z 轴及兔笼碰撞模型。
- 两工位演示轨迹：`output/left_cage_sequence_trajectory.yaml`，共 1–9 段。
- 当前真实台架：仅上机械臂 1 的 CAN ID 1–3，以及 `upper_arm_1_z_joint` 的 RS485 模组。
- 真实后端只是受控的单工位测试路径，不是完整 13 轴生产控制器。禁止把完整仿真轨迹直接发送到真实台架。

几何、接线历史、已知限制和“18 个兔笼 × 双侧”规划见：[项目交接文档](src/feed_robot_scara_description/docs/project_handover_2026-07-19.md)。

## 编译

```bash
source /opt/ros/humble/setup.bash
cd ~/feed_robot_ws
colcon build --symlink-install
source install/setup.bash
```

## 运行完整 Gazebo 仿真

下列命令仅用于仿真，播放完整 1–9 段，包含第二工位。

```bash
source /opt/ros/humble/setup.bash
source ~/feed_robot_ws/install/setup.bash
cd ~/feed_robot_ws

ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py \
  trajectory:=/home/$USER/feed_robot_ws/output/left_cage_sequence_trajectory.yaml \
  segments:=1-9 \
  speed_scale:=1.0
```

## 上机械臂 1 真实后端

支持的真实路径是 `single_station_hardware.launch.py` 加
`upper_arm1_hardware_bridge.py`。它与 Gazebo 和旧的保存轨迹播放器刻意隔离。

Gazebo、RViz、Mock 或 plan-only 的成功都不等于实机验收。任何真实运动前，操作员必须人工确认：三台 CAN 关节位于已验证的安全停放区；到主机定义零位的路线无干涉；Z 轴可朝 ORG 开关方向搜索；物理急停可立即使用。

桥接后端分为三个阶段：

1. **无 I/O**：默认安全模式；不打开串口，不能运动。
2. **只读健康检查**：只读取两个总线的反馈和故障；不能回零或运动。
3. **显式执行**：必须使用执行 YAML、显式启动参数、成功回零、运行时运动门和一次任务确认。

### 1. 无 I/O 启动或 Mock 检查

默认命令不打开 CAN 或 RS485：

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py
```

如需检查 ROS 流程，可使用内存 Mock；它不会访问适配器或电机：

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  mock:=true
```

### 2. 真实只读健康检查

完成上电、接线、空间和物理急停检查后，以 plan-only 配置启动真实只读 I/O：

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml \
  real_io:=true
```

在另一终端请求一次最新状态：

```bash
ros2 service call /feed_robot/upper_arm1/health_check std_srvs/srv/Trigger "{}"
```

返回状态必须显示两个总线在线、关节反馈新鲜、CAN 故障状态已知且无故障。该模式不能发送回零或运动命令。

### 3. 显式真实回零和一次单工位任务

仅当操作员再次确认安全停放姿态和回零方向后，才能启动执行配置。启动本身仍不会运动：

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  real_io:=true \
  real_motion:=true \
  operator_confirmed:=true \
  parked_joints_confirmed:=true
```

随后按顺序执行；若状态、方向、声音或空间有任何异常，立即停止：

```bash
# 这是实际运动：Z 轴寻找 ORG，随后三个 CAN 关节回到主机定义零位。
ros2 service call /feed_robot/upper_arm1/home std_srvs/srv/Trigger "{}"

# 仅在回零成功后执行。
ros2 service call /feed_robot/upper_arm1/set_motion_enabled std_srvs/srv/SetBool "{data: true}"

# 发布一个带时间戳的标称目标，确认一次任务，然后启动。
ros2 run feed_robot_scara_description submit_single_station_target.py \
  --config config/single_station_hardware_execute.yaml \
  --use-nominal \
  --confirm-and-start
```

任务管理器会用 MoveIt 为当前目标规划；RS485 PR 执行 Z 端点，CAN CSP 流执行三个平面关节；每阶段校验后撤回、下降，并在终态关闭软件运动门。执行前必须已确认标称目标和物理投料口高度适用于当前安装。

软件停止命令如下；发生即时危险时应先使用物理急停：

```bash
ros2 service call /feed_robot/upper_arm1/stop std_srvs/srv/Trigger "{}"
```

软件停止不能替代物理急停，也不能替代已验证的机械抱闸功能。

### 旧直连工具不是当前真实执行流程

`play_upper_arm1_smooth_hardware.py`、`upper_arm1_can_trajectory_executor.py`、
`rs04_usbcan_serial_driver.py`、`rs485_modbus_driver.py` 和旧的直连回零工具均为旧路径/诊断工具。不要将它们用于本后端；桥接节点占用 CAN 或 RS485 时，严禁并行启动其中任意一个。桥接节点运行期间，应使用 `/feed_robot/upper_arm1/health_check`，不要再打开第二个直连状态查询工具。

## 后续规划

实际兔舍每列有 18 个兔笼且左右均需投料。不能把两工位演示轨迹复制 36 次；下一阶段应采用数据驱动的笼位布局和可恢复、可记录单笼结果的任务状态机。
