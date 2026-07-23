# 饲喂机器人增强版工作空间

这是一个基于 ROS 2 Humble 的兔舍饲喂机器人工作空间。它包含机器人模型、Gazebo/RViz/MoveIt 仿真、保存的演示轨迹，以及一套已经在**上机械臂 1 与其 Z 轴**上完成真实硬件验证的安全执行流程。

项目分为两个层次：

1. **整机仿真层**：包含横移轴、三套 SCARA 机械臂、Z 轴、兔笼、碰撞模型、Gazebo、RViz 和两工位演示轨迹。
2. **真实硬件层**：当前只支持上机械臂 1 的三个 CAN 关节和它的一条 RS485 Z 轴。

> 重要安全边界：Gazebo、RViz、Mock 或规划成功，不等于实机验收。实机只能使用本文的“单工位真实执行流程”；不能把整机保存轨迹或旧的直连脚本直接发给已安装的机械装置。

## 当前已经实现什么

当前上机械臂 1 已真实跑通以下流程：

```text
安全预检
  -> Z 轴 ORG 回零 + 三个 CAN 关节回零
  -> Z 轴抬升
  -> 机械臂靠近投料点
  -> 停留 2 秒
  -> 机械臂撤回
  -> Z 轴下降
  -> 自动关闭软件运动许可
```

每一个运动阶段结束后，程序都会读取真实反馈并检查误差，确认成功后才进入下一阶段。

目前的“投料”是机械臂到达投料姿态并停留 2 秒；**独立的真实出料/投料执行器还没有接入本项目控制**。

## 系统怎样工作

```text
运行时投料目标 / 标称目标
          |
          v
station_task_manager.py ---- MoveIt / move_group ---- 避碰轨迹
          |                              |
          | FollowJointTrajectory        |
          v                              v
upper_arm1_hardware_bridge.py ---- /joint_states ---- robot_state_publisher -> RViz
          |
          +-- USB-CAN / RS04 CSP -> CAN ID 1、2、3
          |
          +-- RS485 / CL2C PR  -> upper_arm_1_z_joint
```

可以把它理解为：

- **任务管理器**负责“要去哪里、先做哪一步、每一步是否成功”。
- **MoveIt**负责“怎样避开碰撞地规划关节轨迹”。
- **硬件桥接器**负责“把经过授权的轨迹安全地转换为 CAN 和 RS485 指令”。
- **机器人状态发布器**负责“根据关节角度计算每个连杆在空间中的姿态”。
- **RViz**负责“显示”；它不直接控制电机。

真实硬件运行时，CAN 和 RS485 端口只能由硬件桥接器占用。

## 项目结构

| 路径 | 内容 |
| --- | --- |
| `src/feed_robot_scara_description/urdf/` | Xacro：机器人、兔笼、关节、外观和碰撞定义。 |
| `src/feed_robot_scara_description/meshes/` | STL 外观模型和简化模型。 |
| `src/feed_robot_scara_description/launch/` | Gazebo、RViz、仿真与实机启动文件。 |
| `src/feed_robot_scara_description/config/` | 硬件映射、单工位配置、Gazebo 控制器配置。 |
| `src/feed_robot_scara_description/scripts/` | ROS 节点、命令行工具、旧播放器、诊断和调参程序。 |
| `src/feed_robot_scara_description/hardware/` | CAN/RS485 安全接口和轨迹采样代码。 |
| `src/feed_robot_scara_description/test/` | 离线自动测试；测试不会打开真实串口。 |
| `src/feed_robot_scara_moveit_config/` | MoveIt 的 SRDF、规划器、关节限制、控制器和启动文件。 |
| `output/*.yaml` | 用于仿真的保存轨迹。其他运行时遥测和结果不提交到 Git。 |
| `README.md` | 英文说明。 |

## 环境与编译

目标环境为 Ubuntu + ROS 2 Humble。使用硬件工具前，还需要安装 MoveIt 2、Gazebo 相关依赖、Python 3 和 `pyserial`。

```bash
source /opt/ros/humble/setup.bash
cd ~/feed_robot_plus_ws
colcon build --symlink-install
source install/setup.bash
```

修改代码后可运行离线测试：

```bash
python3 -m pytest -q \
  src/feed_robot_scara_description/test/test_task_manager_safety.py \
  src/feed_robot_scara_description/test/test_upper_arm1_hardware_backend.py \
  src/feed_robot_scara_description/test/test_station_planner.py \
  src/feed_robot_scara_description/test/test_target_validator.py
```

## 主要 ROS 节点

### `robot_state_publisher`

这是 ROS 自带节点。它读取 Xacro 生成的 `robot_description`，再把 `/joint_states` 中的关节位置转换为 TF 坐标变换。MoveIt 和 RViz 都依赖它，才能知道机械臂当前的空间姿态。

### `move_group`

这是 MoveIt 的核心规划节点。任务管理器向它请求 `upper_arm_1` 的避碰轨迹，它返回关节轨迹。它在本项目中只负责规划，**不会**打开 CAN/RS485，也不会直接驱动电机。

### `upper_arm1_hardware_bridge.py`

这是实机硬件桥接器，也是唯一允许占用 USB-CAN 与 RS485 端口的节点。它负责：

- 读取电机位置、故障和总线状态；
- 发布真实 `/joint_states`；
- Z 轴 ORG 回零和三个 CAN 关节主机定义回零；
- 接收关节轨迹 Action；
- 三个平面关节使用 RS04 CSP，Z 轴使用 CL2C PR；
- 保持连续原始角度参考，避免 ID3 在等价的 `0` 与 `2*pi` 之间跳变并整圈旋转；
- 在回零、运动许可和任务确认条件不满足时拒绝运动。

它启动时默认禁止运动；只有加上 `real_io:=true` 才会打开物理端口。

### `station_task_manager.py`

这是单工位任务状态机。它接收一个目标，依次调用 MoveIt 规划各阶段，把轨迹发送给桥接器，读取反馈验证，并把最终结果保存为 JSON。

正常状态流为：

```text
HARDWARE_CHECK
-> HOME_OR_READY_CHECK
-> VALIDATE_TARGET
-> Z_RAISE
-> APPROACH
-> FEED_HOLD
-> RETRACT
-> Z_LOWER
-> DONE
```

### RViz 与 Gazebo

- **RViz**：只显示模型、TF、轨迹和关节状态，不控制电机。
- **Gazebo**：仿真环境，用于检查模型、碰撞与轨迹。它与真实硬件桥接器相互独立。

### 目标辅助程序

- `submit_single_station_target.py`：当前实机单工位的标准命令行客户端。它发布目标、确认一次任务、启动任务；不会直接控制电机。
- `virtual_single_station_target.py`、`virtual_feed_target_camera.py`：测试/开发用目标发布器。
- `plan_to_feed_target.py`、`validate_feed_target_centers.py`：规划和几何检查工具。

## ROS 话题、动作和服务

下面的名称来自实机执行配置 `config/single_station_hardware_execute.yaml`。

### 话题（Topics）

| 名称 | 类型 | 发布者 -> 订阅者 | 作用 |
| --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 硬件桥接器 -> 状态发布器、MoveIt、任务管理器、RViz | 上机械臂 1 的真实关节状态，以及未测量轴的声明停放状态。 |
| `/feed_robot/upper_arm1/hardware_status` | `std_msgs/msg/String`（JSON） | 硬件桥接器 -> 任务管理器 | 总线在线状态、故障、回零状态、运动许可和最近反馈。 |
| `/feed_robot/single_station/target_request` | `std_msgs/msg/String`（JSON） | 目标客户端 -> 任务管理器 | 原子化实机目标请求，含姿态和请求 ID；这是实机推荐入口。 |
| `/feed_robot/single_station/target` | `geometry_msgs/msg/PoseStamped` | 旧客户端/可视化客户端 -> 任务管理器 | 旧版姿态目标；在实机配置中禁用为输入。 |
| `/feed_robot/single_station/target_valid` | `std_msgs/msg/Bool` | 旧客户端 -> 任务管理器 | 旧目标路径的有效标志。 |
| `/feed_robot/single_station/cancel` | `std_msgs/msg/Bool` | 操作员/客户端 -> 任务管理器 | 请求取消任务；管理器随后请求桥接器停止。 |
| `/feed_robot/single_station/status` | `std_msgs/msg/String`（JSON） | 任务管理器 -> 观察者 | 当前状态机阶段和进度。 |
| `/feed_robot/single_station/result` | `std_msgs/msg/String`（JSON，瞬态保存） | 任务管理器 -> 观察者 | 最终成功/失败、耗时、终点状态和结果文件路径。 |

### 动作（Action）

| 名称 | 类型 | 客户端 -> 服务端 | 作用 |
| --- | --- | --- | --- |
| `/upper_arm1_hardware_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 任务管理器 -> 硬件桥接器 | 执行三个 CAN 平面关节，或只执行一条 Z 轴。桥接器会拒绝混合/未知关节集合。 |

这个 Action 主要是内部接口。操作员应使用 `submit_single_station_target.py`，而不是手工拼接关节轨迹。

### 硬件桥接器服务

| 服务 | 类型 | 作用 |
| --- | --- | --- |
| `/feed_robot/upper_arm1/health_check` | `std_srvs/srv/Trigger` | 只读获取 CAN、RS485、反馈新鲜度、故障和会话准备状态。 |
| `/feed_robot/upper_arm1/safe_stop_preflight` | `std_srvs/srv/Trigger` | 向 RS04 发送 Type-4 停止帧并读取 Type-2 故障反馈。它可能释放保持力矩，必须确认机构安全。 |
| `/feed_robot/upper_arm1/home` | `std_srvs/srv/Trigger` | 实际运动：Z 轴按配置寻找 ORG，随后 CAN 关节回到主机定义零位；成功后仍保持运动许可关闭。 |
| `/feed_robot/upper_arm1/set_motion_enabled` | `std_srvs/srv/SetBool` | 打开或关闭短时软件运动许可。设为 `true` 本身不会运动，但必须在超时前启动已确认任务。 |
| `/feed_robot/upper_arm1/stop` | `std_srvs/srv/Trigger` | 取消软件运动并请求安全停止；它不能替代物理急停。 |

### 任务管理器服务

| 服务 | 类型 | 作用 |
| --- | --- | --- |
| `/feed_robot/single_station/target_ready` | `std_srvs/srv/Trigger` | 确认一个新鲜、有效目标已经到达任务管理器。 |
| `/feed_robot/single_station/confirm_next_task` | `std_srvs/srv/Trigger` | 在短确认窗口内批准一次实机任务；要求硬件健康、已回零且运动许可已打开。 |
| `/feed_robot/single_station/start` | `std_srvs/srv/Trigger` | 启动已经确认的任务。 |

## 真实硬件执行流程

### 每次实机运行前

1. 确认机械空间、线缆、停放姿态和物理急停。
2. 确认当前只有上机械臂 1 与其 Z 轴参与。
3. 桥接器运行时，不要启动旧的直连 CAN/RS485 工具；桥接器独占两个端口。
4. 启动实机执行节点。启动本身不会让机械臂运动。

终端 1：

```bash
cd ~/feed_robot_plus_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  real_io:=true \
  real_motion:=true \
  operator_confirmed:=true \
  parked_joints_confirmed:=true \
  safe_stop_preflight:=true
```

终端 2，等待启动完成后：

```bash
cd ~/feed_robot_plus_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 读取故障，并发送一次明确的 Type-4 安全停止预检。
ros2 service call /feed_robot/upper_arm1/safe_stop_preflight \
  std_srvs/srv/Trigger "{}"

# 实际运动：Z 轴寻找 ORG，随后 CAN 关节回零。
ros2 service call /feed_robot/upper_arm1/home \
  std_srvs/srv/Trigger "{}"

# 打开一次任务的运动许可，最长 60 秒。
ros2 service call /feed_robot/upper_arm1/set_motion_enabled \
  std_srvs/srv/SetBool "{data: true}"

# 发布标称目标、确认一次任务并启动。
ros2 run feed_robot_scara_description submit_single_station_target.py \
  --config config/single_station_hardware_execute.yaml \
  --use-nominal \
  --confirm-and-start
```

最后一条命令会启动真实动作。任务成功或失败后，管理器都会关闭软件运动许可。发生即时危险时应优先使用物理急停；普通软件停止命令为：

```bash
ros2 service call /feed_robot/upper_arm1/stop std_srvs/srv/Trigger "{}"
```

### 只读硬件检查

以下模式只打开端口读取反馈，不允许回零或运动：

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml \
  real_io:=true
```

之后在另一终端调用 `/feed_robot/upper_arm1/health_check`。

## Gazebo 与 RViz

运行保存的两工位仿真（第 1–9 段）：

```bash
cd ~/feed_robot_plus_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py \
  trajectory:=$PWD/output/left_cage_sequence_trajectory.yaml \
  segments:=1-9 \
  speed_scale:=1.0
```

| 启动文件 | 用途 |
| --- | --- |
| `display.launch.py` | 在 RViz 显示机器人模型。 |
| `gazebo.launch.py` | 启动 Gazebo 场景。 |
| `gazebo_control.launch.py` | 启动带 ROS 2 控制器的 Gazebo。 |
| `gazebo_rviz_control.launch.py` | Gazebo 控制器仿真加 RViz。 |
| `single_station_online.launch.py` | 在线单工位仿真流程。 |
| `single_station_hardware.launch.py` | 实机能力启动文件；默认是安全的无 I/O 模式。 |

## 旧工具与诊断工具

下列程序保留用于诊断、数据采集、调参或历史轨迹回放，**不是**当前推荐的实机执行路径：

- `play_upper_arm1_smooth_hardware.py`
- `execute_saved_trajectory.py`
- `upper_arm1_can_trajectory_executor.py`
- `rs04_usbcan_serial_driver.py`
- `rs485_modbus_driver.py`
- `home_upper_arm1_can_zero.py`
- `home_upper_arm1_z_rs485.py`
- 各类增益调参和遥测脚本

桥接器占用 CAN/RS485 时，绝不能同时运行这些工具。需要状态时应调用桥接器的健康检查服务，而不是启动第二个串口客户端。

## 当前限制与下一步

- 已实机验证的只有上机械臂 1 与其 Z 轴。
- 当前投料停留是定时动作，没有接入真实出料器控制。
- 实际兔舍为每侧 18 个兔笼，需要数据驱动的笼位布局和可恢复的多工位调度器，不能复制固定轨迹。
- 新兔笼尺寸、目标点、负载、机械改动或电机参数改动后，都必须重新进行仿真和人工监督下的实机验证。

更详细的几何、接线和规划资料见：

- `HUMBLE_NEW_SYSTEM_CODEX_HANDOFF.md`
- `src/feed_robot_scara_description/docs/project_handover_2026-07-19.md`
- `src/feed_robot_scara_description/docs/real_hardware_test_checklist.md`
- `src/feed_robot_scara_description/docs/upper_arm1_hardware_backend.md`
