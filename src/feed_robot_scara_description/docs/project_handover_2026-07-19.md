# 饲喂机器人项目交接与规划说明

> 目的：这份文档供下一位开发者或 GPT 快速接手。它区分了已验证事实、当前台架能力和未完成工作。任何涉及真实电机的修改都必须保持这一边界，不能把 Gazebo 成功等同于真实硬件可运行。

## 1. 项目目标

本项目是 ROS 2 Humble 下的兔舍自动投料机器人。机器人主体沿兔笼长度方向横移，配置三套 SCARA 投料臂：两套上层机械臂和一套下层机械臂。每套机械臂包含一条 Z 向直线模组和三个平面转动关节。末端投料口需要到达料盒上方指定安全高度后完成投料和撤回。

当前场景仅建模了左右两个兔笼实体和两个横移工位，用于运动学、碰撞和轨迹验证。真实业务目标不是只服务两个工位：一列有 18 个兔笼，左右两侧均需要投料，最终应支持至少 36 个笼位的参数化任务生成、排程、仿真和执行。

## 2. 工作空间、软件环境和构建

- 工作空间：`/home/robrob/feed_robot_ws`
- ROS：ROS 2 Humble，Ubuntu 原生系统。
- 主要软件：Gazebo Classic、RViz2、MoveIt 2、`ros2_control`、Python `rclpy`、PyYAML、pyserial。
- 主要功能包：
  - `feed_robot_scara_description`：模型、Gazebo、轨迹、硬件协议与工具。
  - `feed_robot_scara_moveit_config`：MoveIt 规划组、SRDF、控制器、运动限制。

常用初始化：

```bash
source /opt/ros/humble/setup.bash
source ~/feed_robot_ws/install/setup.bash
cd ~/feed_robot_ws
```

修改包内 Python、Xacro、配置后：

```bash
colcon build --packages-select feed_robot_scara_description feed_robot_scara_moveit_config --symlink-install
source install/setup.bash
```

## 3. 当前项目目录和职责

```text
src/
├── feed_robot_scara_description/
│   ├── urdf/
│   │   ├── feed_robot_scene.urdf.xacro      完整场景、兔笼、目标点、横移轴、三套机械臂
│   │   ├── scara_arm_macro.xacro            上层/下层 SCARA 宏、关节、视觉与碰撞
│   │   ├── feed_robot_scara.urdf.xacro      较基础的机器人入口
│   │   └── feed_targets_macro.xacro         投料目标点宏
│   ├── meshes/
│   │   ├── visual/                           原始视觉 STL
│   │   └── visual_simplified/                简化 STL，当前碰撞也主要使用它们
│   ├── config/
│   │   ├── hardware_interface.yaml          RS485/CAN 轴映射、比例、偏置、端口
│   │   └── gazebo_ros2_controllers.yaml     Gazebo 控制器
│   ├── launch/                              RViz、Gazebo、MoveIt、轨迹播放启动文件
│   ├── scripts/                             规划、回零、CAN/RS485 驱动、执行与调参脚本
│   ├── docs/                                协议、仿真、硬件检查与本交接文档
│   └── worlds/feed_robot_empty.world
└── feed_robot_scara_moveit_config/
    ├── config/feed_robot_scene.srdf          MoveIt 自碰撞矩阵与规划组
    ├── config/joint_limits.yaml              MoveIt 速度/加速度限制
    └── launch/                               MoveIt/RViz 启动

output/left_cage_sequence_trajectory.yaml
    当前保存的两工位、九段全机器人轨迹。
```

## 4. 机器人、坐标与当前模型

### 4.1 场景关节

完整模型有 13 个可规划关节：

```text
base_linear_joint
lower_arm_z_joint, lower_arm_joint1, lower_arm_joint2, lower_arm_end_effector_joint
upper_arm_1_z_joint, upper_arm_1_joint1, upper_arm_1_joint2, upper_arm_1_end_effector_joint
upper_arm_2_z_joint, upper_arm_2_joint1, upper_arm_2_joint2, upper_arm_2_end_effector_joint
```

横移轴为 `base_linear_joint`。三套机械臂均随 `robot_base_link` 一起横移。

### 4.2 当前安装坐标

来源：`urdf/feed_robot_scene.urdf.xacro`，单位为米。

| 对象 | world 坐标 |
| --- | --- |
| 上机械臂 1 安装点 | `(0.140, 0.290, 1.409)` |
| 上机械臂 2 安装点 | `(-0.140, 0.290, 1.409)` |
| 下机械臂安装点 | `(0, 0.325, 1.019)` |
| 左兔笼场景参考点 | `(0.450, 1.678, 0)` |
| 右兔笼场景参考点 | `(0.450, -1.828, 0)` |

上机械臂 Z 零点已经重新定义：物理 ORG 原点开关为软件 `z=0`，它比原机械下限高 90 mm。因此上层 Z 的模型范围为 `[-0.09, 0.31] m`，但原点为 `0 m`。真实 RS485 映射将软件正 Z 映射为负编码器计数，即正 Z 为上升。

### 4.3 关节范围和方向约束

模型中上机械臂 1 的限制为：

- `upper_arm_1_joint1`：`[-pi/2, +pi/2]`。
- `upper_arm_1_joint2`：`[0, +pi]`。
- `upper_arm_1_end_effector_joint`：`[-pi, 0]`。
- `upper_arm_1_z_joint`：`[-0.09, 0.31] m`。

真实直接播放器也对三 CAN 轴实施源坐标限位，防止软件将有限位的关节绕圈回零。操作者最后确认的观察方向约定是“从机械臂上方向下看”，并要求工作方向为 ID1 逆时针、ID2 顺时针、ID3 逆时针。真实旋向与 URDF 正向之间由 `play_upper_arm1_smooth_hardware.py` 的 `scale=-1` 和 `offset` 转换；接线、减速比或装配变更后必须重新做小角度验证，不能仅相信这段历史记录。

### 4.4 视觉与碰撞

当前模型不再使用笼子或机械臂的大矩形占位碰撞体：

- 两个兔笼使用简化兔笼 STL 作为视觉和碰撞。
- 上、下机械臂的底座、Z 滑台、连杆 1、连杆 2、末端均使用各自简化 STL 碰撞体，未合并为一个机械臂碰撞体。
- 机器人主体 `robot_body_link` 使用简化 `robot_body.STL` 作为碰撞体。
- 旧的料盒矩形碰撞占位链接已删除。
- SRDF 只允许必要的相邻关节、固定安装面等碰撞豁免；非相邻连杆、机械臂之间、机械臂与外壳/兔笼仍应参与碰撞检查。

注意：完整 STL 作为碰撞网格会提高 Gazebo/MoveIt 计算量。后续扩展为 36 个笼位时，应保留外形准确但三角面更少的碰撞 STL，视觉网格与碰撞网格分离。

## 5. 投料目标、规划与当前九段轨迹

### 5.1 投料目标

投料目标以固定 TF/URDF frame 表示，例如：

```text
left_upper_box_01_target ... left_upper_box_04_target
left_lower_box_01_target ... left_lower_box_02_target
```

当前规划器会把目标点 z 坐标加上 `outlet_clearance=0.05 m`，即投料口保持在料盒上端 50 mm。轨迹规划使用的关节容差默认已收紧为 `0.0005 m`，目的是减少“规划点看似成功但投料高度偏差”的问题。

### 5.2 规划器

核心脚本：`scripts/plan_left_cage_sequence.py`。

它读取目标 frame 或 `/feed_target_centers`，使用 MoveIt 规划组 `all_feed_arms_with_base` 生成并保存 YAML。当前轨迹文件是：

```text
output/left_cage_sequence_trajectory.yaml
```

当前共有九段：

| 段 | 名称 | 含义 |
| --- | --- | --- |
| 1 | Raise all Z axes to feed heights | 三条 Z 轴抬至投料高度 |
| 2 | Station 1 retracted | 横移位于工位 1，三臂收回 |
| 3 | Station 1 feed | 三臂对左侧第一组料盒投料 |
| 4 | Station 1 retract | 三臂撤回 |
| 5 | Station 2 retracted | 横移到 `x=0.900 m` |
| 6 | Station 2 feed | 三臂对第二组料盒投料 |
| 7 | Station 2 retract | 三臂撤回 |
| 8 | Lower all Z axes | 降低三条 Z 轴 |
| 9 | Return home | 横移回原点及全系统回收 |

Gazebo 最新日志已验证这 1–9 段均成功发送并完成，不是只执行了第一工位。第二工位发生在第 5–7 段，通常在播放开始约 29 秒后；完整演示约 75 秒。

### 5.3 仿真启动命令

```bash
source /opt/ros/humble/setup.bash
source ~/feed_robot_ws/install/setup.bash
cd ~/feed_robot_ws

ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py \
  trajectory:=/home/robrob/feed_robot_ws/output/left_cage_sequence_trajectory.yaml \
  segments:=1-9 \
  speed_scale:=1.0
```

`segments` 留空同样表示全部段。Gazebo/RViz 轨迹使用 `execute_saved_trajectory.py --mode action` 向 `all_feed_arms_with_base_controller` 发送标准 `FollowJointTrajectory`。

## 6. 真实硬件现状

### 6.1 当前已接入并验证通信的台架

当前真实台架不是完整 13 轴系统，仅有：

- 上机械臂 1：RS04 CAN 电机 ID 1、2、3。
- 上机械臂 1 的 Z 向 Leadshine 直线模组。

已观测到的稳定设备路径：

| 用途 | 设备路径 | 说明 |
| --- | --- | --- |
| USB-CAN | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` | CH340 类 USB-CAN，921600 baud，非 SocketCAN/SLCAN |
| Z 轴 RS485 | `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_ABBCDTUG-if00-port0` | FTDI，Modbus RTU，9600 8N1，slave ID 1 |
| 另一串口 | Prolific USB serial | 曾作为 RS232 出现，不应猜测为 CAN 或 Z 轴 |

USB 枚举会变化，应优先使用 `/dev/serial/by-id/`，不要硬编码 `/dev/ttyUSBn`。

### 6.2 RS485 Z 轴配置

来源：`config/hardware_interface.yaml`。

- 驱动器：Leadshine `CL2C-RS57`。
- 电机：`57CME12X-BZ`。
- 协议：Modbus RTU，PR 绝对位置模式。
- 从站地址：`1`。
- 缩放：`position_scale: -1000000.0`，即 1 m 对应 1,000,000 脉冲，软件正 Z 对应原始负计数。
- ORG 原点开关实测位置：原始 `+20` 脉冲，因此 `position_offset: 20.0`，软件零点为该开关位置。
- 归零：使用 ORG 输入、原始 `positive` 搜索方向；归零完成必须验证 `home_complete` 且原始位置在 20 脉冲附近。

归零脚本：`scripts/home_upper_arm1_z_rs485.py`。只读状态命令：

```bash
ros2 run feed_robot_scara_description query_rs485_status.py \
  --joint upper_arm_1_z_joint \
  --port /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_ABBCDTUG-if00-port0 \
  --enable-bus
```

重要限制：`base_linear_joint` 在配置中仍暂时写成 Modbus 地址 `1`，与上机械臂 1 的 Z 轴冲突。这是单轴测试时期的占位配置。未给横移模组分配真实、唯一的地址并改完配置前，绝不能用通用硬件执行器同时执行 `base_linear_joint` 和 `upper_arm_1_z_joint`。

### 6.3 CAN 关节配置

- 电机协议是厂家私有 RS04 协议，USB-CAN 数据帧不是标准 SocketCAN。
- 主站 ID：`0xFD`（253）。
- 当前电机 ID：ID1 大臂、ID2 小臂、ID3 末端。
- 实物曾出现低速/加减速抖动，尤其 ID2 小臂。旧的 ROS 回调逐点发送方式会出现命令积压和突发重放，进一步放大抖动。
- 当前推荐的真实 CAN 轨迹路径是固定频率 CSP 直接播放器，不再通过每个 ROS 回调直接发送一个轨迹点。
- ID2 的 CSP 参数曾调至 `spd_kp=30` 后明显改善；这是现场调参结论，应通过只读工具再次确认，播放器不应擅自覆盖它。

只读 CAN 检查：

```bash
ros2 run feed_robot_scara_description check_rs04_usbcan_bus.py \
  --port /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --ids 1,2,3
```

该命令仅 ping 和读取 `run_mode`、`mechPos`、`mechVel`、`VBUS`，不发位置或使能动作。

## 7. 真实硬件播放器和安全语义

### 7.1 推荐的当前单臂播放器

脚本：`scripts/play_upper_arm1_smooth_hardware.py`。

它直接独占 USB-CAN 串口，按 100 Hz 线性插补保存的 YAML，控制 ID1–ID3。它实现：

1. Z 轴 ORG 回零和位置验证。
2. 三 CAN 轴读取 `mechPos`，选择不越过机械限位的最近回零方向。
3. 确认三轴到达主机定义的回零目标，默认误差不大于 `0.035 rad`。
4. 以 CSP 流播放所选轨迹段。
5. 最后 CAN 三轴回零，Z 轴也可执行轨迹端点和最终零点。

主机定义的 CAN 原始回零目标：ID1=`3.1416`，ID2=`0.0`，ID3=`1.5708 rad`。直接播放器有额外的软件限位，防止 ID3 绕圈。

### 7.2 当前“单臂完整动作”定义

真实台架没有横移轴、下机械臂或上机械臂 2 的可用硬件映射。因此不能将完整 YAML 的 1–9 直接发给真实台架。当前可安全执行的单臂完整动作选择相关段：

```text
1–4, 8–9
```

其语义为：Z 原点确认 -> 三轴回零确认 -> Z 抬升 -> 工位 1 投料 -> 撤回 -> Z 降下 -> 全部回零。第 5–7 段属于需要横移到 `x=0.9 m` 的第二工位；在真实横移轴没有配置前，禁止为“看起来完整”而让上臂在原地执行第二工位姿态。

执行命令：

```bash
ros2 run feed_robot_scara_description play_upper_arm1_smooth_hardware.py \
  --trajectory output/left_cage_sequence_trajectory.yaml \
  --segments 1-4,8-9 \
  --play-lift-trajectory \
  --port /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --lift-port /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_ABBCDTUG-if00-port0 \
  --enable-bus
```

### 7.3 近期修改和验证状态

为实现真实单臂完整动作，播放器新增可选 `--play-lift-trajectory`：读取每个所选 YAML 段的 `upper_arm_1_z_joint` 末端位置，以 RS485 PR 绝对位置命令移动 Z，并连续三次确认到位，再进入该段 CAN 动作。

已发现并修复两项软件问题：

1. YAML 第 2 段是零时长单点“收回保持段”，旧播放器错误要求每段至少两个点，现已允许单点段。
2. CL2C 对 Modbus 批量写 `0x10` 没有回复。Z 轴 PR 参数已改为逐个 `0x06` 写入 `0x6200–0x6207`，且每帧保持 30 ms 间隔。此修复已通过 Python 语法、编译和无硬件干跑；修改后的真实 PR 连续执行尚需在操作员确认安全时重新实测。

另一个已修复的问题是抱闸/使能反复动作。旧实现每个 Z 段均执行：

```text
0x000F = 1 -> PR 移动 -> 到位 -> 0x000F = 0
```

这会使每段停止时交还 DI 使能，下一段又重新强制使能，若抱闸逻辑关联使能就会听到重复动作。现实现改为：整套单臂动作只在第一段前 `0x000F=1` 一次，所有 Z 段保持使能，最终 Z 回零确认后 `0x000F=0` 一次；异常退出也会尝试释放。该逻辑已做两阶段模拟单元检查和完整无硬件干跑验证，尚应在真实机械上做一次低风险验证。

### 7.4 绝对安全规则

- 真实运动前先执行 CAN/RS485 只读在线检查。
- 同一时间只能有一个进程独占 USB-CAN 串口。不要同时运行直接播放器、`rs04_usbcan_serial_driver.py`、`upper_arm1_can_trajectory_executor.py`。
- 同一时间只能有一个进程独占 FTDI RS485 串口。
- 归零失败、位置读取失败、目标到位超时或故障位出现时，必须阻断后续投料，不得降级为“继续执行”。
- 初次修改方向、比例、限位、速度、加速度或固件参数时，只允许小行程、空载、人工急停就绪的测试。
- `0x000F` 是 CL2C 的软件强制使能，不是独立的抱闸命令；其与物理抱闸的实际关系由驱动器 DI/DO 配置决定。不要在不了解现场 DI/DO 配置的情况下把它当作机械制动控制。

## 8. 关键脚本速查

| 文件 | 职责 | 当前建议 |
| --- | --- | --- |
| `plan_left_cage_sequence.py` | MoveIt 两工位规划、保存 YAML | 后续改造成参数化全兔舍规划器的主要起点 |
| `execute_saved_trajectory.py` | YAML 通用执行器，支持 joint_states/topic/action/hardware | 仿真可用；完整真实系统硬件地址齐全前不要直接用 hardware 模式 |
| `gazebo_rviz_play_trajectory.launch.py` | Gazebo+RViz 播放保存的全轨迹 | 当前 1–9 已验证成功 |
| `play_upper_arm1_smooth_hardware.py` | 当前推荐的单臂真实 CSP+Z 执行器 | 仅适用于已接入的上机械臂 1 + Z |
| `home_upper_arm1_z_rs485.py` | Z 轴 ORG 回零和验证 | 是真实动作的强制前置步骤 |
| `home_upper_arm1_can_zero.py` | ROS 话题路径下的 CAN 三轴回零 | 可保留，但当前直接播放器自行完成回零 |
| `check_rs04_usbcan_bus.py` | CAN 只读健康检查 | 真实运行前使用 |
| `query_rs485_status.py` | RS485 只读位置查询 | 真实运行前使用 |
| `rs04_usbcan_serial_driver.py` | ROS 话题到 USB-CAN 的适配器 | 不要与直接播放器并行 |
| `rs485_modbus_driver.py` | ROS 话题到 CL2C Modbus 的适配器 | 未来多轴系统可用，需确保地址唯一 |
| `upper_arm1_can_trajectory_executor.py` | FollowJointTrajectory 到稳定 CAN CSP 的 action server | 后续可作为 ROS 化执行路径 |
| `tune_upper_arm1_feed_csp_gains.py` | CSP 参数调试 | 仅空载/安全条件下使用 |

## 9. 当前问题、技术债和不能忽略的事实

1. **实物范围小于仿真范围。** Gazebo 具有完整横移+三臂模型；真实已验证台架只有上机械臂 1+Z。不要将仿真 YAML 的全部轴直接下发到当前硬件。
2. **横移轴地址未定。** `base_linear_joint` 暂与 Z 共用 slave ID 1，必须在真实横移装好后分配唯一地址、实测比例和方向。
3. **其它两套机械臂的硬件映射为空。** `hardware_interface.yaml` 中下机械臂/上机械臂 2 的 CAN ID 大多为 `null`，下机械臂 Z 地址也为 `null`。
4. **Z 轨迹位移目前很小。** 当前两工位 YAML 上机械臂 1 的 Z 端点约在 `0.0001–0.0009 m`。这是当前几何和料盒高度计算的结果，不代表最终兔舍需要的升降行程。扩展前必须以实际投料口、料盒上沿和 ORG 零点重新标定。
5. **当前 Z 端点执行是阶段级，不是 100 Hz 连续插补。** Z 轴每段先到终点并确认，随后 CAN 播放该段；对当前毫米级位移可接受，但若未来 Z 需要明显同步运动，应实现带时间戳的 RS485 轨迹执行或在驱动器内使用安全的连续插补方式。
6. **直接播放器的最新 RS485 单寄存器 PR 修复还缺一次真实验证。** 不应跳过这一事实。
7. **文档存在历史命令。** `saved_trajectory_execution.md` 有早期硬件链路说明，最新单臂安全流程以本文件和 `play_upper_arm1_smooth_hardware.py` 实现为准。
8. **Xacro 修改注意事项。** 曾出现 `gazebo_ros2_control` 将 `robot_description` 传给 RCL 参数解析器时被 Xacro 注释内容影响的问题。修改这些文件时避免在 XML 注释里写容易被参数解析误判的 `: ` 格式，生成 URDF 后应做一次 Gazebo 启动验证。

## 10. 面向“18 个兔笼 × 左右两侧”的推荐规划

不要复制 36 套 Xacro、36 套手写目标和 36 套轨迹。正确方向是“一个可复用笼位模型 + 一份布局数据 + 通用工位规划/执行器”。

### 10.1 建议新增配置

建议新增类似 `config/rabbitry_layout.yaml`：

```yaml
world_frame: world
rows: 18
sides: [left, right]
row_pitch_x_m: <实测相邻兔笼中心距>
first_row_x_m: <实测第一笼中心>
side_y_m:
  left: <实测左侧料盒中心>
  right: <实测右侧料盒中心>
feed_layers:
  upper: <料盒上沿或目标 z>
  lower: <料盒上沿或目标 z>
outlet_clearance_m: 0.05
station_map:
  - row: 1
    side: left
    base_x_m: <横移位置>
    arm_assignment: {...}
```

还应有单独的硬件映射配置，明确每个真实电机的 CAN ID、Modbus 地址、正方向、零点偏置、软/硬限位；不要将布局参数和通信参数混在一起。

### 10.2 软件结构建议

```text
layout YAML / 视觉检测结果
        -> 工位生成器：row × side × layer
        -> 工位调度器：横移、避碰、投料顺序、失败重试策略
        -> 轨迹规划器：单工位或分批 MoveIt 规划
        -> 轨迹验证器：碰撞、关节限制、投料高度、可达性
        -> 执行器：回零门禁、分总线同步、反馈、暂停/急停恢复
        -> 记录：每个笼位的完成/失败、时间、位置、故障码
```

推荐按以下阶段开发：

1. **几何标定**：实测 18 个笼位的中心距、左右偏置、料盒高度、横移零点和极限；先确认“完全等间距”是否成立。
2. **数据化场景**：Xacro 宏实例化笼位，Gazebo 先加载 18 个重复实例；视觉可保留详细 STL，碰撞使用低面数简化 STL。
3. **通用目标生成**：由 `row/side/layer` 自动产生目标 frame，不再手写 `left_upper_box_01_target` 等固定名字。
4. **单工位验证**：每一种侧别、层别、最远端和最近端笼位都单独规划、碰撞检查、仿真和低速实测。
5. **分批执行**：按横移位置把可同时服务的笼位分组成 station。每个 station 固定采用 `回零确认 -> 横移 -> Z 抬升 -> 投料 -> 撤回 -> 状态记录`。
6. **全兔舍任务执行**：36 个任务使用状态机，而不是一个巨大且不可恢复的 YAML；任何单笼失败可停机、跳过、重试或人工确认后继续。
7. **视觉接口**：现有 `virtual_feed_target_camera.py`、`feed_target_camera_interface.md` 可作为接口原型。真实视觉必须输出 frame、时间戳、置信度、坐标系和检测有效性，不能只输出裸 xyz。

### 10.3 需要先向客户确认的参数

- 18 个兔笼是单列 18 个，还是上下/前后多层组合？
- 左右两侧是否由同一机器人跨越服务，还是每侧独立通道/独立任务？
- 相邻笼位中心距是否恒定？如果不恒定，需要数组而非单一 `pitch_x`。
- 每个笼位有几个料盒、料盒口的实际三维坐标和允许投料高度是多少？
- 横移轴总行程、原点、正方向、两端硬限位、唯一 Modbus 地址是什么？
- 三套机械臂是否都会在同一横移平台上同时工作？允许哪些机械臂并行？
- 投料动作除了“到位”是否需要末端阀门、螺杆、电机或料量控制？其 I/O 和反馈接口是什么？
- 任务失败后需要什么策略：立即急停、跳过单笼、重试几次、报警并等待人工？

## 11. 建议下一步

近期优先级建议如下：

1. 在空载、急停可用条件下，对修改后的 Z 单寄存器 PR 轨迹执行做一次真实低速验证，并记录到位误差与抱闸行为。
2. 完成真实横移模组接线、唯一 RS485 地址、方向、比例、原点和极限验证；在此之前不要执行真实第二工位。
3. 用实测数据重新确认投料口相对料盒上沿的 50 mm 高度，解决当前 Z 位移仅毫米级是否符合物理需求的问题。
4. 新建 `rabbitry_layout.yaml` 和通用笼位目标生成器，先从 18 个单侧笼位做 Gazebo 回归，再扩展到左右 36 个。
5. 把“规划成功、碰撞自由、回零确认、驱动器在线、任务状态记录”做成显式状态机和日志，而不是依赖人工观察终端输出。

## 12. 交接时必须传达的一句话

当前项目已经具备“完整三臂两工位 Gazebo/MoveIt 轨迹”和“单上臂+单 Z 实物台架的安全回零/CSP 执行基础”，但尚未具备“36 个真实笼位、完整横移和三套真实机械臂的生产级执行系统”。下一阶段应以实测兔舍布局和唯一硬件映射为数据源，开发可恢复的参数化工位调度系统，而不是复制现有两工位脚本。
