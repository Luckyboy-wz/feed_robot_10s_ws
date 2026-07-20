# 上机械臂 1＋Z 轴真实执行后端

## 范围与验收边界

本后端只控制上机械臂 1：CAN ID 1、2、3 和 `upper_arm_1_z_joint` 的 RS485 驱动。它不控制横移轴、第二上机械臂、下机械臂或完整两工位保存轨迹。

后端已经具备 Mock、计划、状态门禁、软件限位、显式回零和任务执行链路；这不构成真实设备验收。Gazebo、RViz、Mock、plan-only 或单元测试成功都不能证明接线、方向、急停、抱闸、限位、零位和碰撞间隙已在现场通过。真实运行前必须由操作员人工确认停放关节和回零路线安全。

## 责任边界

```text
runtime target -> station_task_manager -> MoveIt plan -> hardware Action bridge
                                                        |-- CAN ID 1/2/3 CSP
                                                        `-- Z RS485 PR
```

- `station_task_manager.py` 不打开 CAN 或 RS485。
- `upper_arm1_hardware_bridge.py` 是当前受支持流程中唯一可打开这两个端口的节点。
- MoveIt 负责当前目标的碰撞检查和规划；桥接节点只接受 Z-only 或三个平面关节的 Action，并再次检查首点、反馈、故障和软件限位。
- Z 轴使用阶段级绝对 PR 终点；平面三个关节按 100 Hz CSP 参考流执行。

## 模式和门禁

| 模式 | 启动条件 | 端口/运动行为 |
| --- | --- | --- |
| 无 I/O | 默认启动 | 不开端口，不能运动。 |
| Mock | `mock:=true` | 仅内存设备；不能代表实机。 |
| 真实只读 | `real_io:=true` + plan-only YAML | 打开端口读取反馈/故障；不能回零或运动。 |
| 真实执行 | 执行 YAML + `real_io:=true real_motion:=true operator_confirmed:=true parked_joints_confirmed:=true` | 启动仍不运动；还必须完成显式回零、运动门和一次任务确认。 |

默认 `config/single_station_hardware.yaml` 保持 `plan_only: true`、`execute_on_hardware: false`。真实执行只能使用 `config/single_station_hardware_execute.yaml`。

桥接节点每个新进程都把会话回零状态清为未回零；驱动器遗留的 home bit 不能授权新的任务。`hardware_ready` 只有在 CAN/RS485 在线、反馈新鲜、CAN 故障状态已知且无故障、四轴在本次桥接会话中完成回零，且操作员已确认未测量轴确实停在 YAML 声明的停放姿态后才为真。

## 推荐真实流程

### 1. 无 I/O 或 Mock 先行

```bash
source /opt/ros/humble/setup.bash
source ~/feed_robot_ws/install/setup.bash
cd ~/feed_robot_ws

# 不开端口。
ros2 launch feed_robot_scara_description single_station_hardware.launch.py

# 可选：仅验证 ROS 流程，不访问真实设备。
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml mock:=true
```

### 2. 上电后的真实只读检查

确认物理急停、空载空间、线缆、安装件、CAN ID、RS485 slave ID 和驱动器报警状态后：

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml real_io:=true
```

```bash
ros2 service call /feed_robot/upper_arm1/health_check std_srvs/srv/Trigger "{}"
```

必须确认状态中 CAN 与 RS485 都 `online`、关节状态新鲜、CAN `driver_fault_status_known` 为真且两个驱动无 fault。读到异常时停止，不要改用其他程序“试一试”。

如果 RS04 固件不支持参数故障码读取，但机械臂已由操作员确认可安全失去保持扭矩，可显式启用**停止预检**。它会向每个 CAN 驱动发送一次 type-4 停止帧（全零，不清故障、不写位置），读取 type-2 故障反馈；启动本身不发送该帧。

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml real_io:=true \
  safe_stop_preflight:=true

ros2 service call /feed_robot/upper_arm1/safe_stop_preflight \
  std_srvs/srv/Trigger "{}"
```

只有服务返回成功、`driver_fault_status_known: true` 且 `driver_fault_status_source: "type2_stop_feedback"` 时，才将其作为 CAN 无故障预检结论。

### 3. 人工确认停放姿态后启动执行模式

在 `/home` 前，操作员必须确认三个 CAN 关节处于已验证的机械安全区域，向主机定义 home 的路径不会碰撞或绕线，Z 轴向 configured ORG 方向可安全搜索。软件只检查反馈/限位，不能判断手、工具、线缆或现场障碍物。

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  real_io:=true real_motion:=true operator_confirmed:=true \
  parked_joints_confirmed:=true
```

此命令只打开端口和启动节点，不发送使能、回零或轨迹。

### 4. 显式回零、一次确认、执行

```bash
# 实际动作：Z ORG 回零/确认，然后三个 CAN 关节回主机定义 home/确认。
ros2 service call /feed_robot/upper_arm1/home std_srvs/srv/Trigger "{}"

# home 成功且 hardware_status 显示 ready 后才可打开软件运动门。
ros2 service call /feed_robot/upper_arm1/set_motion_enabled std_srvs/srv/SetBool "{data: true}"

# 以当前标称工位为例：发布 target -> 进行一次确认 -> start。
ros2 run feed_robot_scara_description submit_single_station_target.py \
  --config config/single_station_hardware_execute.yaml \
  --use-nominal --confirm-and-start
```

一次确认有短时有效期，且被 `start` 消耗；新目标会使旧确认失效。请只通过任务管理器和上述 helper 发起任务，不要向桥接 Action 手工发送轨迹。

## 回零、参数与停止行为

- Z 回零使用已配置的 ORG 输入和正方向搜索，成功后确认软件零位。
- CAN 的 home 是根据新鲜位置反馈选取**不越过软件限位的最近允许路径**到主机定义姿态；它不是三个 CAN 关节的物理限位/原点开关回零。
- CAN 方向及范围与现有 URDF 对齐：ID1 从 home 允许逆时针方向 180°、ID2 允许顺时针方向 180°、ID3 只允许 home 两侧各 90°；任何新接线、减速比或装配变化都必须重新做小角度人工确认。
- Z PR 运行配置显式使用首轮保守参数：`30 rpm`、`1000/1000 ms per 1000 rpm`。不要在未做空载小行程验证前提高它们。
- `/feed_robot/upper_arm1/stop` 请求取消、停止 Z PR 并释放本进程的 Z force ownership；默认 CAN 保留最后 CSP 参考而非自动 Type-4 失能。软件 stop 和 `0x000F` 不是物理急停或独立机械抱闸。

发生意外运动、干涉、失控声音、通信错误或状态异常时，先使用物理急停，再排查；不要通过重复启动、重复回零或直接写寄存器恢复。

## 旧直连程序

以下程序不再是该后端的真实执行入口：

- `play_upper_arm1_smooth_hardware.py`
- `upper_arm1_can_trajectory_executor.py`
- `rs04_usbcan_serial_driver.py`
- `rs485_modbus_driver.py`
- 直接 CAN/RS485 回零或轨迹程序

它们不得与桥接节点并行运行。桥接节点占用端口时，也不要运行直接状态查询工具；使用 `/feed_robot/upper_arm1/health_check` 和 `/feed_robot/upper_arm1/hardware_status`。旧工具只可在桥接节点完全退出、专门诊断且另行评估风险时使用。
