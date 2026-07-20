# 上机械臂 1 + Z 轴：在线单工位 Gazebo 流程

这份说明对应主工作区 `~/feed_robot_ws`。它只用于 Gazebo
联调，绝不会打开 CAN、RS485 或向真实电机发送命令。

## 已实现的范围

- 使用 `upper_arm_1` MoveIt 规划组：`upper_arm_1_z_joint`、关节 1、关节 2、末端关节。
- 接收运行时 `PoseStamped` 目标；初期用虚拟目标发布器代替视觉系统。
- 校验坐标系、时间新鲜度、工作空间、与标称工位的最大偏差、姿态有效性和关节限位。
- 顺序执行：读 Gazebo 关节状态 -> 规划/抬升 Z -> 锁定 Z 后平面接近 -> 到位校验 ->
  2 秒投料停留 -> 锁定 Z 撤回 -> 降低 Z -> 发布结果。
- 每个阶段均由 MoveIt 生成一整段 `JointTrajectory`，并以标准
  `FollowJointTrajectory` Action 一次性提交给 Gazebo 控制器；没有 ROS 回调逐点发送。
- Gazebo 控制器允许四轴部分关节目标，因此未动其余机械臂的原有 13 轴 YAML 仿真流程。

## 运行

```bash
source /opt/ros/humble/setup.bash
cd ~/feed_robot_ws
source install/setup.bash

ros2 launch feed_robot_scara_description single_station_online.launch.py
```

默认在 Gazebo 和 RViz 启动约 15 秒后发布虚拟目标。结果是保留型话题，可在动作结束后读取：

```bash
ros2 topic echo /feed_robot/single_station/result \
  --qos-durability transient_local --once
```

预期结果的 `success` 为 `true`、`stage` 为 `DONE`。

每次任务还会写入唯一 JSON 文件到 `output/single_station_results/`。记录包括输入目标、开始/结束
关节状态、阶段轨迹 SHA-256 指纹、规划/执行耗时、最终状态、错误码和取消标志，历史文件不会覆盖。

## 配置和接口

- 配置：[single_station_test.yaml](../config/single_station_test.yaml)
- 任务管理器：`scripts/station_task_manager.py`
- MoveIt 请求与轨迹校验：`scripts/station_planner.py`
- 目标校验：`scripts/target_validator.py`
- 虚拟视觉目标：`scripts/virtual_single_station_target.py`

默认目标是 `left_upper_box_02`，目标点为 `(0.350, 1.026, 1.39995) m`，投料点在其
上方 `0.050 m`。真正接入视觉前，视觉节点应向
`/feed_robot/single_station/target` 发布 `geometry_msgs/PoseStamped`，坐标系必须为 `world`，并向
`/feed_robot/single_station/target_valid` 发布 `std_msgs/Bool(data=true)`。无效标志、过期时间戳、空或
非 `world` 坐标系、超出工作空间、偏离标称工位或无效四元数都会在控制器动作前拒绝。

首次目标可自动执行；后续任务发布新目标后，调用：

```bash
ros2 service call /feed_robot/single_station/start std_srvs/srv/Trigger '{}'
```

取消当前任务：

```bash
ros2 topic pub --once /feed_robot/single_station/cancel std_msgs/msg/Bool '{data: true}'
```

取消会停止当前 Action、保持取消时的实际位置、发布 `CANCELED` 结果且不进入投料；随后可提交新的
有效目标并再次调用 `start` 服务。

## 安全边界与后续硬件接入

`single_station_test.yaml` 中的 `execute_on_hardware` 固定为 `false`，任务管理器会明确拒绝
任何设为 `true` 的配置。当前版本没有打开串口、USB-CAN 或调用既有硬件播放器。

后续接入真实硬件时，应保留当前管理器、目标校验和完整轨迹语义，并实现单独的复合执行后端：
Z 轴走 RS485，三个旋转关节走 USB-CAN，二者都以同一整段轨迹的固定频率执行。不要将真实
硬件接入改成 ROS 回调里的逐点命令发送。

## 自动测试

```bash
source /opt/ros/humble/setup.bash
cd ~/feed_robot_ws
colcon test --packages-select feed_robot_scara_description \
  --ctest-args -R 'hardware_trajectory_timing|single_station_'
```

## 本次验证

在 Gazebo 中完成过一次完整运行：四段 Action（抬升、接近、撤回、降低）均由控制器成功到达；
最终结果为 `success=true`、`stage=DONE`，总时长约 `34.84 s`。Gazebo 与 MoveIt 的根坐标已
统一为 `world`，以消除固定碰撞模型的 TF 不一致告警。
