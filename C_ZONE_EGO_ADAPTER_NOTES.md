# 国赛 C 区 EGO-Planner 适配记录

本文记录这次把 `ego_ws_liuxin` 改造成“EGO 规划 + 校赛式 MAVROS setpoint 控制接口”的过程，方便后续复盘。

## 更新记录

- 2026-07-17 15:10:31 CST：补充终点重定时最终结果日志；区分按静止边界估算的候选时长与经过优化、动力学检查后的最终 B 样条时长，并标记是否触发 feasibility 时间重分配。
- 2026-07-17 14:38:07 CST：修复终点短 B 样条过慢。剩余轨迹不超过 `1.0m` 且终点速度为零时，按速度/加速度下限重新计算时间间隔；默认使用 `1.5` 倍安全时间，并保留原动力学可行性检查。
- 2026-07-15 22:04:58 CST：FAST-LIO `/Odometry` 补全世界坐标速度并增加异常/跳变拒绝；新增只读跟踪诊断节点和对应录包话题，不触发悬停，也不把速度送入 PX4。
- 2026-07-15 21:42:15 CST：新增 `run_c_zone_mission.sh`，启动 C 区任务时用 `tee` 将完整终端输出按时间戳保存到 `flight_logs/`，同时保留实时终端显示和 launch 参数透传。
- 2026-07-15 16:32:47 CST：统一 C 区高度语义为本地绝对高度。mission 起飞、EGO 目标、规划高度带和 adapter 均直接使用 `z` 值；默认巡航 `z=1.35m`，不再叠加初始高度。MAVROS/EGO 初始 `|z|` 任一超过 `0.15m` 时拒绝启动。
- 2026-07-15 16:20:41 CST：补齐接管校验：稳定计时期间持续检查 MAVROS/EGO odom 新鲜度；两套高度分别接近按初始偏差换算的目标；启动和接管同时检查规划高度带上下余量。
- 2026-07-15 16:12:41 CST：收紧 EGO 接管条件。起飞高度误差默认 `0.05m`，MAVROS/EGO 高度均需高于规划下限 `0.10m`，且垂直速度不超过 `0.15m/s` 并连续稳定 `0.5s`，避免在高度下限附近接管。
- 2026-07-15 15:44:55 CST：C 区新增 EGO 规划高度带，默认 `1.15m <= z <= 1.50m`；路径搜索、轨迹优化、安全检查和 adapter 使用相同边界，禁止从模型树下方或上方绕行。已通过 XML、launch 参数展开和 Release 编译验证；暂未启用树干柱状补全。
- 2026-07-14：根据两次 C 区实飞日志修复终点无法触发降落的问题。C 区 `traj_server` 现在可持续发布精确终点；任务总控先让 adapter 稳定接管悬停，再发送 EGO 目标；adapter 异常断流时继续向最后有效命令收敛，不再冻结滞后的输出位置。
- 2026-07-07 17:13:00 CST：新增 C 区一键任务总控 `c_zone_mission_manager.py` 和启动入口 `c_zone_forest_mission.launch`，流程覆盖地面起飞、EGO 穿森林、到点后 AUTO.LAND。

## 背景判断

- 校赛可飞代码的控制风格是直接发布 `/mavros/setpoint_raw/local`，由 PX4 位置控制器执行。
- `ego_ws_liuxin` 原链路是 `ego_planner -> traj_server -> /position_cmd -> px4ctrl -> /mavros/setpoint_raw/attitude`。
- `px4ctrl` 会直接输出姿态和推力，对质量、推力模型、RC 开关和高频里程计要求更高；当前工程里 `/Odom_high_freq` 只在 `px4ctrl` remap 和 RViz 配置中出现，硬件启动链路没有明确提供它。
- 因此第一版 C 区不使用 `px4ctrl`，只复用 EGO 的点云重规划能力，再把 `/position_cmd` 转成校赛风格的 `/mavros/setpoint_raw/local`。

## 本次改动

1. 新增 `ego_bringup/scripts/position_cmd_to_mavros_local.py`。
   - 订阅 `/position_cmd`。
   - 订阅 `/mavros/local_position/odom` 作为当前位姿和初始 hold 来源。
   - 发布 `/mavros/setpoint_raw/local`。
   - 默认 `enabled=false`，不抢控制权；需要 C 区接管时设置 `/position_cmd_adapter/enabled=true`。
   - `/position_cmd` 异常超时后，继续平滑收敛到最后一条有效命令的位置并持续 hold，避免冻结在限速输出的滞后位置，也避免 OFFBOARD 流断。
   - 内置速度/加速度限幅；C 区与 EGO 规划器共用 `1.15～1.50m` 高度边界。
   - 首个 EGO 指令与 MAVROS odom 偏差过大时拒绝执行并保持悬停，用于防止坐标原点/朝向不一致。

2. 调整 `ego_planner` 手动目标高度。
   - 原代码收到 `/move_base_simple/goal` 后把目标 z 固定写死为 `0.5`。
   - 新增参数 `fsm/manual_target_z`，默认仍为 `0.5`，C 区 launch 传 `cruise_z`。

3. 扩展 `advanced_param_exp.xml` 的可配置参数。
   - 新增 `local_update_range_z`，默认 `1.2`，保持原行为。
   - 新增 `obstacles_inflation`，默认 `0.6`，保持原行为。
   - 新增 `manual_target_z`，默认 `0.5`。
   - 新增可选 `use_flight_z_limits/flight_z_min/flight_z_max`；原版默认关闭，C 区默认启用。

4. 新增 `ego_bringup/launch/c_zone_forest_planner.launch`。
   - 只启动 EGO planner、traj_server 和 adapter。
   - 不启动硬件链路，不启动 `px4ctrl`。
   - 默认 `flight_type=1`，由 `c_zone_goal_publisher` 把 launch 中配置好的目标点发布到 `/move_base_simple/goal`。
   - 默认 C 区巡航高度 `cruise_z=1.35`，地图 z 范围和局部更新 z 范围为 `2.2`。
   - 默认规划和执行高度带为 `1.15～1.50m`，高度带外在 EGO 碰撞查询中视为不可通行。

5. 新增 `ego_bringup/scripts/c_zone_goal_publisher.py`。
   - 默认 `goal_mode=relative`，目标点写在 launch 参数 `goal_dx`、`goal_dy`、`goal_dyaw_deg` 中。
   - `goal_dx/goal_dy` 按 `/position_cmd_adapter/enabled=true` 后首次新鲜 `/Odometry` 的位置和 yaw 转成 EGO world 坐标。
   - 保留 `goal_mode=absolute`，此时直接使用 `goal_x`、`goal_y`、`goal_yaw`。
   - 默认 `auto_send_goal=true`，但会等待 `/position_cmd_adapter/enabled=true` 和 `/Odometry` 正常后再发布目标。
   - 目标点只负责 x/y/yaw，C 区飞行高度统一由 `cruise_z` 控制。

6. 新增 `ego_bringup/scripts/c_zone_mission_manager.py`。
   - C 区完整一键流程：等待定位/点云、起飞、发 EGO 目标、启用 adapter、到点、关闭 adapter、切 AUTO.LAND。
   - 起飞阶段由 mission_manager 发布 `/mavros/setpoint_raw/local`。
   - 穿森林阶段由 `position_cmd_adapter` 发布 `/mavros/setpoint_raw/local`。
   - 降落阶段关闭 adapter，mission_manager 在 AUTO.LAND 生效前持续补发悬停 setpoint，AUTO.LAND 生效后交给 PX4。
   - 发布状态与结果：`/c_zone_mission_manager/state`、`/c_zone_mission_manager/done`、`/c_zone_mission_manager/failed`。

7. 新增 `ego_bringup/launch/c_zone_forest_mission.launch`。
   - 一键实飞入口，只依赖当前工程，不启动校赛代码。
   - 内部复用 `c_zone_forest_planner.launch`，但关闭 `c_zone_goal_publisher`，由 mission_manager 独占目标发布和控制权切换。
   - 默认仍使用 relative 坐标：`goal_dx` 表示起飞前机头前方距离。

8. 修复实飞终点收敛和降落触发链路。
   - 原 `traj_server.cpp` 在轨迹结束分支中算出最终位置后、发布前直接 `return`，导致 `/position_cmd` 停止。
   - 新增 `traj_server/publish_terminal_hold`，默认只在 C 区 launch 中设为 `true`；轨迹结束后持续发布 B 样条最终位置、零速度和零加速度。
   - 一键任务新增 `ADAPTER_HOLD`：起飞完成后先启用 adapter 并确认其稳定悬停，再发布 EGO 目标，消除原来约 `0.8s` 的轨迹抢跑。
   - mission_manager 仍以真实 `/Odometry` 水平误差和 MAVROS 高度误差判定到点，连续满足 `goal_settle` 后才切换 `AUTO.LAND`。

## 推荐调试顺序

1. 启动硬件定位链路：
   ```bash
   cd /home/cwkj/ego_ws_liuxin
   ./start_hardware_bringup.sh
   ```
   rostopic echo /Odometry/pose/pose/position是看位置的。
2. 新终端启动 C 区规划链路：
   ```bash
   source /home/cwkj/ego_ws_liuxin/devel/setup.bash
   roslaunch ego_bringup c_zone_forest_planner.launch goal_mode:=relative goal_dx:=4.0 goal_dy:=0.0 cruise_z:=1.35
   ```

   `goal_dx/goal_dy` 是相对 C 区接管点的坐标，公式与校赛 `mission_manager` 一致：`goal_dx` 表示接管时机头前方距离，`goal_dy` 表示接管时左右方向偏移。比赛前应先用小距离目标验证方向，再把目标设到森林出口/得分线后方。

3. 起飞前检查：
   ```bash
   rostopic hz /Odometry
   rostopic hz /cloud_registered
   rostopic hz /mavros/local_position/odom
   ```

4. 起飞并稳定悬停后，再启用 adapter：
   ```bash
   rosparam set /position_cmd_adapter/enabled true
   ```

5. 目标点发布方式。
   - 默认 `auto_send_goal=true`：第 4 步启用 adapter 后，`c_zone_goal_publisher` 会自动发布 launch 中配置的目标。
   - 若要禁止自动发目标，启动时加 `auto_send_goal:=false`。
   - 发布后的解析结果可检查 `/c_zone_goal_publisher/last_goal_x`、`/c_zone_goal_publisher/last_goal_y`、`/c_zone_goal_publisher/origin_yaw`。
   - 若后续要重新发送同一个配置目标：
     ```bash
     rosparam set /c_zone_goal_publisher/send_goal true
     ```
   - 若要重新锁定相对坐标原点：
     ```bash
     rosparam set /c_zone_goal_publisher/reset_origin true
     ```

6. 观察输出：
   ```bash
   rostopic hz /position_cmd
   rostopic hz /mavros/setpoint_raw/local
   rostopic echo /position_cmd_adapter/holding
   rostopic echo /position_cmd_adapter/fault
   ```

## 一键 C 区实飞入口

硬件链路仍需先启动：

```bash
这是原始版本：
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=legacy

这是加入外部速度融合的版本：
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=odometry_pose_velocity px4_output_enabled:=true body_to_base_verified:=true body_to_base_qx:=0 body_to_base_qy:=0 body_to_base_qz:=0 body_to_base_qw:=1
```
然后如有需要请录包：
cd /home/cwkj/ego_ws_liuxin
./record_c_zone_bag.sh

最后新终端启动一键任务：

```bash
cd /home/cwkj/ego_ws_liuxin
./run_c_zone_mission.sh
```
简单测试：
./run_c_zone_mission.sh goal_dx:=0.5 max_vel:=0.15 max_acc:=0.15

##回放查看

  回放时不要连接、解锁无人机，也不要启动一键 mission。
  roscore
  另一个终端：
source /home/cwkj/ego_ws_liuxin/devel/setup.bash
rosparam set /use_sim_time true
rosbag play /home/cwkj/ego_ws_liuxin/rosbags/c_zone_时间.bag --clock --pause

### 再开个终端：连接坐标系
source /home/cwkj/ego_ws_liuxin/devel/setup.bash && { rosrun tf2_ros static_transform_publisher 0 0 0 0 0 0 1 camera_init world __name:=tf_camera_world & rosrun tf2_ros static_transform_publisher 0 0
0 0 0 0 1 camera_init map __name:=tf_world_map & rosrun tf2_ros static_transform_publisher 0 0 0 0 0 0 1 camera_init odom __name:=tf_world_odom & rviz; }


  RViz 的 Fixed Frame 设置为：  camera_init
  添加这些显示：
  - PointCloud2 → /cloud_registered：雷达原始环境。
  - PointCloud2 → /drone_0_ego_planner_node/grid_map/occupancy_inflate：EGO实际认为不能进入的区域。
  - Marker → /drone_0_ego_planner_node/optimal_list：EGO当前规划路线。
  - Marker → /drone_0_ego_planner_node/goal_point：目标点。


关键参数：

- `goal_dx/goal_dy`：相对起飞前 EGO odom 位姿的目标偏移，`goal_dx` 为起飞时机头前方。
- `cruise_z`：本地坐标系的绝对起飞和 EGO 目标高度，C 区默认 `1.35m`；起飞前两套 odom 的 z 必须接近 `0`。
- `max_vel/max_acc`：规划和 adapter 的速度、加速度上限；当前独立 C 区一键任务默认分别为 `0.5m/s`、`0.3m/s^2`，完整赛道默认分别为 `0.2m/s`、`0.2m/s^2`。
- `obstacles_inflation`：障碍物膨胀半径，当前默认 `0.3m`；增大更保守，但过大会让树间通道不可通行。
- `planning_horizon`：EGO 向前规划距离，默认 `5.0m`；需结合雷达有效距离和森林长度调整。
- `goal_tolerance`：到目标点的水平距离容差，当前默认 `0.15m`；终点命令会持续发布，实机有时间继续收敛。
- `goal_z_tolerance/goal_settle`：到点高度容差和持续确认时间，当前默认 `0.15m/1.0s`。
- `adapter_handover_time/adapter_handover_timeout`：adapter 发目标前的稳定悬停时间和接管超时，默认 `0.5s/2.0s`。
- `publish_terminal_hold`：默认 `true`，让 C 区 traj_server 在轨迹结束后持续发布精确终点；自动降落测试不要关闭。
- `takeoff_delay/takeoff_timeout`：OFFBOARD setpoint 预发送时间和起飞超时，默认 `5s/20s`。
- `altitude_tol/handover_z_margin/takeoff_settle_time`：接管高度误差、相对规划下限余量和连续稳定时间，默认 `0.05m/0.10m/0.5s`。
- `initial_z_abs_limit`：绝对高度模式允许的起飞前 MAVROS/EGO 高度绝对值上限，默认 `0.15m`。
- `land_after_goal`：默认 `true`，到点后切 `AUTO.LAND`；若设为 `false`，到点后悬停等待接管。
- `require_frame_consistency`：默认 `true`，起飞前检查 `/Odometry` 与 `/mavros/local_position/odom` 的位置/yaw 是否基本一致。
- `frame_error_limit/frame_yaw_error_limit_deg`：两套里程计初始位置/yaw 误差上限，当前默认 `1.0m/8deg`；触发失败时应先修正坐标链路，不建议直接关闭检查。
- `flight_z_min/max_z`：EGO 与 adapter 共用的规划/执行高度带，当前为 `1.15～1.50m`；`map_size_z/local_update_range_z` 仍为地图和点云范围，不等同于飞行高度限制。

观察状态：

```bash
rostopic echo /c_zone_mission_manager/state
rostopic echo /c_zone_mission_manager/done
rostopic echo /c_zone_mission_manager/failed
rostopic echo /position_cmd_adapter/fault
```

## 关键风险

- `position_cmd_adapter` 不是简单 remap，它必须持续补发 hold setpoint。C 区已通过 `publish_terminal_hold=true` 修复正常轨迹结束后的终点断流；adapter 的超时收敛只作为异常兜底。
- C 区树高约 2m。当前一键任务的 EGO 和 adapter 均限制在 `1.15～1.50m`，但实飞仍要确认 `/mavros/local_position/odom` 起飞前 z 约为 0。
- 若 adapter 报 initial error 过大，说明 EGO `world` 和 MAVROS local 坐标可能没有对齐，不能强行飞。
- 一键 mission 起飞前也会检查 `/Odometry` 和 `/mavros/local_position/odom`，若 `frame_error_limit` 或 `frame_yaw_error_limit_deg` 超限会进入 `FAILED`，不应关闭防护强飞。
- 起飞/降落会自动请求 `OFFBOARD`、`arm`、`AUTO.LAND`，实飞前必须确认遥控器可随时切回手动/定点模式接管。
- 调森林参数时优先慢速。当前独立 C 区一键任务默认已是 `max_vel=0.5`、`max_acc=0.3`；更换障碍布局或定位链路后，应先通过启动参数降速验证，再恢复该速度。

## 2026-07-15：补全 EGO 速度和只读跟踪诊断

- FAST-LIO 现在把 `state_point.vel` 写入 `/Odometry.twist.twist.linear`，坐标语义与 `/Odometry.pose` 一致，供 EGO 使用。
- 此改动没有把外部速度送入 PX4；PX4 速度融合仍需结合 ULog 单独确认，不能把本次改动当作 PX4 EKF 修复。
- 一键任务默认启动 `c_zone_tracking_monitor`，输出 `/c_zone_tracking_monitor/diagnostics`。记录规划位置误差、沿轨迹超前/滞后、横向误差、膨胀障碍距离和 setpoint 跟踪误差。
- 诊断节点只读取并记录数据，不发布控制指令，不会自动悬停。`phase/along` 为正表示实际位置沿轨迹超前。
- `record_c_zone_bag.sh` 已增加定位输入、MAVROS 速度/IMU、诊断、路径和跟踪诊断话题；不存在的可选话题不会阻止录包。

实飞前先做地面速度检查：

```bash
rostopic echo /Odometry/twist/twist/linear
rostopic echo /c_zone_tracking_monitor/diagnostics
```

雷达静止时速度应接近零；手持沿 world 各轴移动时，速度方向和数量级应与 RViz 轨迹一致。未完成这项检查前，不应直接依赖新速度进行实飞。

## 2026-07-16：速度有效性与 PX4 ODOMETRY 分阶段接入

- FAST-LIO 速度无效时继续发布位姿，但同一帧 `/Odometry.twist.linear` 写 `NaN`，不再伪装成零速。位姿、速度、协方差和时间戳由一条消息原子传递；`/Odometry_velocity_valid` 仅用于诊断，不参与 EGO 或定位桥控制判断。
- C 区 EGO 初次规划和紧急恢复要求 `/Odometry` 速度有限且新鲜；紧急恢复还要求速度低于 `0.1m/s` 连续 `0.5s`。
- 任务总控会在起飞接管前检查速度，并在 `ADAPTER_HOLD`、`SEND_GOAL`、`EGO_FLIGHT` 三个状态持续监控。任一状态连续失效 `0.5s` 后进入 `SENSOR_FAULT_HOLD`；即使 EGO 目标已经发布但总控仍在 `SEND_GOAL` 预等待，也不会漏掉故障。
- adapter 只用新鲜、有限、四元数有效且高度在允许范围内的 MAVROS odom 捕获实际悬停点。捕获失败时保持最后一个已验证 setpoint 并上报 fault，不主动恢复旧轨迹。
- 新桥位于 `ring_gate_controller/fast_lio_mavros_bridge.py`。默认硬件启动仍为 `px4_input_mode:=legacy`，不会改变 S2 原定位链路或 PX4 参数。
- 新桥模式：`vision_pose`、`odometry_pose_only`、`odometry_pose_velocity`。只有额外设置 `px4_output_enabled:=true` 才向 MAVROS 发布；否则只输出候选话题供检查。
- ODOMETRY 输出固定为 `frame_id=odom`、`child_frame_id=base_link`；FAST-LIO 世界 ENU 速度按显式 `body -> base_link` 外参旋转为机体速度，速度方差下限为 `0.01 (m/s)^2`。速度无效时位姿继续发送，速度为 `NaN`。
- 现有 bag 中没有 `body -> base_link` TF，不能证明两者轴向一致。实际写入 `/mavros/odometry/out` 前必须填写 `body_to_base_q*` 并设置 `body_to_base_verified:=true`；未验证时新桥拒绝启用 ODOMETRY 输出。shadow 候选模式不受此限制。
- 代码不会自动修改 `EKF2_AID_MASK`、`EKF2_EV_DELAY` 或 IMU 优先级。旧桥回退命令始终是：

```bash
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=legacy
```

只观察新 ODOMETRY 候选、不输入 PX4：

```bash
./start_hardware_bringup.sh \
  px4_input_mode:=odometry_pose_velocity \
  px4_output_enabled:=false
```

检查：

```bash
rostopic hz /Odometry_velocity_valid
rostopic echo /fast_lio_mavros_bridge/status
rostopic echo /fast_lio_mavros_bridge/odometry_candidate
```

候选消息中的 `twist` 应直接对应同一时间戳 `/Odometry` 的速度。启用真实 ODOMETRY 输出前还必须验证前、左、上三个方向以及 `body -> base_link` 外参；当前不能直接设置 `body_to_base_verified:=true` 跳过该检查。

## 2026-07-17：终点短 B 样条重定时

- 原逻辑接近终点时会缩小空间点距以保证至少 7 个采样点，但仍保留固定时间间隔；本次 `0.62m` 末段因此被分配约 `14s`。
- 新逻辑仅在短路径、零终点速度时缩短时间间隔；当前参数为 `manager/terminal_retime_distance=1.0m`、`manager/terminal_time_scale=1.2`。
- `Terminal B-spline retime` 输出按静止起止边界估算的候选时间，不代表最终结果；实际重规划起点可能带速度和加速度。
- 轨迹仍经过原速度/加速度可行性检查；若时间过短会自动延长。成功后 `Terminal B-spline final` 会输出最终时长、最终时间间隔及 `feasibility_reallocated` 状态。
- 隔离回放 `c_zone_20260716_200134.bag` 已实际命中重定时分支：`0.91m` 至 `0.56m` 的四次末段重规划最终时长约为 `6.82s` 至 `5.05s`，均 `refine_success=1`，且未触发二次可行性延长。

## 2026-07-17 18:12：圆柱膨胀与任务结束取消

- C 区默认启用 `grid_map/use_cylindrical_inflation=true`：XY 截面按 `obstacles_inflation` 的真实欧氏半径筛选，Z 向厚度保持原点云/深度路径设置。默认 `0.3m`、`0.15m` 分辨率时，XY 从旧方形 25 格减为圆形 13 格，不再把对角线额外扩到约 `0.42m`。
- `/drone_0_planning/stop` 同时取消 EGO FSM 目标并停止 `traj_server` 发布旧轨迹。任务进入 `LAND`、`DONE`，或 MAVROS 模式从 `OFFBOARD` 退出时发送一次。
- 2026-07-17 19:41：`traj_server` 收到 stop 后锁定停止，忽略随后到达的残留 B 样条；只有重启本次 mission/roslaunch 才解除，避免 `/position_cmd` 被旧轨迹重新激活。
- 普通 `FAILED` 不发送 EGO 取消；若 `FAILED` 的同时实际退出了 `OFFBOARD`，仍按 OFFBOARD 退出规则取消。
- 临时回退旧膨胀形状可在任务命令后增加 `use_cylindrical_inflation:=false`。

## 2026-07-21：完整赛道 map 航点任务骨架

- 新增 `full_course_mission.launch`、`course_mission_manager.py` 和 `run_full_course_mission.sh`，用一套通用航点队列串联 A/B/C/D 和最终降落；现有 C 区一键任务未被替换。
- 全局定位新增只读 `/global_localization/accepted_transform`，只包含质量门正式接受的 `map -> camera_init` 修正。任务管理器同时核对地图 ID、PCD SHA256、输出 frame 和修正新鲜度，禁止把 raw candidate 用于飞行。
- EGO 新增 `fsm/use_goal_z`。旧 C 区默认 `false`，仍使用固定 `manual_target_z=1.35m`；完整赛道 launch 才设为 `true`，允许每个航点使用不同高度。
- 航点支持 `stop`、`pass_through`、`recognize`、`land`。需要规定航向的停靠点通过 `align_yaw: true` 在到点后由任务管理器原地转向；EGO 飞行段的 yaw 仍按轨迹切线自动生成。
- C 区地图应在无随机树时建立。比赛出现的树仅进入 EGO 实时障碍地图；`C_EXIT` 可设置 `allow_local_odom_only: true`，全局匹配短时退化时继续使用进入 C 区前已接受的固定坐标变换。出 C 区后，下一航点必须等待全局定位重新有效。
- 临时全局定位失效进入可恢复 `PAUSE_HOLD`，不会发送永久 EGO stop；FAST-LIO 速度失效或正式全局修正令当前目标单次跳变超过 `0.20m` 时进入不可自动恢复的 `SENSOR_FAULT_HOLD`；遥控器切出 OFFBOARD、进入 LAND 时才永久停止 EGO。
- 完整赛道 EGO 地图默认 `36m x 36m`，四边保留 `2m` 航点边界余量，全局高度带默认 `0.40～1.75m`；实际每段还会由动态高度走廊收窄。正式比赛前必须按规则净空、D 区门高和飞机尺寸重新确认。
- 航点模板默认 `mission_enabled: false` 且使用占位地图身份，不会误启动。完整填写并完成地面/低风险分段验证前，不能改成 `true` 直接全程实飞。

详细配置和启动步骤见工作区根目录 `FULL_COURSE_MISSION.md`。

## 2026-07-21：完整赛道任务安全审查修正

- FAST-LIO/global-localization epoch 在飞行阶段发生变化时，完整任务立即进入不可自动恢复的 `SENSOR_FAULT_HOLD`。该规则覆盖 `allow_local_odom_only` 航段，旧 `camera_init` 目标不会在新坐标原点下继续使用。
- 普通 map 航点在 `global_pose` 无效时不再回退到局部 odom 判定到达；只有显式配置的本地航段可使用局部误差。
- `TAKEOFF`、`ADAPTER_HANDOVER`、`LOAD_WAYPOINT`、`SEND_GOAL`、`FLYING`、`RUN_ACTION` 持续检查 MAVROS odom、FAST-LIO odom/速度和注册点云，持续断流进入不可自动恢复悬停。起飞阶段尚未交接给 adapter，因此断流宽限期和故障悬停均由任务管理器持续发送最后一个经过校验的 MAVROS 实际位姿；不会提前启用 adapter。
- 正式任务新增双重许可：航点 YAML 的 `mission_enabled: true` 与命令行 `control_approved:=true` 缺一不可。全局定位节点还会发布并由任务管理器核对 `shadow_mode=false/control_approved=true`。
- `accepted_transform` 只有与相同时间戳、相同 epoch 的状态消息配对后才提交，避免跨话题乱序把旧修正重新写入缓存。
- 航点超时改用独立 `waypoint_start_time`，目标刷新不会重置超时；全部航点起飞前以及目标刷新后都会检查 EGO XY/Z 安全边界。
- 新增 12 项任务管理器回归测试，覆盖 epoch、消息配对、全局失效、各飞行阶段传感器断流、起飞直接悬停、陈旧里程计拒绝、边界、超时保持、暂停恢复、识别超时、pass-through 航点推进与最终降落。

## 2026-08-08：动力学终检与高度走廊握手

- B 样条速度、加速度上限改为检查三维向量模长，不再分别检查 XYZ 后允许合速度超限。每次 refine 后重新设置物理上限并再次验收，最多重分配三次；最终仍超限的轨迹直接拒绝发布。
- 完整赛道设置 `manager/feasibility_tolerance=0.0`，因此 `max_vel/max_acc` 是最终发布轨迹的硬上限；单独 C 区保留原 `0.05` 余量。
- adapter 在 `use_accel_feedforward=false` 时不再因未发送给 PX4 的 acceleration 字段超限而锁存故障；位置、三维速度、航段高度、非有限值和相邻命令突跳仍执行硬校验。
- 动态高度走廊消息改为 `[generation, lower, upper]`。EGO 原子应用后在 `/course_mission/flight_height_corridor_applied` 回传同一组数据；任务管理器收到匹配回执前保持悬停，不发布该段目标。
- 每个完整赛道目标都有独立 `goal_id`，并绑定当前高度走廊 `generation`。EGO 只有在成功发布该目标的 B 样条后，才在 `/course_mission/goal_trajectory_ack` 回传 `[generation, goal_id, trajectory_id]`。adapter 只执行三项完全匹配的轨迹，旧目标重规划不能冒充新目标。
- 新增 C++ 回归测试，直接覆盖三维合速度/合加速度超限，以及最多三次可行性重定时后的拒绝边界。
- 独立 C 区默认 `enable_tracking_error_replan=false`，保持此前实飞行为；完整赛道仍显式设置为 `true`。

## 2026-08-09：截至当前的实现汇总

本节记录当前代码的最终行为，便于实飞前核对。上面的日期章节保留问题定位和演进过程。

### 1. EGO 到 PX4 的命令链

- `position_cmd_adapter` 已取消原来的位置二次积分限速。EGO 命令新鲜、有限、没有突跳且满足高度和三维速度限制时，adapter 直接转发 EGO 的 position/velocity；不再自行生成第二条位置轨迹，因此不会因为 adapter 积分滞后在目标高度处继续下降。
- `use_accel_feedforward=false` 时，acceleration 不会发送给 PX4，也不会单独因为该字段超限而锁存故障；启用加速度前馈后才检查并发送 acceleration。
- 非有限值、全局高度越界、当前航段高度越界、三维速度超限、位置/速度突跳仍会触发 adapter 故障悬停。完整赛道默认数值容差为 `0.01`。
- 命令断流时，adapter 使用新鲜且合法的 MAVROS 实际位姿建立悬停点；无法取得可靠 odom 时不会伪造新位置。

主要代码：`src/ego/ego_bringup/scripts/position_cmd_to_mavros_local.py`。

### 2. stop 航点必须真正停稳

- 完整赛道的 `stop` 航点不再只检查位置误差。默认还要求水平速度不超过 `0.10m/s`、垂直速度绝对值不超过 `0.05m/s`，并与位置条件一起连续满足该航点的 `settle_time` 后才进入下一点。
- 速度取自同一帧 `/Odometry.twist`，必须有限且新鲜；速度无效时不能判定 stop 航点完成。
- 每个航点可以用 `stop_horizontal_speed_max`、`stop_vertical_speed_max` 单独覆盖默认值。`pass_through` 航点不要求停车，但必须等实际无人机越过中心平面后才能切换下一点。

主要代码：`src/ego/ego_bringup/scripts/course_mission_manager.py`。

### 3. 逐航段动态高度走廊

- 完整赛道每段使用相邻起点高度和目标高度计算允许范围：

```text
lower = min(start_z, goal_z) - height_corridor_margin
upper = max(start_z, goal_z) + height_corridor_margin
```

  然后裁剪到全局 `flight_z_min/flight_z_max`。默认余量 `height_corridor_margin=0.12m`。
- 走廊命令格式为 `[generation, lower, upper]`。EGO 原子应用后回传相同 generation 和边界；任务管理器收到完全匹配的确认前保持悬停，不发送本段目标。
- adapter 同时执行已确认走廊的最终保护。任务目标携带当前走廊 generation；EGO 成功发布该目标的 B 样条后，回传同一 generation 和实际 `trajectory_id`。adapter 只有收到这对明确对应关系，并看到相同 ID 的合法 `READY` 命令后，才开始本段飞行。
- 旧轨迹的终点悬停、旧目标产生的新重规划轨迹，以及其他 generation 的确认都不能解除等待。如果 EGO 拒绝新目标或新 B 样条，adapter 会继续悬停，任务在 `goal_activation_timeout` 内报告激活失败。

主要代码：`course_mission_manager.py`、`grid_map.cpp`、`position_cmd_to_mavros_local.py`。

### 3.1 航段与轨迹绑定补强（2026-08-09）

- 不再使用“`trajectory_id` 与旧值不同”作为新航点已经生效的依据，因为 EGO 对旧目标进行普通重规划时也会增加该编号。
- 新增 `/course_mission/goal_trajectory_ack`，消息内容为 `[高度走廊 generation, 目标 goal_id, 轨迹 trajectory_id]`。录包脚本已加入该话题。
- 新增测试覆盖：旧目标产生新的 trajectory ID 仍不能放行；只有当前 generation 的确认和同 ID 命令才能放行；非 `READY` 命令仍不能放行。
- 完整赛道 launch 默认启用该握手；单独 C 区两个确认话题都为空，保持原有启动行为。

### 3.2 完整任务专用目标消息（2026-08-09）

- 实飞 bag 证明 `rospy` 会在发布时重写顶层 `PoseStamped.header.seq`，因此该字段不能承载航段 generation；旧实现会造成走廊编号和目标编号失配，adapter 持续悬停。
- 新增 `traj_utils/CourseGoal`，使用独立 `uint64 generation`，并携带局部目标 `x/y/z/yaw`。完整任务改用 `/course_mission/goal`；独立 C 区和 RViz 继续使用 `/move_base_simple/goal`。
- EGO 还会核对目标 generation 与 GridMap 已应用的高度走廊 generation。跨话题乱序时拒绝当前目标，任务管理器后续重发，不能在错误高度约束下规划。
- 新增真实 ROS publisher/subscriber 测试，确认 `Header.seq` 被改写时独立 generation 仍原样传输。

### 4. 障碍膨胀和飞行高度

- 障碍膨胀支持 XY 圆形、Z 向柱状核，避免旧方形核在水平对角线额外放大。`obstacles_inflation` 表示真实 XY 膨胀半径。
- 垂直膨胀改为按米配置的 `grid_map/vertical_inflation`，再根据地图分辨率换算体素格数；当前完整赛道默认 `0.10m`。
- 独立 C 区继续使用固定规划高度带；完整赛道使用较宽的全局高度带，再由每一航段的动态走廊收窄。航点 z 是有意设计的飞行高度，不应直接使用手持录点时偶然产生的高度。

主要代码：`src/ego/planner/plan_env/src/grid_map.cpp` 和 `full_course_mission.launch`。

### 5. 实际状态偏离规划轨迹后的纠偏

- 完整赛道默认启用跟踪偏差重规划。实际 odom 与规划时间状态的总误差超过 `0.15m`，或横向误差超过 `0.12m`，持续 `0.4s` 后，从实际 odom 位置和有效速度重新规划；默认冷却时间 `1.0s`。
- 这是重新规划，不是立即悬停。目的是防止飞机沿轨迹超前或横向偏离后，EGO 仍从旧的规划时间位置进行碰撞预测。
- 独立 C 区默认关闭该功能，保持此前已经实飞验证过的行为；需要验证后再显式开启。

主要代码：`src/ego/planner/plan_manage/src/ego_replan_fsm.cpp`。

### 6. B 样条动力学硬限制

- 可行性检查使用三维速度和三维加速度向量模长，不再分别检查 XYZ 单轴。
- 不可行轨迹最多进行三次时间重分配，每次重建 B 样条后重新设置物理限制并重新检查；三次后仍超限则在发布前拒绝。
- 完整赛道当前默认 `max_vel=0.30m/s`、`max_acc=0.20m/s^2`、`feasibility_tolerance=0.0`。独立 C 区参数由其 launch 单独配置，不要把两套启动摘要混用。
- 终点短 B 样条仍使用 `terminal_retime_distance` 和 `terminal_time_scale` 重定时，但最终必须通过上述三维动力学终检。

主要代码：`uniform_bspline.cpp`、`planner_manager.cpp` 和 `feasibility_refinement.h`。

### 7. 完整赛道和安全状态

- 新增 map 航点队列任务：`run_full_course_mission.sh`、`full_course_mission.launch`、`course_mission_manager.py`。A/B/C/D 使用同一套通用状态机和有序航点，支持 `stop`、`pass_through`、`recognize`、`land`。
- 正式任务同时要求航点 YAML 中 `mission_enabled: true` 和命令行 `control_approved:=true`，缺一不可。
- 起飞和任务飞行持续检查 MAVROS odom、FAST-LIO odom/速度、注册点云、OFFBOARD 和 armed 状态。FAST-LIO epoch 变化、关键输入持续断流等情况进入不可自动恢复的 `SENSOR_FAULT_HOLD`。
- 临时全局定位失效使用可恢复 `PAUSE_HOLD`；切出 OFFBOARD、进入 LAND/DONE 时停止 EGO。普通 `FAILED` 本身不永久停止 EGO，但随后退出 OFFBOARD 仍会触发停止。

### 8. 录包、文档和测试

- `record_c_zone_bag.sh` 已加入 `/cloud_registered_body`、全局定位状态/位姿/变换、完整任务状态、当前航点、高度走廊和识别话题；脚本仍只保存 rosbag，任务终端日志由任务启动脚本单独保存。
- 新场地建图、地图固化、影子定位、录点、重复性验证和正式实飞流程记录在 `NEW_VENUE_FULL_WORKFLOW.md`；完整赛道配置说明记录在 `FULL_COURSE_MISSION.md`。
- 当前 Release 编译通过；任务管理器 `20` 项、adapter `14` 项、录点脚本 `3` 项、B 样条/可行性 C++ 测试和真实 ROS 传输测试均通过。完整赛道 launch 使用 `small_field_v1` 文件完成参数展开验证。
- 本轮修改没有自动更改任何 PX4 参数。PX4 外部位置/速度融合配置仍需通过地面检查和 ULog 单独确认。

## 2026-08-09：修复轨迹结束时的误报故障

- 实飞 `c_zone_20260809_204202.bag` 中，飞机已到达 EXIT 附近，但最后一条 B 样条结束时 `/position_cmd` 的速度从约 `0.217m/s` 直接切换为终点保持的零速度。adapter 把这次正常停车误判为“速度突跳超过 `0.15m/s`”，任务因此进入 `FAILED`，没有加载 VIEW_1。
- `traj_server` 现在将轨迹执行中的命令标记为 `TRAJECTORY_STATUS_READY`，将同一轨迹结束后的零速度终点保持标记为 `TRAJECTORY_STATUS_COMPLETED`。
- adapter 只对“同一 trajectory_id、位置仍连续、速度确实归零”的 `COMPLETED` 命令放行。普通 `READY` 速度突跳、不同轨迹 ID 的归零、位置跳变和其他非法状态仍会触发原安全保护。
- 使用本次 bag 的真实末端数据离线验证：同轨迹 `0.217 -> 0m/s` 可通过；把轨迹 ID 改为其他值后仍会被拒绝。adapter 11 项单元测试和 Release 编译通过。

## 2026-08-09：stop 平滑停车与 pass_through 连续穿越

- `CourseGoal` 新增 `goal_id`、`stop_at_goal` 和终点速度。任务管理器给每个目标分配独立编号，EGO、任务管理器和 adapter 使用 `[高度走廊编号, 目标编号, 轨迹编号]` 三项确认，旧目标的新重规划轨迹不能冒充下一目标。
- `stop` 目标使用零终点速度。最终局部 B 样条固定最后三个控制点，避免优化器把已生成的停车末端改成自由终点；发布前检查终点位置误差不超过 `0.03m`、速度误差不超过 `0.03m/s`、加速度不超过 `0.05m/s^2`。
- 所有最终 B 样条在发布前重新检查三维速度、三维加速度和整条轨迹占用情况。不合格的新规划不会覆盖上一条仍在执行的安全轨迹，EGO继续重试。
- `pass_through` 默认以 `0.12m/s` 指向下一航点穿过中心。连续穿越链预先共用同一高度走廊，切到下一目标时不发布 `force_hold=true`，因此不会主动停在圈中心。
- `pass_through_speed` 可在单个航点覆盖，但不能超过完整任务的 `max_vel`。独立 C 区仍使用旧目标接口和原来的自由末端优化，不启用完整任务专用的末端固定检查。

## 2026-08-10：穿越点过平面切换与旧目标闭环保护

- 取消距离圈心 `0.30m` 时提前更换目标的做法。提前更换会让新轨迹只约束圈后点，可能绕开圈心，同时令越圈检查提前结束。
- `pass_through` 现在一直把圈心保持为当前目标。只有实际无人机先出现在圈心平面前方，随后真正越过圈心平面，并且径向误差不超过默认 `0.08m`，任务才加载下一目标。`switch_radius` 不再用于提前判定穿圈成功。
- 如果实际越过中心平面时径向误差超过允许值，任务进入 `SENSOR_FAULT_HOLD`，不会把绕过圈外误判成穿越成功。允许值可用 `pass_through_lateral_tolerance` 在单个航点覆盖。
- EGO 拒绝同一高度走廊下比当前 `goal_id` 更旧的目标。adapter 允许热切换前的旧轨迹继续执行，真正收到新轨迹后切换执行编号，此后旧轨迹不能重新接管。
- 新增 `/position_cmd_adapter/executing_goal`。任务管理器只有同时确认“EGO 已生成当前目标轨迹”和“adapter 已真正执行当前目标轨迹”后，才从 `SEND_GOAL` 进入 `FLYING`。
- `record_c_zone_bag.sh` 已记录上述执行回执。独立 C 区对应话题保持为空，仍使用原来的目标接口和末端规划行为。

## 2026-08-10：修复飞向 EXIT 途中误悬停和规划失败刷屏

- 这次不能只看成某一帧 `0.187m` 的偶发问题。前一次 `c_zone_20260809_204202.bag` 飞向 EXIT 时，实际位置到规划位置最大约 `0.112m`，没有达到 `tracking_error_replan_distance=0.15m`，所以途中纠偏分支没有触发；飞机到达 EXIT 后，adapter 才把正常终点停车误判成 `0.215m/s` 速度突变。2026-08-10 这次实际与规划差值先超过约 `0.15m`，EGO 启动从实际 odom 重新规划，因此更早暴露位置突跳误报。
- 根本矛盾是：EGO 的纠偏触发线与 adapter 原来的相邻位置跳变线都是 `0.15m`。一旦纠偏功能真正生效，新轨迹会从实际飞机附近开始，天然可能与已经跑到前面的旧设定点相差超过 `0.15m`；旧 adapter 却没有区分“同一轨迹乱跳”和“从实际位置开始的合法纠偏轨迹”。昨天不是不存在该问题，只是实际跟踪误差没有越过触发线。
- 实飞 `c_zone_20260810_140904.bag` 中，任务已正常起飞并开始飞向 EXIT。约飞行 4 秒后，EGO 根据实际跟踪误差从轨迹 4 切换到轨迹 5：旧设定点约为 `(0.360, 0.499, 1.391)`，新轨迹起点约为 `(0.196, 0.402, 1.395)`，两者相差约 `0.187m`；但当时 MAVROS 实际位置约为 `(0.223, 0.431, 1.392)`，新轨迹起点距离实际飞机只有约 `0.04m`。
- 旧 adapter 只比较新命令与旧设定点，把这次正常纠偏误判为 `command position jump 0.187 exceeds 0.150`，随后锁存悬停并令任务进入 `FAILED`。约 23 秒后 PX4 才从 OFFBOARD 切到 POSCTL，这是人工接管后的结果，不是最初悬停原因。
- adapter 现在区分普通突跳和新轨迹交接：同一轨迹的位置突跳仍会拒绝；新轨迹只有已属于当前任务、MAVROS odom 新鲜、且起点距离实际飞机不超过 `max_replan_start_error=0.15m` 时，才允许修正旧设定点。新轨迹离实际飞机过远仍会锁存故障。
- 本次终端日志还记录了大量停车轨迹反复生成又被拒绝的情况。停车 B 样条现在直接计算最后三个控制点，使终点位置、零速度和零加速度成为精确约束；可行性优化三次后如果每次所需的额外时间比例不超过 `10%`，完整赛道终点约束轨迹可以继续进行有限次数的小幅延时并再次检查，不放宽速度、加速度或碰撞限制。
- `UniformBspline::lengthenTime()` 同步更新内部时间间隔，保证延时后的导数和诊断时间一致。
- 新增 adapter 纠偏交接测试和 B 样条末端状态 C++ 测试。Release 编译、adapter `17` 项测试、ego_planner `4` 项 C++ 测试均通过。

## 2026-08-10：修复 EXIT 停车轨迹无法发布

- 实飞 `c_zone_20260810_142908.bag` 中，任务正常起飞并接受 EXIT，但优化/refine 后的停车 B 样条终点加速度约为 `0.06～0.14m/s^2`，超过 `0.05m/s^2` 终检阈值，因此始终没有轨迹回执，adapter 按设计悬停。
- 发布前现在根据最终 B 样条的实际 knot 重新解算末端三个控制点，恢复指定终点位置、速度和加速度；随后仍执行三维动力学、全轨迹碰撞、高度走廊和终点状态检查，不放宽任何安全阈值。
- 完整赛道规划失败重试间隔设为 `0.20s`，避免以 FSM 的 `100Hz` 忙循环刷屏和占用 CPU；独立 C 区默认仍为 `0`，行为不变。
- Release 编译、非均匀 knot 末端恢复测试、动力学测试、40 项 Python 单元测试和真实 ROS 目标消息传输测试通过。

## 2026-08-10：修复紧急停车恢复轨迹的速度突跳误报

- 实飞 `c_zone_20260810_145423.bag` 证明停车末端修复有效：EXIT 的首条轨迹立即通过终检并发布，不再出现终点加速度拒绝。
- EGO 在障碍前紧急停车期间先产生未确认轨迹 11，adapter 正确输出零速度悬停；但内部速度基线仍保留悬停前约 `0.23m/s`，恢复轨迹 12 的实际起始速度仅约 `0.017m/s`，因此被错误计算为 `0.213m/s` 速度跳变并触发任务失败。
- adapter 进入未确认轨迹等待或命令超时悬停时，现在以新鲜 MAVROS 实际位置和零速度重置验证基线，并清除旧轨迹 ID。下一条已确认恢复轨迹仍需满足位置、速度、走廊和任务编号检查。
- 新增对应恢复测试；adapter、任务管理器和录点脚本共 41 项 Python 单元测试通过。

## 2026-08-10：修复 VIEW_1 转向后无法生成穿圈轨迹

- 实飞 `c_zone_20260810_160137.bag` 正常到达 EXIT 和 VIEW_1，并将机头转到圈的方向。任务随后正确发送 `RING_CENTER`：`generation=3`、`goal_id=3`、`stop=false`、通过速度约 `0.12m/s`。
- EGO 能找到无碰撞候选路线，但三次时间调整后仍有一个末端速度控制量约为 `0.32m/s`，超过完整赛道 `0.30m/s` 硬上限约 `4%～8%`。旧代码的最后小幅延时只允许零终点速度的停车轨迹使用，因此所有穿越轨迹均被拒绝，adapter 没有收到 generation 3 的轨迹回执，任务在 `5s` 后按设计进入 `SENSOR_FAULT_HOLD`。
- 最后延时现在同时支持停车和连续穿越轨迹。每次延时后恢复指定的终点位置、速度和加速度，再重新检查整条轨迹的三维速度、三维加速度、碰撞和高度；最多尝试三次，单次所需比例不得超过 `1.10`，累计延时不得超过 `1.25`，仍不合格就继续拒绝发布。
- 使用同一实飞 bag 在隔离 ROS master 中回放验证：RING_CENTER 轨迹通常经过两次小幅延时、累计约 `1.08～1.11` 倍后通过检查，随后持续发布 `generation=3` 的有效轨迹回执，不再出现原来的“5 秒内没有任何穿圈轨迹”问题。
- 单元测试覆盖了非零穿越速度在延时后的保持，以及末端单段略超速经有限延时后变为合规；Release 编译、5 项末端状态测试和 2 项可行性重算测试通过。实体圈净空仍需下一次低风险实飞确认，不能仅凭离线回放证明桨尖余量充足。

## 2026-08-10：固定穿越航向、缩短末段时间并强制经过圈心

- 新增航点属性 `hold_entry_yaw: true`。任务切入该 `pass_through` 航段时，从新鲜 MAVROS odom 记录无人机当时已经对准的真实航向；后续该航段所有 B 样条都携带固定航向，traj_server 不再按旧轨迹切线重新计算 yaw。该行为完全由属性控制，与 `RING_CENTER` 等航点名称无关。
- `CourseGoal` 增加前方航点信息。对于 CENTER/AFTER 组合，CENTER 不再是 EGO 的轨迹终点：EGO 一次规划到 AFTER，并把 CENTER 放入全局参考路线作为必须经过的中间点。因此距离 CENTER 小于 `thresh_no_replan_meter=0.5m` 时仍会继续按前方路线飞行和重规划，不会在圈心前结束轨迹。
- 每次发布穿越 B 样条前，EGO 检查轨迹是否真正越过 CENTER 法平面，以及越过时距离中心是否不超过 `pass_through_lateral_tolerance`。绕开圈心的候选轨迹不会发布，上一条仍安全的轨迹继续执行并重试规划。
- 新增 `manager/pass_through_retime_distance=1.0m` 和 `manager/pass_through_time_scale=1.2`。短距离且终点速度非零的穿越轨迹单独按速度、加速度重新计算时间，避免约 `0.5m` 被固定分配约 `12s`；最终仍必须通过三维速度、加速度和碰撞检查。
- 当前 `small_field_v1` 的穿越点已设置 `hold_entry_yaw: true`。Release 编译通过；任务管理器 21 项、adapter 18 项、录点 3 项、真实 ROS 消息传输 1 项以及相关 C++ 测试全部通过。完整任务使用实际地图和航点文件成功展开为 6 个节点。
# 2026-08-12 B区按航点触发识别

- `action: recognize` 航点到达、停稳并完成航向对准后，任务管理器发布
  `/course_mission/recognition_trigger`。
- `b_zone_image_recognizer.py` 复用 `D435i_test` 的 SIFT、RANSAC 和多帧投票逻辑，
  只在收到触发后执行识别，并通过 `/course_mission/recognition_result` 返回一次结果。
- 识别航点数量不限制；可以先只配置一个识别点测试，不因 D435i 未就绪而拒绝起飞。
- 成功结果会按顺序暂存。任务进入 `DONE`、`FAILED`、`ABORT` 或进程退出时，终端会
  集中显示，并保存到 `flight_logs/b_zone_recognition_YYYYMMDD_HHMMSS.txt`。
- 完整任务默认不启动相机节点。需要识别时在原启动命令末尾增加
  `start_b_zone_recognition:=true`。

## 2026-08-14 14:36:53 CST：两次失败实飞复盘与识别触发修复

对应数据：

- `rosbags/c_zone_20260812_163405.bag`
- `rosbags/c_zone_20260812_163706.bag`
- `flight_logs/full_course_terminal_20260812_163356.log`
- `flight_logs/full_course_terminal_20260812_163657.log`

### 第一次飞行现象和原因

- 无人机正常起飞到约 `1.3m`，任务正确加载 `EXIT`，局部目标始终约为
  `(3.21, -0.09, 1.34)`，没有出现目标坐标写反或目标突然变化。
- 第一批 EGO 轨迹主要向侧面绕障。飞行约 `4s` 后，实际位置与规划轨迹的总误差约
  `0.167m`、横向误差约 `0.166m`，达到纠偏条件，EGO 从实际 odom 状态重新规划。
- 纠偏后的第 9 条轨迹明确要求先经过约 `(-0.37, 1.09)`，再转回
  `(3.21, -0.09)`。因此肉眼看到的“起飞后有向后走的趋势”是 EGO 主动选择了先向
  后侧绕行的路线，不是 PX4 漂移，也不是 adapter 自己产生了反向命令。
- 发生改线时，诊断中实际位置到最近膨胀体素中心约为 `0.29～0.36m`。EGO 没有
  “只能朝目标越来越近”的约束；实时点云、纠偏时刻和 `use_distinctive_trajs=true`
  会共同影响它选择哪一侧绕障，因此不同架次可能选择不同路线。
- 本次只执行 `EXIT` 约 `5s`，随后 `/mavros/state` 同时出现
  `OFFBOARD -> POSCTL` 和 `manual_input: false -> true`。任务管理器按设计取消 EGO
  并进入 `FAILED`。若当时是主动拨遥控器接管，这属于人工中止；bag 不能证明该绕行
  路线最终无法到达 `EXIT`，因为第二次飞行同一路段约 `26s` 后成功到达。
- 本轮没有通过缩小膨胀、修改 `blind` 或放宽安全参数来掩盖该现象。若起点后方在
  正式场地中不可飞，应使用中间引导点、虚拟边界或明确的禁止反向约束，而不是只靠
  调碰撞代价参数。

### 第二次飞行现象和根因

- D435i 正常打开并进入 `READY`；无人机正常到达 `EXIT`，随后到达
  `RECOGNIZE_1`，停稳并完成航向对准。
- 任务发布 `/course_mission/recognition_trigger` 后，识别回调立即异常：

```text
AttributeError: 'StableTargetTracker' object has no attribute 'clear'
```

- 相机和航点流程没有故障，但识别程序在真正处理图像前已经退出本次回调，因此没有
  发布识别结果。任务等待约 `8s` 后按 `action_timeout` 进入 `FAILED`，最终汇总显示
  “没有获得有效识别结果”。
- 根因是接入任务流程时，ROS 节点需要在每次新触发前清除上一轮多帧投票，但复用的
  `StableTargetTracker` 类没有提供 `clear()`。原有测试只检查了识别算法和任务汇总，
  没有直接执行真实触发回调，所以没有提前发现该接口缺失。

### 已完成的解决办法

- 在 `d435i_image_detector.py` 的 `StableTargetTracker` 中新增 `clear()`：清空历史
  投票、锁定类别和最后识别时间，保证不同识别航点之间不会沿用旧结果。
- 在 `b_zone_image_recognizer.py` 中把“确认当前触发、更新多帧投票、完成后清空状态”
  放在同一把锁内，避免相机处理线程和新的 ROS 触发同时修改识别状态。
- 新增 `test_b_zone_image_recognizer.py`，直接调用真实 `trigger_cb()`，验证收到
  `RECOGNIZE_1` 后能够清空旧投票并进入 `RECOGNIZING`，以后相同接口错误会在地面
  测试时被发现。
- 修正 ROS 通信测试的可执行入口，保证 `CourseGoal` 真实发布/订阅测试确实运行，而
  不是因为找不到测试节点被跳过。
- Release 编译通过；`ego_bringup` 汇总测试结果为 `46 tests, 0 errors,
  0 failures`。下次测试前必须完全关闭并重启任务节点，才能加载新的识别代码。

## 2026-08-16 16:23:27 CST：穿圈偏差超线后继续飞离圈框

- 实飞 `rosbags/c_zone_20260816_161101.bag` 正常到达 `EXIT`、完成一次图片识别并到达 `VIEW_1`；穿越 `RING1_CENTER` 时实际位置相对圈心的径向误差约为 `0.13m`，超过航点设置的 `0.10m`。
- 旧逻辑在机体已经越过圈心平面后立即进入 `SENSOR_FAULT_HOLD`。本次飞机因惯性只继续约 `0.14m` 就返回圈心附近悬停，可能停在圈框内部。
- 新逻辑保留 `pass_through_lateral_tolerance` 检查和醒目日志，但超线后不再原地悬停；任务立即把穿越点标记完成，沿已有 lookahead 轨迹热切换到下一个圈后点，飞离圈框后再按圈后点属性停车或降落。
- 本次没有收紧 EGO 的规划圈心误差，也没有放宽航点中的 `0.10m` 告警线。原因是本轮偏差主要发生在有风条件下的实际跟踪，单纯收紧规划阈值不能直接消除风扰，还可能增加轨迹拒绝。

## 2026-08-16 17:46:16 CST：三次失败复盘及连续重规划、轨迹时间和识别超时修复

对应数据：

- `rosbags/c_zone_20260816_171539.bag`
- `rosbags/c_zone_20260816_172020.bag`
- `rosbags/c_zone_20260816_172322.bag`

确认的三个独立问题和修改：

1. 第一次飞往 `EXIT` 时，EGO 连续确认了轨迹 12 和 13。Adapter 只保存最新的轨迹 13，导致仍在传输中的轨迹 12 被短暂当成无效命令，插入一帧零速悬停；随后正常的约 `0.21m/s` 命令被误判为速度突跳并锁定故障。Adapter 现在保留同一目标最近 8 条已确认轨迹，按目标和轨迹编号单向切换，旧轨迹不能倒退重新生效。若中间确实出现短暂悬停，新轨迹还必须同时接近无人机实际位置和实际速度才可恢复。
2. 第二次使用 `max_acc=0.20m/s^2` 时，飞到 `EXIT` 后前往识别点的轨迹大量因动力学检查失败而被拒绝。原来最终时间修正最多只能累计放宽 25%。现在 stop 轨迹最多尝试 5 次时间延长，单次最多 `1.5` 倍、累计最多 `2.0` 倍；速度和加速度上限没有放宽，超过可修复范围仍拒绝发布。完整任务默认参数保持 `max_vel=0.30m/s`、`max_acc=0.25m/s^2`。
3. 第三次已经成功到达第一个识别点。识别在触发后约 `9.0s` 返回“汽车”，但航点旧的 `action_timeout=8.0s` 已先让任务失败。`small_field_v1` 两个识别点现改为 `action_timeout=12.0s`，不改变识别算法和投票条件。

三次飞行中的全局定位均保持有效，没有出现定位 epoch 重置或明显跳变，因此本轮没有调整全局定位、障碍膨胀、高度走廊和穿圈保护参数。

## 2026-08-16 21:28:20 CST：修复航向变化时 Adapter 错误拒绝新轨迹

- 实飞 `flight_logs/full_course_terminal_20260816_211634.log` 和
  `rosbags/c_zone_20260816_211655.bag` 中，无人机飞向 `RECOGNIZE_1`，距离目标约
  `0.52m` 时全局定位将局部目标修正约 `0.052m`。EGO 随即成功生成并确认轨迹 23，
  但 Adapter 一直保持悬停，8 秒后任务进入 `SENSOR_FAULT_HOLD`。
- 根因是 `/mavros/local_position/odom` 的 `twist` 属于消息 `child_frame_id=base_link`
  坐标，而 EGO `/position_cmd` 速度属于 `world/map` 坐标。旧代码直接比较两个方向
  不同的速度，将真实一致的运动误判为速度突跳。本次原始向量差约 `0.241m/s`，超过
  `0.15m/s` 保护线；按 odom 姿态旋转到世界坐标后仅约 `0.038m/s`。
- Adapter 现在先用 MAVROS odom 的归一化四元数把机体速度逐帧转换到世界坐标，再执行
  重规划接管速度检查。四元数或速度无效时仍拒绝放行，不会绕过安全保护。
- 走廊等待日志新增明确的 `reason`，以后可直接区分消息过期、轨迹未确认和速度/位置
  保护拒绝。
- 新增本次 bag 数值回归、正负航向旋转和无效四元数测试；`ego_bringup` 汇总为
  `54 tests, 0 errors, 0 failures`，真实 ROS 消息传输测试通过。

## 2026-08-16：修复定位微调后反复 `Close to goal` 导致悬停

对应数据：

- `rosbags/c_zone_20260816_225137.bag`
- `flight_logs/full_course_terminal_20260816_225130.log`

飞行现象和根因：

- 无人机飞到 `RECOGNIZE_1` 附近后进入悬停，任务等待新轨迹约 `8s` 后进入
  `SENSOR_FAULT_HOLD`。这次不是障碍物、识别节点或 PX4 导致的。
- 全局定位更新后，目标从约 `(3.669,-1.574,1.351)` 变为
  `(3.671,-1.574,1.300)`，只变化约 `5.1cm`，主要是高度变化。
- 任务管理器把这次小修正当成新航点重新发送。此时飞机到新目标约 `0.196m`，进入了
  EGO 原有的“小于 `0.2m` 不规划”分支，终端持续打印 `Close to goal`，始终无法
  生成新轨迹和回执。
- 以前的保护只有在飞机已经进入航点容差后才忽略小修正；本次修正发生得更早，所以
  没有被拦住。这也是同类悬停反复出现的根本原因。

已完成的修改：

1. 对 `stop` 航点，若本次地图修正在 XY 和 Z 方向都小于该航点本身允许的误差，且
   航向没有明显变化，则保持当前局部目标，不重新开始走廊和轨迹交接。后续修正仍与
   冻结目标比较，累计变化超过容差后仍会正常刷新。
2. 完整赛道新增近距离停车轨迹。确实需要修正、目标距离不超过 `0.25m`、飞机速度已
   低于 `0.12m/s` 且目标要求停车时，EGO 生成平滑短轨迹，不再直接拒绝。
3. 短轨迹仍检查完整的速度、加速度、高度走廊和膨胀障碍；不安全时继续悬停并重试，
   不会为了消除悬停而绕过安全检查。
4. 该功能只在 `run_full_course_mission.sh` 的完整赛道中默认开启；独立
   `run_c_zone_mission.sh` 保持关闭，避免改变已验证的 C 区行为。

验证：任务管理器新增本次 `5.1cm` 修正回归测试；近距离 B 样条测试确认终点位置准确，
且终点速度、加速度均为零。Release 编译、Python 测试、C++ 测试和完整 launch 参数展开
均通过。

## 2026-08-17：实际位置偏离规划轨迹后的降速纠偏

对应数据：

- `rosbags/c_zone_20260817_103730.bag`
- `rosbags/c_zone_20260817_104156.bag`
- `rosbags/c_zone_20260817_104847.bag`

三次任务均走完航点并进入降落，但实际位置到 EGO 同时刻规划位置仍多次超过
`0.12m`。第一架共记录到十多次“从实际 odom 重新规划”，其中部分纠偏失败；这说明
旧逻辑虽然会把轨迹起点拉回实际飞机附近，后续轨迹却立即恢复原来的时间分配，飞机
尚未跟稳就再次被较快的设定点拉开，容易形成反复纠偏。

本轮修改：

1. 新航点和纠偏状态下的普通重规划，都从新鲜的实际 `/Odometry` 位置和速度开始，
   不再继续沿用已经与飞机错开的旧轨迹时间状态。
2. 偏差持续超过现有触发线后进入恢复模式。恢复轨迹默认使用 `1.4` 倍时间，相当于
   临时放慢轨迹变化，但不修改全局 `max_vel`、`max_acc` 和障碍安全距离。
3. 恢复期间的后续重规划继续从实际状态开始并保持较慢时间分配。只有总偏差和横向
   偏差都低于各自触发线的 `65%`，且连续保持 `1.0s`，才恢复正常时间分配，避免在
   两种速度之间来回切换。
4. 新增参数：
   `fsm/tracking_recovery_time_scale=1.4`、
   `fsm/tracking_recovery_release_ratio=0.65`、
   `fsm/tracking_recovery_release_settle_time=1.0`。
   独立 C 区仍默认关闭 `enable_tracking_error_replan`，因此不会改变已验证的独立 C 区
   行为。

验证：Release 编译通过；`ego_planner` 汇总为 `64 tests, 0 errors, 0 failures`；完整
任务 launch 展开确认上述三个参数分别为 `1.4`、`0.65`、`1.0`。本修改只能通过下一
次低风险实飞确认实际跟踪误差是否下降，不能用编译和旧 bag 回放代替实机结论。
