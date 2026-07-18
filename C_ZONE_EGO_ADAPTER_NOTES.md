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
- `max_vel/max_acc`：规划和 adapter 的速度、加速度上限；当前一键任务默认分别为 `0.3m/s`、`0.2m/s^2`。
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
- 调森林参数时优先慢速：当前一键任务为 `max_vel=0.3`、`max_acc=0.2`。跑通后再逐步提速。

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
- 新逻辑仅在短路径、零终点速度时缩短时间间隔，默认参数为 `manager/terminal_retime_distance=1.0m`、`manager/terminal_time_scale=1.5`。
- `Terminal B-spline retime` 输出按静止起止边界估算的候选时间，不代表最终结果；实际重规划起点可能带速度和加速度。
- 轨迹仍经过原速度/加速度可行性检查；若时间过短会自动延长。成功后 `Terminal B-spline final` 会输出最终时长、最终时间间隔及 `feasibility_reallocated` 状态。
- 隔离回放 `c_zone_20260716_200134.bag` 已实际命中重定时分支：`0.91m` 至 `0.56m` 的四次末段重规划最终时长约为 `6.82s` 至 `5.05s`，均 `refine_success=1`，且未触发二次可行性延长。

## 2026-07-17 18:12：圆柱膨胀与任务结束取消

- C 区默认启用 `grid_map/use_cylindrical_inflation=true`：XY 截面按 `obstacles_inflation` 的真实欧氏半径筛选，Z 向厚度保持原点云/深度路径设置。默认 `0.3m`、`0.15m` 分辨率时，XY 从旧方形 25 格减为圆形 13 格，不再把对角线额外扩到约 `0.42m`。
- `/drone_0_planning/stop` 同时取消 EGO FSM 目标并停止 `traj_server` 发布旧轨迹。任务进入 `LAND`、`DONE`，或 MAVROS 模式从 `OFFBOARD` 退出时发送一次。
- 2026-07-17 19:41：`traj_server` 收到 stop 后锁定停止，忽略随后到达的残留 B 样条；只有重启本次 mission/roslaunch 才解除，避免 `/position_cmd` 被旧轨迹重新激活。
- 普通 `FAILED` 不发送 EGO 取消；若 `FAILED` 的同时实际退出了 `OFFBOARD`，仍按 OFFBOARD 退出规则取消。
- 临时回退旧膨胀形状可在任务命令后增加 `use_cylindrical_inflation:=false`。
