# 完整赛道 map 航点任务

## 目标与边界

完整赛道使用一套通用流程：地面起飞，依次执行 A/B/C/D 航点，最后进入 `AUTO.LAND`。每个航点记录在预建 PCD 的 `map`（或已标定的 `field`）坐标中，任务管理器用质量门正式接受的 `map -> camera_init` 修正，将航点换算成 EGO 当前局部坐标。

现有 `c_zone_forest_mission.launch` 保持原样，用于单独测试 C 区。完整赛道使用新的 `full_course_mission.launch`，两者不要同时启动。

## 涉及文件

- 航点模板：`src/ego/ego_bringup/config/competition_waypoints.yaml`
- 任务管理器：`src/ego/ego_bringup/scripts/course_mission_manager.py`
- 完整赛道 launch：`src/ego/ego_bringup/launch/full_course_mission.launch`
- 一键任务脚本：`run_full_course_mission.sh`
- 全局定位正式修正：`/global_localization/accepted_transform`

## 航点配置

先复制模板为比赛地图专用文件，再填写真实值。顶部三项必须与本次地图一致：

```yaml
mission_enabled: false
map_id: competition_2026_v1
pcd_sha256: "metadata中的64位pcd_sha256"
frame_id: map
```

全部航点检查完成后，最后才把 `mission_enabled` 改为 `true`。

常用航点字段：

```yaml
- name: B_VIEW
  x: 5.20
  y: 2.10
  z: 1.35
  yaw_deg: 90.0
  behavior: stop
  align_yaw: true
  tolerance_xy: 0.10
  tolerance_z: 0.10
  settle_time: 0.5
  timeout: 30.0
  yaw_tolerance_deg: 5.0
  yaw_settle_time: 0.5
  yaw_timeout: 10.0
  action: recognize
  action_timeout: 5.0
```

- `stop`：实际位置进入容差，并且水平速度不超过 `0.10m/s`、垂直速度绝对值不超过 `0.05m/s`，连续稳定后才切换下一点。可用 `stop_horizontal_speed_max` 和 `stop_vertical_speed_max` 对单个航点覆盖默认值。
- `pass_through`：EGO 一次规划到圈后点，同时把圈心作为必须经过的中间点。只有实际无人机从圈前越过圈心平面，并且径向误差不超过默认 `0.08m` 时，任务才切换下一点；`switch_radius` 不再作为提前切换条件。适合 D 区的 BEFORE/CENTER/AFTER 组合。
- `hold_entry_yaw: true`：进入 `pass_through` 航段时锁住无人机当时已经对准的真实航向，整个穿越段不再按旧轨迹方向转头。该功能只看配置，不看航点名称。
- `height_corridor_margin`：每段路线根据起点和终点高度自动生成高度走廊，默认在两者高度范围上下各留 `0.15m`。例如相邻两点都是 `1.35m`，本段只允许规划约 `1.20m` 至 `1.50m`。
- `align_yaw`：到达并悬停后按 `yaw_deg` 原地转向。EGO 飞行过程中仍按路径方向控制 yaw。
- `recognize`：转向稳定后向 `/course_mission/recognition_trigger` 发布当前航点名；识别节点必须在本次触发后向 `/course_mission/recognition_result` 发布非空新结果。
- `land`：只能放在最后一个航点，到点后停止 EGO 并请求 `AUTO.LAND`。
- `allow_local_odom_only`：仅建议用于 C 区出口。它允许使用进入 C 区前已接受、且不超过 `30s` 的固定变换；不能给普通精确航点或 D 区门中心使用。

D 区不能只写一个门中心点。每个门至少设置 BEFORE、CENTER、AFTER，CENTER 使用 `pass_through`，三点的连线决定穿门方向。需要保持正对门框时，CENTER 再设置 `hold_entry_yaw: true`。

## C 区随机树

预建比赛 PCD 时，C 区不要放随机树。比赛时出现的树由 `/cloud_registered` 进入 EGO 实时地图并避障，不写入静态 PCD。全局定位在 C 区可能因为固定结构较少而短时退化，所以 C 区出口可临时使用局部 FAST-LIO；离开 C 区后必须重新获得新鲜的全局定位，任务才会继续。

## 启动流程

1. 按当前已验证方式启动硬件、FAST-LIO 和 PX4 ODOMETRY 桥：

```bash
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=odometry_pose_velocity px4_output_enabled:=true body_to_base_verified:=true body_to_base_qx:=0 body_to_base_qy:=0 body_to_base_qz:=0 body_to_base_qw:=1
```

2. 可选但强烈建议另开终端录包：

```bash
cd /home/cwkj/ego_ws_liuxin
./record_c_zone_bag.sh
```

3. 启动完整赛道任务：

```bash
cd /home/cwkj/ego_ws_liuxin
./run_full_course_mission.sh \
  /绝对路径/competition_map.pcd \
  /绝对路径/competition_map.metadata.yaml \
  competition_2026_v1 \
  /绝对路径/competition_map.yaml \
  /绝对路径/competition_waypoints.yaml \
  control_approved:=true
```

脚本会自动 source 全局定位和 EGO 工作空间，并把终端输出保存到 `flight_logs/full_course_terminal_时间.log`。正式任务使用双重许可：航点文件必须设置 `mission_enabled: true`，命令行还必须显式传入 `control_approved:=true`。缺少任意一项都会在起飞前拒绝任务。全局定位状态还必须同时报告 `shadow_mode=false` 和 `control_approved=true`。

## 启动前检查

在装桨实飞前，至少完成以下验证：

1. 地面启动全局定位，确认 `/global_localization/status` 中 `map_id`、`map_sha256`、`output_frame` 与航点文件完全一致，`global_pose_valid=true`。
2. 把无人机放到多个已测量点，确认 `/global_localization/global_pose` 的位置和航向满足任务精度。
3. 分别只保留两个低风险航点，验证 `map -> camera_init` 换算方向、逐航点高度和到达判断。
4. 单独验证 B 区识别触发/新结果，不能读取上一次识别留下的旧消息。
5. 用 BEFORE/CENTER/AFTER 在空旷处模拟 D 区连续通过，再进入真实门框测试。
6. 单独验证 C 区定位退化时会悬停或按 `allow_local_odom_only` 完成出口，而不会使用 raw candidate 跳变目标。
7. 最后才执行完整 A/B/C/D 航点文件。

完整任务默认把 EGO XY 地图设为 `36m × 36m`，并在四边各保留 `2m` 规划余量，因此局部安全范围是 `x/y = [-16m, 16m]`。任务起飞前会把全部 map 航点转换到本次 `camera_init`，任一点越界都会拒绝起飞；飞行中全局修正刷新目标时也会重新检查。

## 关键状态

- `PAUSE_HOLD`：全局定位临时失效，adapter 锁定实际位置；定位稳定恢复后重新发送当前航点。
- `SENSOR_FAULT_HOLD`：全局定位 epoch 变化、MAVROS/FAST-LIO 里程计或障碍点云持续断流、FAST-LIO 速度持续失效，或正式全局修正导致当前目标一次跳变超过 `0.20m`；保持悬停且不自动恢复，需要遥控器接管。即使航点允许 `allow_local_odom_only`，epoch 变化也绝不继续飞。若故障发生在起飞阶段，任务管理器保持直接控制并发送最后一个经过校验的 MAVROS 实际位姿，不会提前交给 adapter；陈旧或非法 MAVROS 里程计不能覆盖该悬停点。
- `FAILED`：任务逻辑失败；若仍在 OFFBOARD，任务管理器持续发布当前有效 hold。
- `ABORT`：遥控器切出 OFFBOARD等人工接管，永久停止本次 EGO 输出。
- `LAND`：到达最终点，永久停止 EGO并请求 `AUTO.LAND`。

观察状态：

```bash
rostopic echo /course_mission_manager/state
rostopic echo /course_mission_manager/current_waypoint
rostopic echo /course_mission_manager/failed
rostopic echo /global_localization/status
```

全局定位临时失效的 1 秒宽限期内，普通 map 航点不会回退到局部 odom 判定到达。航点的 `timeout` 从第一次加载该航点开始独立计时，目标刷新和 `SEND_GOAL` 状态切换不会重新计时。

完整任务默认速度和加速度上限均为 `0.20`。EGO 按三维向量模长执行最终动力学验收，refine 后仍超限的轨迹不会发布。adapter 对正常、新鲜且未超限的 EGO 位置、速度命令透明转发，不再二次积分生成另一条轨迹；NaN、实际发送字段超限、断流或相邻命令突跳仍会触发悬停保护。实际状态相对规划轨迹持续偏差过大时，EGO 会从新鲜 odom 状态重新规划。

每段高度走廊带递增序号发布。EGO 应用后必须在 `/course_mission/flight_height_corridor_applied` 回传相同序号和上下界，任务管理器才会释放该段目标。完整任务通过 `/course_mission/goal` 发布 `traj_utils/CourseGoal`，其中 `generation` 是独立字段，不再借用会被 ROS 发布端重写的 `Header.seq`。EGO 只接受与当前已应用走廊 generation 相同的目标，adapter 也只执行该 generation 明确确认的轨迹。回执超过 `1.0s` 未到，或释放目标后 `5.0s` 内 adapter 仍未执行新走廊命令，任务进入 `SENSOR_FAULT_HOLD`。独立 C 区仍使用 `/move_base_simple/goal`，行为不变。
