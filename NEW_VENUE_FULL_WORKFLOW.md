# 新比赛场地从建图到完整实飞流程

本文用于真实 A/B/C/D 比赛场地。顺序不能颠倒：

```text
固定 P0
  -> 采集原始雷达包并生成 PCD
  -> 固化地图 ID、SHA256 和定位配置
  -> 影子定位与跨重启重复性验证
  -> 录制全部 map 航点
  -> 地面手持走完整路线
  -> 分区低速实飞
  -> 完整 A/B/C/D 实飞
```

## 1. 必须理解的坐标和运行模式

### 1.1 坐标链路

完整任务的数据链路是：

```text
预建 FAST-LIO PCD 地图
  -> 全局定位计算 map -> camera_init
  -> 航点保存在 PCD 的 map 坐标中
  -> 任务管理器把 map 航点转换为本次 camera_init 航点
  -> EGO 逐段规划并使用实时点云避障
  -> 最后请求 PX4 AUTO.LAND
```

当前建议直接使用 PCD 的 `map` 坐标，不启用教室实验的场地标定层：

```yaml
calibration:
  enabled: false
```

此时 `/global_localization/global_pose` 表示无人机 `body` 原点在 PCD 中的位置和姿态。不要把 `/global_localization/accepted_transform` 当作无人机位置，后者是 `map -> camera_init` 坐标变换。

地图整体相对现实卷尺坐标存在固定平移或旋转并不重要。比赛方案依赖的是同一物理点在多次启动后得到稳定、可重复的 map 坐标。

### 1.2 三种运行方式

| 阶段 | 装桨 | `px4_output_enabled` | 全局定位模式 | 是否允许控制 |
|---|---:|---:|---|---:|
| 建图、手持验证、录点 | 否 | `false` | shadow | 否 |
| 分区实飞 | 是 | `true` | formal | 是 |
| 完整比赛 | 是 | `true` | formal | 是 |

影子定位只计算结果，不控制飞机。正式任务由 `run_full_course_mission.sh` 自己启动 formal 全局定位，因此正式运行前必须关闭单独启动的影子定位。

## 2. 到场后的第一件事：固定 P0

在真实起飞位置做可重复标记：

- 无人机机体中心；
- 起落架或平台的放置轮廓；
- 机头方向线；
- 起飞平面高度；
- 标记名称 `P0`。

建图、录点验证和正式比赛每次启动都从同一个 P0、同一机头方向开始。当前定位配置只在初值附近搜索，不支持把无人机随意放到地图任意位置后自动找回全局位置。

建议 P0 重复放置误差小于：

```text
水平位置：5cm
航向：2deg
```

当前配置常用的初始搜索范围约为 `+-0.30m` 和 `+-6deg`。P0 放置误差超过范围可能导致无法初始化或匹配到错误结构。

## 3. 建立比赛 PCD

### 3.1 场地布置要求

- A、B、D 区固定设施应处于比赛状态。
- C 区建图时不要放随机树。
- 移走人员、箱子、推车等临时物体。
- 雷达、IMU、机架和外参必须与比赛时完全一致。
- 建图期间拆桨，不启动 EGO 和比赛任务。

C 区比赛时出现的随机树由 EGO 实时点云地图处理，不应成为静态 PCD 的固定结构。

### 3.2 录制原始 Livox 数据

先确认 FAST-LIO 配置中的 PCD 保存保持关闭，防止采集阶段占用大量内存：

```yaml
pcd_save:
  pcd_save_en: false
```

无人机放在 P0 并保持静止。终端 1：

```bash
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=odometry_pose_velocity px4_output_enabled:=false
```

启动后继续静止 `10~15s`，等待 IMU 初始化和 `/Odometry` 稳定。

终端 2：

```bash
mkdir -p /home/cwkj/fast_lio_global_ws/mapping_bags
rosbag record --lz4 -O /home/cwkj/fast_lio_global_ws/mapping_bags/competition_field_v1_mapping_raw.bag /livox/lidar /livox/imu
```

### 3.3 建图移动方法

1. IMU 初始化完成后再托起无人机或稳定平台。
2. 雷达高度建议保持约 `0.8~1.2m`。
3. 移动速度先控制在 `0.3m/s` 以下。
4. 平缓转向，不要快速晃动、急停或快速升降。
5. 沿场地边缘一圈，再走内部通道。
6. 从多个方向观察 A、B、D 固定结构和周边墙体。
7. C 区内部没有随机树，但要保留周围固定墙体或围栏。
8. 最后回到 P0，观察是否出现明显累计漂移。

FAST-LIO 本身没有回环优化。回到 P0 只能帮助检查漂移，不会自动修正已经生成的地图。

完成后先停止录包并等待 bag 索引写完，再停止硬件链路。

### 3.4 离线生成 PCD

临时修改：

```text
/home/cwkj/fast_lio2_ws/src/FAST_LIO/config/mid360.yaml
```

设置：

```yaml
pcd_save:
  pcd_save_en: true
  interval: -1
```

终端 1：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

终端 2：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash --extend
rosparam set /use_sim_time false
roslaunch --sigint-timeout=300 --sigterm-timeout=300 fast_lio mapping_mid360.launch rviz:=false
```

终端 3：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
rosbag play -r 0.5 /home/cwkj/fast_lio_global_ws/mapping_bags/competition_field_v1_mapping_raw.bag --topics /livox/lidar /livox/imu
```

回放结束后等待约 `5s`，再在 FAST-LIO 终端按 `Ctrl+C`。必须看到类似信息：

```text
current scan saved to .../PCD/scans.pcd
```

然后立即把 `mid360.yaml` 改回：

```yaml
pcd_save:
  pcd_save_en: false
```

## 4. 固化地图版本

以下示例统一使用：

```bash
MAP_ID=competition_field_v1
MAP_DIR=/home/cwkj/fast_lio_global_ws/maps/$MAP_ID
```

复制地图：

```bash
mkdir -p "$MAP_DIR"
cp /home/cwkj/fast_lio2_ws/src/FAST_LIO/PCD/scans.pcd "$MAP_DIR/$MAP_ID.pcd"
```

可视化检查：

```bash
pcl_viewer "$MAP_DIR/$MAP_ID.pcd"
```

至少检查：

- 墙体、立柱和门框没有明显双层；
- 地图没有严重弯曲或局部拉伸；
- 返回 P0 后没有明显重影；
- A/B/D 固定结构完整；
- 没有人员和临时物体；
- C 区没有随机树。

如果需要清理 PCD，必须先清理，再生成 metadata。PCD 一旦用于录点就不允许继续修改。

重新生成或修改 PCD 时创建新版本，例如 `competition_field_v2`。不能修改 PCD 后仍沿用旧 SHA256 和旧航点。

### 4.1 生成 metadata

```bash
cd /home/cwkj/fast_lio_global_ws
./create_map_metadata.sh "$MAP_DIR/$MAP_ID.pcd" "$MAP_DIR/$MAP_ID.metadata.yaml" "$MAP_ID" P0_takeoff_center_nose_along_map_x
```

metadata 保存地图 ID、PCD SHA256、单位、frame 和原点说明。脚本拒绝覆盖已有 metadata，这是为了防止地图和航点身份混用。

### 4.2 创建地图专用定位配置

```bash
cp /home/cwkj/fast_lio_global_ws/src/fast_lio_global_localization/config/competition_map.yaml "$MAP_DIR/$MAP_ID.yaml"
```

编辑 `$MAP_DIR/$MAP_ID.yaml`，至少确认：

```yaml
calibration:
  enabled: false

map:
  expected_id: competition_field_v1(学校里的话可以是school_field_v1)

initial:
  x: 0.0
  y: 0.0
  z: 0.0
  yaw_deg: 0.0
```

如果建图和运行都准确从 P0 启动，`map -> camera_init` 初值应接近零。

根据真实 C 区范围填写 `map/exclusion_boxes`，只排除随机树可能出现的内部区域。不要排除固定围栏、墙体或其他定位结构。

## 5. 阶段一验收：影子定位

本阶段拆桨，且不向 PX4 输出新 ODOMETRY。

### 5.1 启动 FAST-LIO

把无人机放回 P0，保持静止。终端 1：

```bash
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=odometry_pose_velocity px4_output_enabled:=false
```

### 5.2 启动影子定位

终端 2：

```bash
cd /home/cwkj/fast_lio_global_ws
MAP_ID=competition_field_v1
MAP_DIR=/home/cwkj/fast_lio_global_ws/maps/$MAP_ID
./run_shadow_localization.sh "$MAP_DIR/$MAP_ID.pcd" "$MAP_DIR/$MAP_ID.metadata.yaml" "$MAP_ID" "$MAP_DIR/$MAP_ID.yaml"
```

等待全局定位稳定，然后检查：

```bash
rostopic echo -n 1 /global_localization/status
rostopic echo -n 1 /global_localization/global_pose
```

至少确认：

```text
state: TRACKING
global_pose_valid: true
map_id: competition_field_v1(这个要改)
shadow_mode: true
output_frame: map
```

不能出现持续 `DEGRADED`、错误重定位或明显位置跳变。

### 5.3 验证同一次启动内的重复性

在 P0、场地中部、最远点、B 观察点、D 门中心和降落点制作可重复的物理标记。固定无人机机体中心、高度和机头方向。

终端 3 每个终端只 source 一次：

```bash
source /home/cwkj/ego_ws_liuxin/devel/setup.bash
```

在同一个物理点连续往返三次，例如：

```bash
rosrun ego_bringup record_map_waypoint.py D1_TEST_RUN1 --map-id competition_field_v1
rosrun ego_bringup record_map_waypoint.py D1_TEST_RUN2 --map-id competition_field_v1
rosrun ego_bringup record_map_waypoint.py D1_TEST_RUN3 --map-id competition_field_v1
```

脚本默认采集 `5s`，输出平均后的 `x/y/z/yaw_deg`，同时拒绝定位退化和放置不稳定的数据。正式比较不要使用单帧 `rostopic echo -n 1`。

### 5.4 验证完全重启后的重复性

1. 关闭影子定位。
2. 关闭硬件链路，让 FAST-LIO 完全退出。
3. 把无人机重新准确放回 P0。
4. 重新启动终端 1 和终端 2。
5. 等待 `TRACKING + global_pose_valid=true`。
6. 再移动到相同检查点记录结果。

至少完成三次冷启动。建议判据：

```text
普通 A/B/C 航点：XY 重复误差 <= 5cm
D 区门中心：XY 重复误差尽量 <= 2~3cm
D 区航向重复误差：尽量 <= 1deg
```

必须在场地多个位置验证。只在 P0 或单个点重复一致，不能证明整张地图都可用。

## 6. 录制 A/B/C/D 航点

影子定位保持运行。把无人机稳定放在目标物理位置，然后去录点指令.md执行命令。

A区一共3个点，分别是起点，墙与柱子之间的点，以及A区出口。高度无要求
B区一共6个点，第一个是A区出口（也就是B区入口），第二个是左边墙的边，第三个是第一个图片识别位置，第四个是下边墙的边，第五个是第二个图片识别位置，第六个是B区出口（c区入口）。高度有限制，而且目前未知。
C区只有2个点，一个C区入口，一个C区出口。高度没有具体限制，不太高不太低就行。
D区先搞穿圈的，是4个点，第一个是正对圈的位置，第二个是圈的中心，第三个是圈后，第四个是降落点。高度有限制。
一共就这么多点，你看是否合理？如果合理的话，把每个点的合适的录点指令给我
`1.40m` 只是示例。C 区不要求固定为 `1.35m`，但 EGO 必须收到明确的目标高度。当前完整任务默认允许 `0.75~1.75m`，同时必须满足比赛不高于 `2m` 的要求。

如果无人机已经放在计划飞行的真实高度，则不使用 `--z`，直接记录实测 map `z`。

### 6.1 航点组织建议

- A 区：用入口、约束通道和出口点表达固定路线。
- B 区：设置 `B_VIEW`，到点停稳、对准航向并触发识别。
- C 区：至少设置 `C_ENTRY` 和 `C_EXIT`，两点之间由 EGO 根据随机树实时避障。
- D 区：每个门至少设置 `BEFORE -> CENTER -> AFTER` 三点。
- 最后设置降落点，并使用 `action: land`。

D 区不能只记录门中心。三点应共线，CENTER 使用 `pass_through`，防止无人机停在门框中央。

### 6.2 创建地图专用航点文件

```bash
MAP_ID=competition_field_v1
MAP_DIR=/home/cwkj/fast_lio_global_ws/maps/$MAP_ID
cp /home/cwkj/ego_ws_liuxin/src/ego/ego_bringup/config/competition_waypoints.yaml "$MAP_DIR/${MAP_ID}_waypoints.yaml"
```

从 metadata 复制地图 ID 和完整的 64 位 SHA256：

```yaml
mission_enabled: false
map_id: competition_field_v1
pcd_sha256: "metadata中的64位pcd_sha256"
frame_id: map

waypoints:
  - name: A_ENTRY
    x: 1.20
    y: 0.50
    z: 1.35
    yaw_deg: 0.0

  - name: B_VIEW
    x: 4.20
    y: 2.10
    z: 1.35
    yaw_deg: 90.0
    action: recognize

  - name: D1_CENTER
    x: 9.50
    y: 7.20
    z: 1.30
    yaw_deg: 0.0
    behavior: pass_through
    hold_entry_yaw: true
    switch_radius: 0.10
    pass_through_speed: 0.12
    pass_through_lateral_tolerance: 0.08

  - name: LAND_TOP
    x: 12.00
    y: 9.00
    z: 1.20
    yaw_deg: 0.0
    action: land
```

上面的坐标只是格式示例，禁止直接用于实飞。

普通航点可以不写容差，默认值是：

```text
tolerance_xy = 0.15m
tolerance_z = 0.12m
settle_time = 0.5s
timeout = 45s
action = none
```

必须满足：

- 航点名称不重复；
- 最后一个航点必须是 `action: land`；
- `pass_through` 不能同时执行识别或降落；
- 所有 `z` 在 `0.75~1.75m` 内；
- D 区 BEFORE/CENTER/AFTER 顺序和方向正确；
- B 区识别节点能够响应本次触发并发布新结果；
- PCD、metadata、定位配置和航点文件使用同一个地图版本。

此时仍保持：

```yaml
mission_enabled: false
```

## 7. 阶段二验收：地面走完整路线

仍然拆桨，使用影子定位，把无人机按真实 A/B/C/D 路线手持走一遍。

观察1次无人机在PCD地图中的位置：
```bash
rostopic echo -n 1 /global_localization/global_pose/pose/position
rostopic echo /global_localization/status
```

重点检查：

- 全路线没有错误重定位和大幅跳变；
- 最远点仍有 `global_pose_valid=true`；
- C 区放入比赛可能出现的随机树后，定位不会被明显拉偏；
- 从不同方向到达 D 门中心，记录坐标仍重复；
- 每个航点的物理位置、顺序、航向和高度填写正确。

这一步只验证定位和航点，不启动 `run_full_course_mission.sh`，因为正式任务脚本会请求 OFFBOARD 和解锁。

## 8. 阶段三验收：分区低风险实飞

第一次装桨后不能直接飞完整 A/B/C/D。每次制作一个独立的分段航点文件，且最后都设置安全降落点。

推荐顺序：

1. 起飞 -> 附近空旷航点 -> 降落。
2. 单独验证 A 区固定通道。
3. 单独验证 B 区到点、航向对准、识别触发和新结果。
4. 单独验证 C_ENTRY -> C_EXIT 随机树避障。
5. 在空旷处用标志物模拟 D 区 BEFORE/CENTER/AFTER。
6. 降低速度后通过真实 D 区门。
7. 串联两个区域。
8. 最后才执行完整路线。

分段实飞前将对应航点文件设置为：

```yaml
mission_enabled: true
```

### 8.1 实飞硬件链路

终端 1：

```bash
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=odometry_pose_velocity px4_output_enabled:=true body_to_base_verified:=true body_to_base_qx:=0 body_to_base_qy:=0 body_to_base_qz:=0 body_to_base_qw:=1
```

这一步会把 FAST-LIO 位姿和速度发送给 PX4。必须使用已经通过低风险实飞验证的 PX4 EKF 参数，不能在比赛当天盲目修改融合参数或延迟。

### 8.2 记录数据

终端 2：

```bash
cd /home/cwkj/ego_ws_liuxin
./record_c_zone_bag.sh
```

脚本名称仍为 C 区，但已经包含完整任务和全局定位相关话题。

### 8.3 B 区识别节点

航点存在 `action: recognize` 时，必须在任务前启动识别节点。任务管理器会：

```text
到达 B_VIEW
  -> 按 yaw_deg 原地对准
  -> 发布 /course_mission/recognition_trigger
  -> 等待本次触发后的 /course_mission/recognition_result
```

没有新结果时任务会超时，不会把上一次识别结果当成本次结果。

### 8.4 启动分段任务

正式任务会自行启动 formal 全局定位。先关闭独立影子定位，再执行：

```bash
cd /home/cwkj/ego_ws_liuxin
MAP_ID=competition_field_v1
MAP_DIR=/home/cwkj/fast_lio_global_ws/maps/$MAP_ID
./run_full_course_mission.sh "$MAP_DIR/$MAP_ID.pcd" "$MAP_DIR/$MAP_ID.metadata.yaml" "$MAP_ID" "$MAP_DIR/$MAP_ID.yaml" "$MAP_DIR/${MAP_ID}_waypoints.yaml" control_approved:=true
```

正式控制需要两把许可：

```text
航点文件(competition_waypoints.yaml)：mission_enabled: true
命令行：control_approved:=true
```

缺少任意一个，任务都会在起飞前拒绝运行。

### 8.5 每次分段实飞的通过标准

- 起飞前全局定位身份和状态正确；
- PX4 位置与 FAST-LIO 位置没有明显跳变；
- EGO 路径方向与航点方向一致；
- 飞行跟踪误差和定位重复误差均满足当前区域净空；
- C 区没有钻地、越过高度上限或撞入膨胀障碍；
- D 区实际机体中心通过门中心，不能只看规划曲线；
- 最终能够进入 AUTO.LAND 并解除武装；
- 遥控器模式开关能够切出 OFFBOARD 接管。

定位重复误差不是全部误差。D 区总误差还包括录点放置误差和 PX4/EGO 跟踪误差。

## 9. 正式完整 A/B/C/D 实飞

只有全部分区验收完成后，才使用完整航点文件。

### 9.1 放飞前检查

- PCD 保存已经关闭；
- 无人机准确放在 P0，机头方向正确；
- PCD、metadata、定位 YAML、航点 YAML 的地图 ID 和 SHA256 一致；
- `calibration.enabled=false`；
- C 区静态 PCD 中没有随机树，排除框范围正确；
- 航点 YAML 已复核顺序、高度、航向和最终 `action: land`；
- B 区识别节点已经启动并完成地面触发测试；
- PX4 外部位置和速度融合参数保持已验证版本；
- 遥控器模式开关和人工接管已经验证；
- 电池、电机、桨叶、雷达、线缆和网络状态正常；
- 已开始录包；
- 场地内无人。

### 9.2 唯一启动顺序

1. 把无人机放在 P0 并保持静止。
2. 启动硬件链路，等待 FAST-LIO 初始化完成。
3. 启动录包。
4. 启动 B 区识别节点。
5. 确认没有残留影子定位节点。
6. 启动完整任务。
7. 保持遥控器模式开关可随时切出 OFFBOARD。

完整任务命令与分段任务相同，只是航点文件换成完整路线文件：

```bash
cd /home/cwkj/ego_ws_liuxin
MAP_ID=competition_field_v1
MAP_DIR=/home/cwkj/fast_lio_global_ws/maps/$MAP_ID
./run_full_course_mission.sh "$MAP_DIR/$MAP_ID.pcd" "$MAP_DIR/$MAP_ID.metadata.yaml" "$MAP_ID" "$MAP_DIR/$MAP_ID.yaml" "$MAP_DIR/${MAP_ID}_waypoints.yaml" control_approved:=true
```

### 9.3 正常状态流程

```text
WAIT_READY
  -> TAKEOFF
  -> ADAPTER_HANDOVER
  -> LOAD_WAYPOINT
  -> SEND_GOAL
  -> FLYING
  -> RUN_ACTION（需要识别或航向对准时）
  -> 下一个航点
  -> LAND
  -> DONE
```

观察：

```bash
rostopic echo /course_mission_manager/state
rostopic echo /course_mission_manager/current_waypoint
rostopic echo /course_mission_manager/failed
rostopic echo /global_localization/status
```

### 9.4 异常状态和人工接管

- `PAUSE_HOLD`：全局定位短时失效，保持悬停，满足恢复条件后可继续。
- `SENSOR_FAULT_HOLD`：定位 epoch、里程计、速度或点云故障，不自动恢复，应人工接管。
- `FAILED`：任务逻辑失败，仍在 OFFBOARD 时持续发送有效悬停点。
- `ABORT`：遥控器切出 OFFBOARD，永久停止本次 EGO 输出。
- `LAND`：到达最终点后停止 EGO 并请求 AUTO.LAND。

人工接管依靠遥控器模式开关切出 OFFBOARD，例如切到已经验证的 POSCTL。不要把“拨动摇杆”当作一定能够退出 OFFBOARD；必须使用并提前验证模式通道。

出现以下任一情况应立即接管：

- 位置或航向突然跳变；
- 飞机明显偏离 EGO 路径；
- 障碍点云或定位停止更新；
- 高度接近规则或软件边界；
- D 区对门方向不正确；
- 状态进入 `SENSOR_FAULT_HOLD` 或持续 `FAILED`；
- 现场出现人员或其他不可控风险。

## 10. 任务结束和数据保存

任务到达 `DONE` 且无人机解除武装后：

1. 在完整任务终端按 `Ctrl+C`。
2. 在录包终端按 `Ctrl+C`，等待 bag 索引写完。
3. 最后停止硬件链路。
4. 保存对应 PX4 ULog。

终端日志：

```text
/home/cwkj/ego_ws_liuxin/flight_logs/full_course_terminal_时间.log
```

ROS bag：

```text
/home/cwkj/ego_ws_liuxin/rosbags/c_zone_时间.bag
```

每次实飞至少保留：

- 完整任务终端日志；
- 对应 ROS bag；
- 对应 PX4 ULog；
- 当次 PCD、metadata、定位配置和航点 YAML；
- 当次实际场地布置和参数记录。

## 11. 最终放飞门槛

以下任一项未通过，都不应执行完整路线：

- [ ] P0 可以重复放置，冷启动至少成功三次；
- [ ] 多个检查点的全局定位重复性通过；
- [ ] 整条路线手持影子验证无错误重定位；
- [ ] A 区分段实飞通过；
- [ ] B 区识别动作和超时逻辑通过；
- [ ] C 区随机树避障分段实飞通过；
- [ ] D 区模拟门和真实门低速实飞通过；
- [ ] 最终 AUTO.LAND 通过；
- [ ] 所有地图文件身份完全一致；
- [ ] PX4 外部速度融合和飞行跟踪已验证；
- [ ] 遥控器切出 OFFBOARD 接管已验证；
- [ ] 正式任务开始前已经录包。
