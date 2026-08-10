# FAST-LIO Global Localization Shadow Workspace

该工作空间为当前已实飞FAST-LIO链路增加独立的静态地图定位实验节点。它不修改现有FAST-LIO、EGO、MAVROS桥、任务总控或PX4参数。

## 安全边界

默认配置为：

```text
shadow_mode = true
control_approved = false
publish_tf = false
publish_aligned_cloud = false
processing_rate = 1Hz
```

节点只订阅：

```text
/Odometry
/cloud_registered_body
```

旧bag如果只记录了`/cloud_registered`，可把`cloud_topic`设为`/cloud_registered`、`cloud_frame`设为`camera_init`。节点会使用同时间戳odom把点云转换回body后再执行相同配准流程。

节点不会发布`/Odometry`、MAVROS setpoint或PX4外部里程计，也不会修改EGO轨迹。影子模式即使错误匹配，也只能产生诊断候选话题。

完整赛道正式任务会显式覆盖为`shadow_mode=false`，同时要求`control_approved=true`。节点禁止`shadow_mode=true`和`control_approved=true`同时出现，并把两项状态发布到诊断话题；任务管理器只有在自身许可和定位节点许可都成立时才允许起飞。全局定位节点本身仍不发布飞控指令。

获得有效地图修正后，节点以odom频率发布只读的无人机全局位姿：

```text
/global_localization/global_pose  geometry_msgs/PoseStamped，map -> body
/global_localization/accepted_transform  geometry_msgs/TransformStamped，map -> camera_init
```

该位姿由`T_map_body = T_map_camera_init * T_camera_init_body`计算。地图修正超过
`output/global_pose_max_correction_age`未更新时停止发布，默认5秒。该话题仅供显示、
记录和精度检查，不连接PX4或EGO。`accepted_transform`只发布质量门正式接受的修正，
不会发布raw候选；完整赛道任务管理器可以显式订阅它换算map航点，但全局定位节点本身
仍不发布控制指令或TF。

## 算法

- 优先使用点云与odom完全相同的时间戳；
- 找不到相同时间戳时，平移线性插值、姿态四元数SLERP；
- 禁止时间外推；
- 地图路径为空、PCD为空或frame错误时拒绝运行；
- 强制读取独立地图元数据，并校验地图ID、SHA256、坐标系、单位、重力对齐声明和原点说明；
- 粗细两级点到平面匹配；
- 在线只优化`x/y/z/yaw`，不修改roll/pitch；
- 线状邻域不会作为平面参与优化；
- 使用Hessian特征值检查几何退化，并从Hessian逆矩阵估计4自由度协方差；
- 首次定位需要连续多帧一致，进入跟踪后每个合格结果都可更新；
- odom时间回退、位姿跳变、frame变化或断流恢复时立即清除旧全局变换；
- C区可通过静态地图排除框删除随机障碍物。

未收敛的配准只发布诊断状态，不发布候选位姿。已收敛但被质量门拒绝的结果仍会作为raw候选发布，供离线分析，但不会更新`accepted_pose`或TF。状态话题会区分：

```text
INITIALIZING  首次定位连续一致性检查中
TRACKING      本帧已更新有效全局变换
DEGRADED      本帧失败，保留最后有效变换但不当作新数据
FROZEN        尚未获得有效全局变换
RESETTING     FAST-LIO坐标原点或输入时间线发生变化
```

## 编译

```bash
cd /home/cwkj/fast_lio_global_ws
env -i HOME="$HOME" USER="$USER" \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  bash --noprofile --norc -c \
  'source /opt/ros/noetic/setup.bash && catkin_make --force-cmake -DCMAKE_BUILD_TYPE=Release'
```

该方式避免把其他ROS工作空间写入本工作空间的overlay配置。

## 地图元数据

每个PCD必须有独立sidecar YAML。地图定稿后生成一次：

```bash
cd /home/cwkj/fast_lio_global_ws
./create_map_metadata.sh \
  /absolute/path/to/competition_map.pcd \
  /absolute/path/to/competition_map.metadata.yaml \
  competition_2026_v1 \
  field_southwest_floor
```

脚本只计算文件哈希并写入声明。运行前仍需人工确认地图确实以米为单位、Z轴重力对齐，并且原点说明准确。PCD发生任何修改后哈希都会变化，必须审查地图并重新生成元数据。

## 离线回放

必须先准备清理后的PCD地图，并设置准确的初始`T_map_camera_init`。离线bag需要使用ROS时钟：

```bash
rosparam set use_sim_time true
roslaunch fast_lio_global_localization shadow_localization.launch \
  map_path:=/absolute/path/to/competition_map.pcd \
  map_metadata_path:=/absolute/path/to/competition_map.metadata.yaml \
  expected_map_id:=competition_2026_v1 \
  enforce_input_age:=true
```

也可以使用包装脚本：

```bash
./run_shadow_localization.sh \
  /absolute/path/to/competition_map.pcd \
  /absolute/path/to/competition_map.metadata.yaml \
  competition_2026_v1
```

`EXPECTED_MAP_ID`必须由操作者显式提供，包装脚本不会从metadata自动信任地图自报的ID。

另一个终端播放：

```bash
rosbag play --clock your_flight.bag
```

诊断话题：

```bash
rostopic echo /global_localization/status
```

快速查看无人机在PCD地图中的位置：

```bash
rostopic echo -n 1 /global_localization/global_pose/pose/position
```

查看任务换算航点所使用的正式`map -> camera_init`修正：

```bash
rostopic echo -n 1 /global_localization/accepted_transform
```

## 当前限制

- 当前版本依赖固定起飞点提供有限误差的初始全局位姿，不是任意位置全局搜索；
- 配准阈值是保守初始值，必须用实际比赛地图和bag重新标定；
- 默认影子模式不发布TF，但会发布只读的正式`accepted_transform`话题；
- 正式控制许可默认关闭；完整任务必须同时通过航点文件和命令行安全许可；
- `gravity_aligned`和原点说明属于人工确认的地图声明，SHA256只能证明PCD文件未被替换；
- 全赛道管理器已具备消费该只读修正的接口，但必须先完成地图、航点和整场影子定位验收；
- D区细门杆检测需要独立的高分辨率局部几何节点。

## 原硬件启动方式

原硬件链路保持不变：

```bash
cd /home/cwkj/ego_ws_liuxin
./start_hardware_bringup.sh px4_input_mode:=odometry_pose_velocity px4_output_enabled:=true body_to_base_verified:=true body_to_base_qx:=0 body_to_base_qy:=0 body_to_base_qz:=0 body_to_base_qw:=1
```

没有经过离线和影子实飞验证前，不要关闭shadow模式，不要启用TF发布。
