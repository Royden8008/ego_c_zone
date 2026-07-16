# ego_ws_liuxin — 三维雷达 EGO 路径规划工作空间

基于 **激光雷达（3D LiDAR）** 的 EGO-Planner 自主无人机规划与实飞工作空间。

与原版基于深度相机的 EGO-Planner 不同，本工作空间使用 **Livox MID360 激光雷达 + Fast-LIO 里程计** 作为感知与定位来源，因为egoplanner需要的只是地图和里程计信息，你只要能提供这两个，你的slam是什么形式都可以。
通过 `ego_bringup` 一键组织起 **建图定位 → 轨迹规划 → 飞控接管 → 起飞/降落** 的完整实飞流程，同时保留了仿真环境用于离线验证。

> 参考文档：[三维雷达——ego 路径规划 · 超维空间科技](https://cwkj-tech.yuque.com/bsge84/s2/smgwzgwhxzn0sih7)

---

## 1. 系统概述

```
              ┌────────────┐   /cloud_registered (点云)
  Livox MID360│  Fast-LIO  │──────────────┐
   ─────────▶│ (建图/里程) │   /Odometry  │
              └────────────┘──────┐        ▼
                                  │   ┌──────────────┐  /pos_cmd  ┌──────────┐
                                  └─▶│ ego_planner  │──────────▶ │ px4ctrl │──▶ PX4 (OFFBOARD)
                                      │ (轨迹规划)    │            │ (飞控桥) │
                                      └──────────────┘            └──────────┘
                                            ▲
                                      RViz 2D Nav Goal / 目标点
```

核心数据流：

- **感知 / 定位**：Livox MID360 → Fast-LIO 输出 `/Odometry`（位姿）与 `/cloud_registered`（配准点云）。
- **规划**：`ego_planner` 订阅里程计与点云，基于 B 样条做实时轨迹优化与重规划，输出位置指令 `/pos_cmd`。
- **控制**：`px4ctrl` 通过 MAVROS 把位置指令转成 PX4 的 OFFBOARD 控制命令，并管理解锁、起飞、降落。

---

## 2. 工作空间结构

```
ego_ws_liuxin/
├── build/              # catkin 编译产物（自动生成）
├── devel/              # catkin 开发空间（自动生成）
├── ego_src.zip         # 源码打包备份
└── src/
    ├── CMakeLists.txt
    └── ego/
        ├── ego_bringup/            # ★ 实飞一键启动包（本工作空间核心）
        │   └── launch/
        │       ├── ego_lidar.launch    # 启动 PX4/MAVROS + Livox + Fast-LIO + lidar_to_mavros
        │       ├── ego_planner.launch  # 启动 ego_planner 实飞规划
        │       ├── ego_ctrl.launch     # 启动 px4ctrl 飞控接管
        │       ├── ego_takeoff.launch  # 发送起飞指令
        │       └── ego_land.launch     # 发送降落指令
        │
        ├── planner/                # 轨迹规划模块
        │   ├── plan_manage/        # 规划主 FSM、管理器、轨迹服务器、launch/参数
        │   ├── plan_env/           # 栅格地图、碰撞检测、距离场
        │   ├── path_searching/     # A* 路径搜索
        │   ├── bspline_opt/        # B 样条轨迹优化
        │   ├── traj_utils/         # 轨迹工具与 ROS 消息定义
        │   ├── drone_detect/       # 多机检测（深度图）
        │   └── rosmsg_tcp_bridge/  # 多机 TCP 通信桥
        │
        ├── uav_simulator/          # 仿真环境（离线验证用）
        │   ├── so3_quadrotor_simulator/  # 四旋翼动力学仿真
        │   ├── so3_control/        # SO(3) 姿态控制器
        │   ├── local_sensing/      # 模拟深度相机/点云渲染
        │   ├── map_generator/      # 随机地图生成
        │   ├── mockamap/           # 模拟地图服务
        │   ├── fake_drone/         # 测试用假无人机
        │   └── odom_visualization/ # 里程计可视化
        │
        └── realflight_modules/     # 实飞底层模块
            ├── px4ctrl/            # PX4 飞控接口（解锁/OFFBOARD/起降/推力标定）
            └── realsense-ros/      # RealSense 相机驱动（可选）
```

> 详细的算法模块说明见 `src/ego/README.md`。

---

## 3. 环境与依赖

### 基础环境

- Ubuntu 18.04 / 20.04
- ROS Melodic / Noetic
- catkin 编译系统
- Eigen3、PCL、OpenCV

### 实飞外部依赖（需另行安装到本工作空间或系统中）

本工作空间的 `ego_lidar.launch` 依赖以下 **外部 ROS 包**，请确认已安装并可被 `roslaunch` 找到：

| 包 | 作用 |
|----|------|
| `mavros` | 与 PX4 飞控通信（`px4.launch`） |
| `livox_ros_driver2` | Livox MID360 激光雷达驱动（`msg_MID360.launch`） |
| `fast_lio` | 激光雷达里程计与建图（`mapping_mid360.launch`，输出 `/Odometry`、`/cloud_registered`） |
| `lidar_to_mavros` | 把 LiDAR 里程计回灌给 PX4（视觉/雷达定位融合） |
| `quadrotor_msgs` | `px4ctrl` 起降指令消息类型 |

> 这些包不在 `src/ego` 内，需放入同一工作空间的 `src/` 下一起编译，或来自已 source 的其它工作空间。

---

## 4. 编译

```bash
cd ~/ego_ws_liuxin
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

> 建议把 `source ~/ego_ws_liuxin/devel/setup.bash` 写入 `~/.bashrc`，并确保上述外部依赖包也已 source。

---

## 5. 实飞流程（LiDAR）

实飞时按以下顺序、**分终端** 启动（每个终端先 `source devel/setup.bash`）：

```bash
# ① 启动 PX4/MAVROS + Livox 雷达 + Fast-LIO 建图定位 + lidar_to_mavros
roslaunch ego_bringup ego_lidar.launch

# ② 启动 EGO 规划器（实飞参数）
roslaunch ego_bringup ego_planner.launch

# ③ 启动 px4ctrl 飞控接管（进入 OFFBOARD 前的指令通道）
roslaunch ego_bringup ego_ctrl.launch

# ④ 一键起飞
roslaunch ego_bringup ego_takeoff.launch

# ⑤ 在 RViz 中用 “2D Nav Goal” 给定目标点，无人机自主规划飞行

# ⑥ 任务结束，一键降落
roslaunch ego_bringup ego_land.launch
```

起降指令本质是向 `/px4ctrl/takeoff_land` 发布 `quadrotor_msgs/TakeoffLand`（`1`=起飞，`2`=降落）。

> ⚠️ 实飞安全：首飞务必空旷场地、桨叶安全、遥控器随时可接管；确认 Fast-LIO 里程计 `/Odometry` 已收敛、PX4 已切到可 OFFBOARD 状态后再起飞。

---

## 6. 仿真运行（离线验证）

无需雷达硬件，使用内置四旋翼仿真器：

```bash
source devel/setup.bash
roslaunch ego_planner run_in_sim.launch
```

启动后在 RViz 用 **2D Nav Goal** 设定目标点即可观察规划。其它参数档：

```bash
roslaunch ego_planner run_in_exp.launch        # 实验参数
roslaunch ego_planner run_in_exp_half.launch   # 半速参数
```

---

## 7. 主要 ROS 话题

### 规划器订阅

| 话题 | 说明 |
|------|------|
| `/Odometry` | Fast-LIO 输出的里程计（实飞定位来源） |
| `/cloud_registered` | Fast-LIO 配准后的点云（避障地图来源） |
| `/move_base_simple/goal` | RViz 目标点 |

### 规划器发布

| 话题 | 说明 |
|------|------|
| `/drone_0_planning/pos_cmd` | 发给 `px4ctrl` 的位置指令 |
| `/drone_0_planning/bspline` | B 样条轨迹 |
| `/drone_0_planning/trajectory` / `/path` | 轨迹与路径可视化 |

### 起降控制

| 话题 | 说明 |
|------|------|
| `/px4ctrl/takeoff_land` | 起飞(1)/降落(2) 指令 |

---

## 8. 关键参数

实飞规划参数位于 `src/ego/planner/plan_manage/launch/`：

- `run_in_exp.launch`：实飞顶层 launch，关键参数：
  - `odom_topic = /Odometry`
  - `cloud_topic = /cloud_registered`（LiDAR 点云）
  - `map_size_x/y/z`：真实世界规划范围（默认 30×30×1.2 m）
  - `drone_id`：单机为 `0`，多机依次 `1,2,...`
- `advanced_param_exp.xml`：速度/加速度上限、规划视野、栅格分辨率、膨胀半径等。

飞控参数位于 `src/ego/realflight_modules/px4ctrl/config/`（控制增益、推力模型，需按机型标定，可用 `thrust_calibrate.launch`）。

---

## 9. 常见问题

- **规划器不动 / 不规划**：检查 `/Odometry` 与 `/cloud_registered` 是否有数据（`rostopic hz`），里程计是否收敛。
- **无法进入 OFFBOARD / 不解锁**：检查 MAVROS 连接、`px4ctrl` 是否在运行、遥控器档位与 PX4 参数。
- **撞障碍**：降低 `max_vel/max_acc`、增大膨胀半径与 `planning_horizon`，确认点云无明显畸变/延迟。
- **找不到 `livox_ros_driver2` / `fast_lio` / `lidar_to_mavros`**：这些是外部依赖，确认已编译并 source。

---


- 原始 EGO-Planner：浙江大学 FAST-Lab
- 本工作空间：在 EGO-Planner 基础上集成 Livox MID360 + Fast-LIO 的三维雷达实飞方案
