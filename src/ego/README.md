# EGO: 高效几何优化自主无人机规划系统

一个完整的自主无人机规划和控制系统，支持仿真和实飞。该系统提供轨迹规划、障碍物避免和飞行控制功能。

## 系统概述

EGO 是一个基于 ROS 的模块化系统，专为自主无人机在复杂环境中的导航而设计。它结合了高效的轨迹优化和实时重规划能力，支持仿真和实飞两种场景。

### 核心特性

- **高效轨迹规划**：基于B样条的轨迹优化和实时重规划
- **障碍物避免**：使用深度传感器进行动态障碍物检测和避免
- **仿真支持**：完整的仿真环境，包含物理精确的四旋翼动力学
- **实飞就绪**：与PX4自驾仪集成，支持真实飞行
- **模块化架构**：规划、控制和感知模块清晰分离

## 系统架构

```
ego/
├── planner/                    # 轨迹规划模块
│   ├── plan_manage/           # 主规划FSM和管理器
│   ├── plan_env/              # 环境表示和碰撞检测
│   ├── path_searching/        # A*路径搜索
│   ├── bspline_opt/           # B样条轨迹优化
│   ├── traj_utils/            # 轨迹工具和消息定义
│   ├── drone_detect/          # 从深度图像检测无人机
│   └── rosmsg_tcp_bridge/     # TCP通信桥接
├── uav_simulator/             # 仿真环境
│   ├── so3_quadrotor_simulator/  # 物理四旋翼仿真器
│   ├── so3_control/           # SO(3)姿态控制器
│   ├── local_sensing/         # 模拟深度传感器和点云渲染
│   ├── map_generator/         # 随机地图生成
│   ├── fake_drone/            # 测试用假无人机
│   ├── mockamap/              # 模拟地图服务器
│   └── odom_visualization/    # 里程计可视化
├── realflight_modules/        # 实飞支持模块
│   ├── px4ctrl/               # PX4飞控接口
│   └── realsense-ros/         # RealSense相机驱动
└── ego_bringup/               # 启动配置
```

## 模块说明

### 规划模块 (`planner/`)

#### plan_manage - 规划管理
- **ego_replan_fsm.cpp**: 重规划的有限状态机
- **planner_manager.cpp**: 管理规划模块和轨迹生成
- **traj_server.cpp**: 发布轨迹命令到控制器

#### plan_env - 环境表示
- 使用体素网格表示环境
- 碰撞检测和距离场计算
- 障碍物膨胀以确保安全裕度

#### path_searching - 路径搜索
- A*算法生成初始路径
- 为优化提供粗轨迹

#### bspline_opt - B样条优化
- B样条轨迹优化
- 强制执行动力学约束（速度、加速度、加加速度）
- 通过梯度优化实现碰撞避免

#### traj_utils - 轨迹工具
- 轨迹数据结构和工具函数
- ROS消息定义

#### drone_detect - 无人机检测
- 从深度图像检测其他无人机
- 估计无人机位姿
- 从深度图中移除动态障碍物

### 仿真模块 (`uav_simulator/`)

#### so3_quadrotor_simulator - 四旋翼仿真
- 物理精确的四旋翼动力学
- SO(3)姿态表示
- 逼真的电机和空气动力学模型

#### so3_control - 姿态控制
- SO(3)姿态控制器
- 将期望加速度转换为电机命令
- 级联控制架构

#### local_sensing - 本地感知
- 模拟深度相机（RealSense D435）
- 从环境渲染点云
- 提供相机位姿和内参

#### map_generator - 地图生成
- 程序化生成随机障碍物地图
- 可配置的地图大小和障碍物密度

### 实飞模块 (`realflight_modules/`)

#### px4ctrl - PX4控制
- 通过MAVROS与PX4通信
- 处理解锁、模式切换和命令发送
- 推力标定工具

#### realsense-ros - RealSense驱动
- RealSense相机驱动程序
- 支持D435、D415、T265型号
- 提供深度、RGB和IMU数据

## 快速开始

### 环境要求

- ROS (Melodic/Noetic)
- Catkin编译系统
- Eigen3、OpenCV、PCL库
- MAVROS (实飞时需要)

### 编译

```bash
cd ~/ego_ws
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### 运行仿真

#### 基础仿真
```bash
roslaunch ego_planner run_in_sim.launch
```

启动以下模块：
- 四旋翼仿真器
- 本地感知（深度相机仿真）
- 地图生成器
- 规划系统
- RViz可视化

#### 实验参数
```bash
roslaunch ego_planner run_in_exp.launch
```

#### 半速参数
```bash
roslaunch ego_planner run_in_exp_half.launch
```

### 使用方法

1. **设置目标**：使用RViz的"2D Nav Goal"工具设置目标位置
2. **监控规划**：实时观看轨迹生成过程
3. **调整参数**：编辑`advanced_param.xml`进行参数调优

## 配置说明

### 主要参数 (`advanced_param.xml`)

```xml
<!-- 规划参数 -->
<param name="manager/max_vel" value="0.5" />        <!-- 最大速度 (m/s) -->
<param name="manager/max_acc" value="0.5" />        <!-- 最大加速度 (m/s²) -->
<param name="manager/planning_horizon" value="5.0" /> <!-- 规划视野 (m) -->

<!-- 环境参数 -->
<param name="grid_map/resolution" value="0.1" />    <!-- 体素大小 (m) -->
<param name="grid_map/local_update_range" value="5.5" /> <!-- 更新范围 (m) -->

<!-- 传感器参数 -->
<param name="depth_filter/use_depth_filter" value="true" />
<param name="depth_filter/depth_filter_tolerance" value="0.15" />
```

### 相机内参

在`local_sensing/params/camera.yaml`中配置：
```yaml
camera_matrix:
  fx: 387.229248046875
  fy: 387.229248046875
  cx: 321.04638671875
  cy: 243.44969177246094
```

## ROS话题

### 订阅话题

- `/odom`: 来自仿真器或真实无人机的里程计
- `/cloud`: 来自深度传感器的点云
- `/move_base_simple/goal`: 来自RViz的目标位置

### 发布话题

- `/drone_0_planning/pos_cmd`: 发送给控制器的位置命令
- `/drone_0_planning/bspline`: B样条轨迹
- `/drone_0_planning/trajectory`: 轨迹可视化
- `/drone_0_planning/path`: 路径可视化

## 可视化

RViz配置文件位于`plan_manage/launch/default.rviz`，包含：
- 轨迹可视化
- 障碍物地图
- 无人机模型
- 传感器视锥
- 规划视野

## 实飞部署

### 硬件配置

1. **飞控**：Pixhawk上的PX4
2. **伴飞计算机**：NVIDIA Jetson或类似设备
3. **传感器**：RealSense D435深度相机
4. **通信**：MAVLink串口/UDP

### 启动实飞

```bash
# 在伴飞计算机上运行
roslaunch ego_planner run_in_exp.launch
```

系统将：
1. 通过MAVROS连接到PX4
2. 解锁无人机
3. 切换到OFFBOARD模式
4. 执行规划的轨迹

## 性能指标

- **规划频率**：10-20 Hz
- **重规划时间**：50-200 ms
- **轨迹视野**：5-10 米
- **最大速度**：0.5-2.0 m/s（可配置）

## 常见问题

### 规划器无法启动
- 检查ROS主节点是否运行：`roscore`
- 验证所有依赖是否安装
- 检查参数加载：`rosparam list | grep ego`

### 与障碍物碰撞
- 增加`manager/planning_horizon`
- 降低`manager/max_vel`和`manager/max_acc`
- 检查深度传感器标定

### 无人机不跟随轨迹
- 验证`px4ctrl/config/`中的控制器增益
- 检查里程计精度
- 确保有足够的计算资源

## 参考资源

- **B样条优化**：自主系统的高效轨迹优化
- **SO(3)控制**：特殊正交群上的姿态控制
- **深度感知**：实时障碍物检测和避免

## 许可证

详见各个包的许可证文件。

## 作者

- 原始EGO规划器：周博宇、高飞（浙江大学）
- 贡献者：见各个包的维护者信息

## 引用

如果您在研究中使用本系统，请引用：

```bibtex
@article{zhou2021ego,
  title={EGO-Planner: An ESDF-free Replanning System for Autonomous Navigation in Unknown Environments},
  author={Zhou, Boyu and Gao, Fei and Wang, Luqi and Liu, Shaojie and Shen, Shaojie},
  journal={IEEE Robotics and Automation Letters},
  year={2021}
}
```

## 支持

遇到问题或有疑问：
1. 查看各个包中的文档
2. 查看启动文件参数说明
3. 启用调试输出：`export ROSCONSOLE_FORMAT='[${severity}] [${time}]: ${message}'`
