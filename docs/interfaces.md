# 接口和迁移说明

## 单机数据流

1. Tello、Gazebo 或外部仿真器发布相机图像、带时间戳的下视距离和飞行状态。
2. [单目节点](../src/mono.cpp) 把选中的图像送给 [MiDaS](../src/midas.cpp)，同时运行 ORB-SLAM3。图像、位姿和稀疏点沿用同一采集时间，深度模型忙时跳过旧帧。两个节点分别链接自己的 C++ 库，系统的 OpenCV 与 cv_bridge 共用一套安装。
3. [建图节点](../scripts/mapper.py) 用 ToF 和单目位姿估计尺度。里程计逐帧独立发布。只有时间戳一致的位姿、稀疏点和相对逆深度才用于生成点云。
4. EGO 读取米制里程计和障碍点云，输出 B 样条控制点。[控制节点](../scripts/planner_ctrl.py) 根据实际位姿和控制点做 20 Hz PD 跟随，发出机体系速度。驱动独立处理指令超时。

## ROS 合约

外部仿真器需要在启动前配置自己的时钟。使用仿真时间时设置 `/use_sim_time=true` 并发布 `/clock`。所有输入共用一个时钟。外部后端自行完成起飞动作，不会调用 Tello 或 Gazebo 服务。

| 方向 | 名称 | 类型和单位 |
| --- | --- | --- |
| 飞行器 → 算法 | `/camera/image_raw` | `sensor_msgs/Image`，RGB8 或 BGR8，`camera_optical`，宽高及内参与 `settings` 一致 |
| 飞行器 → 算法 | `/oafd/range` | `sensor_msgs/Range`，下视，米，有效采集时间及量程 |
| 飞行器 → 算法 | `/oafd/airborne` | `std_msgs/Bool`，起飞完成时为真，落地或降落时为假，建议锁存 |
| 算法 → 飞行器 | `/cmd_vel` | `geometry_msgs/Twist`，机体前、左、上为正，m/s，绕上轴逆时针为正，rad/s |
| 操作者 → 算法 | `/move_base_simple/goal` | `geometry_msgs/PoseStamped`，`world` 坐标系、当前时间。上游 EGO 的单点模式取 XY，巡航高度固定为 1 m |

Gazebo 与 Tello 都提供 `std_srvs/Trigger` 类型的 `/oafd/takeoff` 和 `/oafd/land`，另有控制器服务 `/oafd/stop`。如需在 Gazebo 自己触发起飞，使用 `auto_takeoff:=false` 并等到 `/mono/ready` 与 `/midas/ready` 都为真。`sim_rate` 是自动演示节点的参数。

Tello 单独使用 `tello.launch` 时保留 `/camera/image_raw`、厘米单位的 `/tof`（`std_msgs/Float32`）和 `/message`（`std_msgs/String`）。旧命令只接受 `rc 右 前 上 顺时针` 四个整数通道或 `land`。`control_source:=cmd_vel` 切换到公制速度。当前使用的 RC 通道到速度比例为经验换算，尚未在硬件上标定。手柄入口 `pad_ctrl.launch` 另需安装 `ros-noetic-joy` 和 `ros-noetic-teleop-twist-joy`。

## 从起飞阶段估计公制尺度

[尺度估计器](../src/oafd/scale.py) 先记录爬升期间的下视距离和视觉高度。起飞完成后在同一个 ORB 地图内拟合

```text
h_tof(t) + range_offset = s × z_visual(t) + b
p_world = s × R_level × p_visual + [camera_x, 0, b]
```

`s` 是每个地图单位对应的米数，`b` 允许单目地图在离地后才初始化。`R_level` 使用相机安装角，假定起飞时机身水平。相机位姿和稀疏点使用同一相似变换，机身里程计再扣除随姿态旋转的相机安装偏移。`camera_pitch` 单位为弧度，正值表示下俯。`camera_x` 是相机相对机身中心向前的偏移，`range_offset` 是下视传感器低于机身中心的距离，两者单位均为米。

- 估计器只使用有效且不重复的 ToF 样本。默认同步误差上限 90 ms，至少 8 个内点，高度变化至少 0.20 m。以高度差和视觉位移差的斜率中位数初估，排除离群值后再最小二乘拟合。
- `/oafd/scale` 为零表示还没有可用尺度。锁定后不再把地面起伏解释为尺度变化。进入新地图或结束一次飞行会清除估计。
- 需要近似水平的起飞地面和能够初始化视觉跟踪的垂直位移。如果只有悬停时的一对观测，尺度与高度偏移无法同时辨识。此时保持未就绪，不填入猜测倍率。下视测距无法消除后续单目尺度漂移。
- 仿真机体由 Gazebo 刚体、碰撞、简化速度响应和姿态内环组成。前视图像来自渲染相机，下视距离来自射线传感器。导航算法不读取 `/gazebo/model_states`。该模型未辨识 Tello 的电机、气动参数或无线链路延迟。

## 迁移时修复的问题

| 原问题 | 当前行为 |
| --- | --- |
| 分开的 wrapper 和控制器各自处理尺度 | ORB 输出原始坐标，米制换算集中到 mapper。PD 使用确定的米到厘米换算。 |
| 位姿和点云使用不同的坐标系 | `/visual_slam/odom`、`/orb_slam3_ros/camera`、`/orb_slam3_ros/map_points` 和 `/test_pcd` 统一使用 `world`。标准里程计速度位于机体系，EGO 专用 `/oafd/planner_odom` 的速度位于世界系。 |
| 每帧最小值归一化改变了逆深度零点 | `/camera/depth` 为 `32FC1` 相对逆深度。结合稀疏点拟合 `1/Z = a × prediction + b`，再用邻近几何观测约束局部深度。有效支持不足时不发布该帧。 |
| 只监听可视化 Marker 会漏掉急停 | 读取 `/planning/bspline` 中的 `pos_pts`。固定版本 EGO 用同一组点生成 `optimal_list`，急停时只发布常值样条。空轨迹、无效轨迹和急停会清除目标。 |
| 控制线程退出后驱动可能持续重复旧 RC | Tello 看门狗使用单调时钟，默认 250 ms 后归零。跟踪丢失、感知超时、降落和停止都会清除当前目标。 |

`/test_pcd` 是当前帧的米制点云，`/oafd/obstacles` 是送入 EGO 的局部体素点云。控制沿用论文原版的选点与离散 PD，保留 `/PDctrl_result` 和 `/de_result`。不按规划时钟推进目标，不使用规划器的速度、加速度或角速度前馈。

## 方法和实现依据

- [ORB-SLAM3，V-B](https://arxiv.org/abs/2007.11898) 说明了单目地图尺度未知的问题。本分支使用 ToF 高度变化单独估计初始尺度，未使用论文的惯性初始化。
- [MiDaS，式 2](https://arxiv.org/abs/1907.01341) 讨论了逆深度的尺度与平移对齐。本分支以同帧 ORB 稀疏点作为几何观测。
- [EGO-Planner，式 3–10](https://arxiv.org/abs/2008.08835) 描述了上游的 B 样条优化。控制点和急停发布方式可核对 [EGO 状态机](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/plan_manage/src/ego_replan_fsm.cpp#L436-L502)。跟随逻辑来自 [原版 planner_ctrl.py](https://github.com/geturin/OAFD_Monocular/blob/41f98f3fb53c3250187efc55c2893373dc32cfbc/src/planner_ctrl.py) 和 [idPD.py](https://github.com/geturin/OAFD_Monocular/blob/41f98f3fb53c3250187efc55c2893373dc32cfbc/src/idPD.py)。
