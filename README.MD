# OAFD_Monocular

用单目相机、下视 ToF 和局部规划做四旋翼避障实验。这个分支把 ORB-SLAM3、MiDaS、尺度估计、EGO-Planner 和 PD 控制放进一个 ROS Noetic 工作空间。默认在 Gazebo 中运行，无需无人机、两套 WSL 或跨系统 ROS 通信。

[硕士论文原版 master](https://github.com/geturin/OAFD_Monocular/tree/master) · [论文演示](https://1drv.ms/p/s!Ajd6qirY1nEUiTj_6OC2qKYMyUgU?e=t9BPCA) · [原实机实验录像](https://youtube.com/playlist?list=PLQYTjwXEt_RxlJJVSr9-HWyi-2qyCrkhP)

## 用 Docker 启动

使用 Linux amd64、支持 BuildKit 的 Docker 和 Compose v2。首次构建需要联网下载 ROS 包、上游源码、词典、LibTorch 和 MiDaS 权重，并在本地编译。建议分配至少 8 GB 内存和 20 GB 可用磁盘。构建时默认用两个编译任务，内存紧张时可用 `JOBS=1 docker compose build`。

```bash
git clone --branch refactor/single-system-gazebo https://github.com/geturin/OAFD_Monocular.git
cd OAFD_Monocular
docker compose up --build
```

默认使用 CPU 和虚拟显示器。Gazebo 启动后，仿真飞机等待相机、下视测距和模型预热，再爬升。控制器收到米制里程计和点云后，演示节点发送一个世界系 XY 目标。日志里的 `Scale locked` 和 `Sent XY goal` 分别表示尺度已锁定、目标已交给 EGO。用 Ctrl+C 停止。

在另一个终端检查运行中的容器。

```bash
docker compose exec gazebo /ws/src/oafd/tools/entrypoint.sh rostopic echo -n 1 /oafd/scale
docker compose exec gazebo /ws/src/oafd/tools/entrypoint.sh rostopic hz /camera/depth
```

### 自动检查启动链路

构建镜像后，可单独运行下面的检查。它会启动独立的 ROS master 和无界面 Gazebo，完成检查后退出。

```bash
docker run --rm --init --shm-size=1g oafd:cpu /ws/src/oafd/tools/smoke.sh
```

`PASS` 且 `check=startup` 表示收到了真实渲染的图像、下视测距、ORB 点和位姿、MiDaS 输出、米制点云、EGO 轨迹和 PD 输出，并在仿真中观察到移动。检查程序单独读取 Gazebo 真值。启动通过不保证到达目标、全程无碰撞或达到实机实时性要求。可选的完整场景检查使用 `-e OAFD_REQUIRE_GOAL=true`，判据见 [检查程序](scripts/check_experiment.py)。

### 使用 NVIDIA GPU

保留 MiDaS v2.1 Small 的 C++ LibTorch / TorchScript 推理路径，使用原始 `model-small-traced.pt`。CPU 和 CUDA 是两种 LibTorch 构建。GPU 运行需要支持 CUDA 12.4 的 NVIDIA 驱动及 NVIDIA Container Toolkit。

```bash
docker build --build-arg TORCH_BUILD=cu124 -t oafd:cu124 .
docker run --rm --init --shm-size=1g --gpus all oafd:cu124 \
  roslaunch oafd experiment.launch backend:=gazebo device:=cuda
```

`device:=cuda` 在 CUDA 不可用时明确报错。`device:=auto` 允许回退到 CPU。GPU 路径未在实卡上验证。可通过 `/midas/inference_ms`、`/midas/skipped_frames`、`/mapper/latency_ms` 和 `/planner_ctrl/sensor_age_ms` 区分推理时间、跳过的帧数、点云延迟和控制所用传感器数据的年龄。相机帧率不等于深度输出帧率。

## 在一个 Ubuntu 系统中编译

原生构建面向 Ubuntu 20.04 amd64 和 ROS Noetic。ROS Noetic 与 Gazebo Classic 11 均已停止上游维护。若主机使用其他发行版，优先使用上面的容器。

从已安装 ROS Noetic ros-core 或 ros-base 的干净终端执行。安装脚本使用系统 OpenCV、NumPy 和 cv_bridge，并用 pip 安装固定版本的 djitellopy 和 PyAV。

```bash
cd OAFD_Monocular
sudo ./tools/install-system.sh
./tools/build.sh
source ~/oafd_ws/devel/setup.bash
python3 -B -m unittest discover -s tests -v
roslaunch oafd experiment.launch gui:=true rviz:=true
```

默认工作空间为 `~/oafd_ws`。可在构建前设置 `export OAFD_WS=/absolute/path/to/oafd_ws`，之后改为 `source "$OAFD_WS/devel/setup.bash"`。构建脚本把当前仓库链接到 `src/oafd`，将第三方库和词典放在 `vendor/`，把下载缓存放在 `cache/`。不要同时把旧的 SLAM wrapper、midas_cpp 或另一个 EGO 工作空间叠加进当前环境。原生 CUDA 构建使用 `TORCH_BUILD=cu124 ./tools/build.sh`。

没有图形桌面时可以直接运行 `./tools/smoke.sh`。在桌面上如需用 RViz 手动选点，运行 `roslaunch oafd experiment.launch rviz:=true auto_goal:=false`，等待 `/oafd/ready` 为真，再用 **2D Nav Goal**。默认仿真以 1 倍速为目标。算力不足时可以显式指定 `sim_rate:=0.5`，或者在 Compose 启动前设置 `SIM_RATE=0.5`。慢速仿真结果不能用来证明实时性能。

## 三种后端

| 后端 | 启动方式 | 行为 |
| --- | --- | --- |
| Gazebo | `roslaunch oafd experiment.launch` | 加载本地室内世界、相机和下视射线测距。仅此后端有自动起飞演示。 |
| Tello | `roslaunch oafd experiment.launch backend:=tello` | 使用真实视频和 ToF，默认禁止起飞。 |
| 其他 ROS 仿真器 | `roslaunch oafd experiment.launch backend:=external settings:=/absolute/camera.yaml` | 不启动飞行器驱动，由外部仿真器提供传感器、飞行状态和速度接口。 |

**Tello 实机注意事项**　这次只做了模拟驱动测试，未进行真机试飞。连接 Tello Wi-Fi 前先完成构建。使用独立的 ROS master，关闭仿真时间，确认相机标定和起飞环境。主实验使用 `/cmd_vel`。单独运行 `roslaunch oafd tello.launch` 可使用旧的 `/message` 接口。两个入口只选一个。启动节点不会自动起飞。实机起飞需要启动时显式设置 `allow_takeoff:=true`，收到新鲜视频和测距后另行调用 `/oafd/takeoff`。`/oafd/stop` 清除导航目标并发零速，`/oafd/land` 请求降落。断开网络后无法保证指令送达。

[传感器接口、尺度估计和迁移说明](docs/interfaces.md) · [构建依赖及校验和](tools/vendor.sh) · [Gazebo 模型](models/oafd_drone/model.sdf)

本仓库自身的许可证见 [LICENSE](LICENSE)。第三方源码、词典和权重在构建时下载，各自适用上游许可。发布包含 ORB-SLAM3 等依赖的二进制或镜像前，请核对相关分发条款。
