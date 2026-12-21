# FSAE 无人车 ROS1 工作区（自有代码）

重庆大学方程式赛车队无人驾驶赛车的 ROS1（catkin）软件，包含 AMI/VCU 通信桥、任务管理、视觉感知、IMU/INS 导航、定位配置、高速循迹和操作工具。

> 本仓库是 2026-12-21 从原 `catkin_ws` 整理出的首版源码快照，已纳入当时尚未提交的修改和新增源码。原工程在 Windows 上只做阅读/编辑，本次整理没有在工控机上重新编译或实车验证。

## 适用环境

- 目标运行环境：ROS1 catkin 工作区；原部署资料为 Ubuntu 18.04 + ROS Melodic + Python 2.7，实际以当前工控机环境为准。
- 硬件/接口：AMI 板经 USB 虚拟串口连接工控机；VCU 经 `can0`；激光雷达、RealSense D435、红外相机、IMU 等接口见各 launch/yaml 参数。

## 包结构

| 路径 | 说明 |
|---|---|
| `src/ami_bridge/` | AMI 与工控机之间的 USB 协议桥、任务管理、自检/加速/八字等任务脚本 |
| `src/vcu_bridge/` | VCU/CAN 通信及速度/转向/转矩指令桥 |
| `src/vision/` | 车道线、红外、交通灯、交通标志、D435 取流等视觉节点 |
| `src/scout_visions/` | 视觉跟随、识别与 AR 控制脚本 |
| `src/scout_imu_ins/` | IMU/INS 路径导航、路径校验及 U 型路径显示 |
| `src/scout_imu_odom/` | IMU 里程计节点与配置 |
| `src/fsac_localization/` | EKF 定位启动与配置 |
| `src/estimation/Racing_Loc_Mod/` | 自有的定位修改包（LOAM 桥接、假定位等） |
| `src/imu/` | IMU 串口驱动及 launch（含本团队对 `serial_imu.cpp` 的适配） |
| `src/high_speed_tracking/` | 新增的高速循迹包；运行说明见该目录的 `README.md` |
| `src/scripts/` | 语音、视觉、加速仿真（`accel/`）、录制工具与上车文档（`video/`） |
| `src/scout_deeplearning/` | 自有 YOLO launch/脚本/消息，以及裁剪后的两套 YOLOv5 代码（GPL-3.0，保留原 LICENSE） |

## 本快照没有包含的内容

为避免把第三方完整仓库、训练资料和构建产物混入自有代码库，以下内容**不在本仓库中**，需要时请从团队原工作区/上游固定版本或团队网盘补齐到 `src/`：

- 第三方 ROS 包：`darknet_ros/`（含其 `darknet/`）、`rslidar_sdk/`、`estimation/loam_velodyne/`、`estimation/robot_localization/`、`laser_scan_matcher/`、`cv_bridge/`、`camera_info_manager_py/`，以及 5 个独立克隆 `navigation/`、`rf2o_laser_odometry/`、`rviz_navi_multi_goals_pub_plugin/`、`scout_base/`、`ugv_sdk/`。
- 训练数据集与识别输出：`scout_deeplearning/yolov5_*/data/`、`yolov5_pedestrian/scripts/output/`、测试图片等。
- 模型权重和媒体：`*.weights`、`*.pt`、`*.onnx`、`*.engine`、`runs/`、视频/bag/pcap 等。
- 旧构建产物与本机文件：`build/`、`devel/`、`src/CMakeLists.txt`（Windows 上被物化的 catkin 顶层软链接）、`.catkin_workspace`、备份 `.bak*`、仿真输出 `src/scripts/accel/sim_out/`、测试音频、`pycuda.autoinit`、`frames.*` 等。

`src/scout_deeplearning/yolov5_autopilot/` 与 `yolov5_pedestrian/` 是随原工程带入的上游 Ultralytics YOLOv5 代码（GPL-3.0）；如对外分发，请遵守原许可证并注明上游版本/本地改动。其他第三方依赖也请遵守其各自许可证。

## 拉取后初始化

```bash
cd ~/catkin_ws

# 1) catkin 顶层 CMakeLists 必须是软链接（仓库按设计不跟踪它）；
#    按当前 ROS 发行版调整路径（Melodic 示例）：
ln -s /opt/ros/melodic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt

# 2) 把上面列出的第三方依赖、模型权重放回 src/ 或约定位置

# 3) 编译并加载环境（C++/msg/srv/CMakeLists 变更才需要重新编译）
catkin_make
source devel/setup.bash
```

纯 Python 节点改动通常 `rosnode kill` 后重新 `rosrun`/`roslaunch` 即可；`.msg/.srv`、C/C++ 节点、`CMakeLists.txt`/`package.xml` 改动需要重新编译。

常用操作说明：

- 高速循迹：`src/high_speed_tracking/README.md`（由原运行说明 `text.txt` 整理而来）
- 直线加速测试：`src/scripts/accel/ACCEL_test_plan.md`
- 录制与上车清单：`src/scripts/video/*.md`

## 许可与安全

仓库已在 GitHub 公开，但自有代码尚未指定开源许可证（未附 LICENSE 不表示可以自由再分发或商用）；第三方部分遵循各自原 LICENSE。代码涉及 CAN 下发、任务状态机与实车运动控制，运行前必须确认急停手段、速度限制和台架/实车状态，未经实车验证的改动不要直接用于车辆。
