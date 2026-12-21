# ACCEL（直线加速 / AMI 任务 1）实车测试清单

> 适用：工控机 `agilex@xavier:~/catkin_ws`，ROS Melodic + python2.7。
> 本清单只用于**在车上执行**；Windows 工作区不能编译/运行 ROS，只做编辑与交付。
> 状态标记：`[已核]`＝本工作区代码/文档已核对；`[待测]`＝需要上车验证；`[已知问题]`＝现有缺陷。
>
> 2026-11-04 版本。任务链路：
> `AMI 选任务1 → ami_bridge → /ami_bridge/task_id=1 → task_manager._on_task → _accel()
>  → roslaunch scout_deeplearning yolo_trt_cone_follower.launch
>  → yolo_trt_cone_follower.py（检测锥桶 → /cmd_vel）
>  → vcu_bridge（/cmd_vel → CAN 0x1800105）`

---

## 0. 安全与前置约定

1. **手边必须有急停手段**：RES（EBS）/ 随时 Ctrl-C 掉 yolo / 直接断电。
2. 首轮测试 `max_speed:=0.5`（0.5 m/s），**不要**一上来用 1.5。
3. 车动之前确认：`as_state` 门控（见 §4.1）、`/cmd_vel` 只有 yolo 一个发布者（见 §4.2）。
4. **两种门控模式二选一，不能同时**：
   - 真 VCU 在总线上：让 VCU 自己进 AS Ready → Driving（RES Go）；
   - 没有真 VCU（台架/假 VCU）：用 §4.1 的注入命令，看到 `0x1800202` B0=`02` 才算门开。
5. 台架（轮子悬空）测试时，把车垫稳，人不要站在轮子/转向机构旁。

规则速查（D 5 / D 14.5 / D 15）：
- 赛道：起点→终点 **75 m**，无人车道宽 **3 m**，锥桶间隔 **5 m**，锥桶**左红右蓝**；
- 准备：车最前端在起点线后 **0.30 m**，静止起步；计时从过起跑线开始；
- 过终点线后必须在 **出口车道 100 m 内完全停住**，并进入 **AS Finished**；
- **停车后 30 s 内没进完成状态 = USS（直线加速 DQ）**；
- 终点后安全停车区用**黄色锥桶**标记（黄锥不参与循迹）。

---

## 1. 上车前环境检查（2 分钟）

### 1.1 硬件

```bash
lsusb | grep -i 8086          # 应出现 8086:0b07（D435）
lsusb | grep -iE "10c4|1d50"  # 10c4=CP210x(IMU 串口) 1d50=CAN 适配器
ip -details link show can0    # 必须 UP + 500000
ls -l /dev/ttyACM0            # AMI 板（没有就 AMI 任务下不来）
```

### 1.2 ROS 基础

```bash
pgrep -a rosmaster            # 没输出 = roscore 没起
rosnode list                  # 看有没有多余节点
rostopic hz /camera/color/image_raw   # 期望 ~30 Hz
```

### 1.3 文件/模型

```bash
ls -l ~/catkin_ws/models
# best.onnx / best.onnx.engine 必须在；engine 不存在时节点会用 trtexec 现场构建

grep -n "max_steer_angle\|task_fin_ticks" ~/catkin_ws/src/vcu_bridge/launch/vcu_bridge.launch
# max_steer_angle 当前 75.0（或手工改过）；task_fin_ticks 应为 100，缺则按 §6.2 补

wc -l ~/catkin_ws/src/ami_bridge/scripts/task_manager.py
# 约 186 行 = 旧版（无 run_finished 完成链）；约 260 行 = 工作区新版
grep -c run_finished ~/catkin_ws/src/ami_bridge/scripts/task_manager.py
# 0 = 旧版；>0 = 有完成链
```

---

## 2. 感知链测试（车不动，影子模式）

### 2.1 摆锥要求

- 左右各 ≥3 个锥，**左红右蓝**，半宽约 1.5 m（3 m 车道），距离车头 5 / 10 / 15 m；
- 车停在"起点位置"（车头在 0 处），相机固定、车放平；
- 目的：验证"起点位置就能看到左右各 ≥2 个锥"。

### 2.2 影子模式启动（不驱动车）

先确认没有 task_manager 在跑（否则它会 50 Hz 往 `/cmd_vel` 灌零）：

```bash
rosnode list | grep -E "task_manager|yolo"
rosnode kill /task_manager 2>/dev/null
rosnode kill /yolo_trt_cone_follower 2>/dev/null
```

启动（`cmd_topic` 指到 `/cmd_vel_dbg`，不会进 vcu_bridge）：

```bash
roslaunch scout_deeplearning yolo_trt_cone_follower.launch \
  enable_rslidar:=false drive_sign:=1.0 \
  onnx_path:=/home/agilex/catkin_ws/models/best.onnx \
  cmd_topic:=/cmd_vel_dbg max_speed:=0.5 speed_start:=0.2
```

若参数服务器上有残留开关，启动前先清一次命名空间：

```bash
rosparam delete /yolo_trt_cone_follower
```

### 2.3 判据

```bash
rostopic hz /cmd_vel_dbg          # 有 ~30 Hz（无论是否在循迹，节点都会发）
rostopic hz /yolo_trt_debug_image # 应 ~30 Hz；没有 = publish_debug 被关
rosparam get /yolo_trt_cone_follower/publish_debug   # 必须 true
rosrun rqt_image_view rqt_image_view                   # 选 /yolo_trt_debug_image
```

debug 画面顶部横幅格式：

```
TRK/ACC/STOP  cmd=<线速度> act=<实测> cap=<上限> w=<角速度> lost=<丢线帧> str=<直道帧> infer=<ms> B=<左列表数> O=<右列表数> p=<配对>
```

通过判据：
- 横幅 **不是 STOP**（`TRK`/`ACC`）；
- `lost=0`；
- `B>=2`、`O>=2`、`p>=2`；
- 画面有**绿色中线**和**黄色跟踪点**；
- `w` 与车的横向偏差方向一致（见 §3.1）。

### 2.4 检测不好时的临时调参（启动 yolo 前设置）

```bash
rosparam set /yolo_trt_cone_follower/conf_thres 0.55          # 默认 0.80，远锥漏检就降
rosparam set /yolo_trt_cone_follower/fit_min_points 1          # 默认 2，起步锥不够就降
rosparam set /yolo_trt_cone_follower/centerline_track_ratio 0.55
```

> 注意：launch 里**没写**的参数才能这样顶；`max_speed`/`speed_start`/`drive_sign`/`steer_sign`/
> `image_topic`/`cmd_topic`/`onnx_path`/`speed_reset_lost_frames` 等**在 launch 里写死**，只能用
> launch 参数或改 launch 默认值。

---

## 3. 转向符号与执行链测试

### 3.1 影子偏移测试（车不动，确认 ROS 侧符号）

保持 §2.2 的影子模式：

1. 车摆在车道正中 → 记横幅 `w`（应约 0）；
2. 车整体**左移约 0.5 m**（车头朝向不变）→ 记 `w`，期望 **负**（目标在右，右转）；
3. 车整体**右移约 0.5 m** → 记 `w`，期望 **正**。

若正负相反 → `steer_sign` 需要翻（launch 参数 `steer_sign:=1.0`）。

`[已核]` REP-103：`angular.z > 0` = 逆时针 = 左转。

### 3.2 台架：轮子悬空 + 假 VCU（验证 CAN 与物理方向）

```bash
# 1) 假 VCU 注入（10 Hz AS_State=2）；总线上有真 VCU 时不要执行
while true; do cansend can0 01800202#0200000000000000; sleep 0.1; done &

# 2) 抓控制帧
timeout 15 candump -t a can0,01800105:1FFFFFFF > /tmp/step2.log 2>&1 &

# 3) 发 (v, ω)：v=0.3 m/s、ω=+0.0902 → 前轮目标 25°
timeout 5 rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
  '{linear: {x: 0.3}, angular: {z: 0.0902}}'
```

判据（`0x1800105` 由 8 字节组成：B0-1 速度、B2-3 转角，均 S16BE）：
- 速度 B0-1 = `00 1E`（0.30 m/s）；
- 转角 B2-3：
  - **当前代码（未乘转向比）**：`09 C4` = 25.00°（方向盘），实际前轮只有 8.3°；
  - **修好 `steer_ratio=3` 之后**：`1D 4C` = 75.00°（方向盘）→ 实际前轮 25°；
- 前轮实际朝**左**（对应正转角），用卷尺/角度尺量。

> `[已知问题]` `vcu_bridge._d2s()` 计算出的是**前轮 Ackermann 角**，却直接当**方向盘角**发 CAN。
> 实测转向比 = 90°方向盘 / 30°前轮 = **3**，所以实际转角只有应有值的 1/3。
> 修复方案见 §6.3（关键模块，需确认后改）。

### 3.3 转向幅度/限幅核对

```bash
rosparam get /vcu_bridge/max_steer_angle     # 当前 75.0（方向盘角上限）
rosparam get /vcu_bridge/wheelbase           # 1.55
```

CAN 上转角永远不超过 `max_steer_angle × 100`（75° → `1D 4C`）。

---

## 4. 单链路地面测试（手动 yolo，不经 AMI）

> 目的：在做 AMI 任务链之前，先证明 `yolo → /cmd_vel → vcu_bridge → CAN` 能正常驱动车。

### 4.1 门控准备

```bash
candump can0,01800202:1FFFFFFF
# B0 = 02（AS_State=Driving）门才开；不等于 2 时 vcu_bridge 一帧控制帧都不发
```
- 有真 VCU：等 VCU 进 Driving（RES Go）；
- 无真 VCU：执行 §3.2 的注入命令。

### 4.2 保证 /cmd_vel 独占

```bash
rosnode list | grep -E "task_manager|yolo|inspection|ebs_test"
rosnode kill /task_manager 2>/dev/null      # 关键！否则它 50 Hz 灌零
rosnode kill /yolo_trt_cone_follower 2>/dev/null
rosnode kill /inspection 2>/dev/null
rosnode kill /ebs_test 2>/dev/null
rostopic info /cmd_vel                       # Publishers 应为空
```

### 4.3 低速地面跑

```bash
roslaunch scout_deeplearning yolo_trt_cone_follower.launch \
  enable_rslidar:=false drive_sign:=1.0 \
  onnx_path:=/home/agilex/catkin_ws/models/best.onnx \
  max_speed:=0.5 speed_start:=0.2
```

另一个终端监控：

```bash
candump can0,01800105:1FFFFFFF          # 应连续 50 Hz；B0-1 在 00 14~00 32 之间
rostopic echo -n1 /cmd_vel             # linear.x 必须为正
rostopic hz /yolo_trt_debug_image
```

判据：
- 车**朝车道中线收敛**，10–15 m 内横偏 <0.3 m；
- `w` 在 ±0.1 内小幅修正，不左右画龙；
- 不出现"整帧全零"（出现 = §7.1 双发布者）。

### 4.4 偏置起步（模拟没做四轮定位）

把车故意**偏左/偏右 0.3–0.5 m、车头偏 2–3°**，重复 §4.3：
- 期望 10–15 m 内拉回中线；
- 拉不回/越跑越偏 → 先查 `steer_sign`（§3.1），再调 `k_steer`（§6.1）。

### 4.5 提速阶梯（每档单独记录）

| 档 | max_speed | 通过判据 |
|---|---|---|
| 1 | 0.5 | 横偏 <0.3 m、无丢线 |
| 2 | 0.8 | 同上 |
| 3 | 1.1 | 同上 |
| 4 | 1.5 | 同上；若转向饱和/画龙，调 `max_angular`/`k_steer` |

**停车方法**：Ctrl-C 掉 yolo → `vcu_bridge` 0.5 s 内把速度归零；需要立刻停按 RES。

---

## 5. AMI 任务链测试（正式流程）

### 5.1 干净启动

```bash
sudo reboot        # 或重跑自启动脚本，确保 roscore/相机/vcu_bridge/ami_bridge 都起来
```

重启后：

```bash
rosnode list
rostopic hz /camera/color/image_raw
candump can0,01800202:1FFFFFFF   # 确认 AS 状态来源（真 VCU 或注入）
```

### 5.2 从 AMI 选任务 1 后立刻检查

1. task_manager 终端应出现：`[tm] Req 0x01 直线加速` → `[tm] + accel`；
2. 若出现 `[tm] - accel (rc)` / `FAILED` → yolo 起崩了（模型路径/engine，见 §7.4）；
3. 检查参数是否传对：

```bash
rosnode info /yolo_trt_cone_follower | head -40   # Subscriptions 应为 /camera/color/image_raw
rostopic info /cmd_vel                            # Publishers 应只有 /yolo_trt_cone_follower
rostopic hz /yolo_trt_debug_image                 # 应 ~30 Hz
rosparam get /yolo_trt_cone_follower/publish_debug # 必须 true
rosparam get /yolo_trt_cone_follower/onnx_path     # 应指向 .../models/best.onnx
```

4. `rqt_image_view` 选 **`/yolo_trt_debug_image`**（不是 `/camera/color/image_raw`，原始图永远没有横幅），
   确认横幅为 `TRK/ACC`、`lost=0`、`B/O/p` 正常。

### 5.3 门控与行驶

- 门控打开（AS_State=2）后，`candump can0,01800105:1FFFFFFF` 应连续出现控制帧；
- 车开始沿锥桶中线行驶；
- 若 `0x1800105` 一直全零 → 门没开（AS≠2）或 `/cmd_vel` 没发布者。

### 5.4 完成链判据（最关键，D 15.1.6：停车后 30 s 内必须进 Finished）

车道末端（锥桶结束）后，应依次看到：

1. yolo 日志 `[cone] run finished: cones lost for N frames after tracking`；
2. task_manager 日志 `[tm] COMPLETE 0x01 (...)`；
3. `0x1800106` B3 = 1 的脉冲。宽度应为 **100 拍 ≈ 10 s**（需要 §6.2 补 `task_fin_ticks=100`；否则只有 5 拍 0.5 s）：
   ```bash
   candump -t a can0,0180106:1FFFFFFF > /tmp/fin.log 2>&1 &
   # 任务结束后 Ctrl-C，数 B3=01 的行数
   ```
4. `/task_manager/active_task` 归零：`rostopic echo -n1 /task_manager/active_task`（完成瞬间采集）；
5. AMI 屏显示 **FINISHED**（USB 0x16，固件已烧录）；
6. 车停住位置在终点线后 **<100 m**（目测/卷尺）；
7. 如接真 VCU：AS 状态应从 **Driving → Finished**（`candump can0,01800202:1FFFFFFF` 看 B0 变 4）。

### 5.5 失败/取消测试

| 场景 | 操作 | 期望 |
|---|---|---|
| 相机不在 | 拔 D435 后选任务 | task_manager 报 FAILED，AMI 显示 FAIL（不是"一直 RUNNING"） |
| 模型路径错 | 临时把 `accel_onnx_path` 指到不存在文件 | yolo 立即 RuntimeError 退出，`[tm] FAILED 0x01` |
| AMI 取消/急停 | 任务中在 AMI 按 Cancel/旋钮 | `task_id=0` → `_stop_all` → `/cmd_vel` 归零（≤0.5 s） |
| VCU 进 Emergency | VCU 进 AS_State=3 | `task_manager._on_as_state` 直接停；`0x1800106` B3 脉冲被撤销 |

---

## 6. 参数修改位置速查

### 6.1 三层

| 类型 | 位置 | 生效方式 |
|---|---|---|
| launch 参数 | `~/catkin_ws/src/scout_deeplearning/launch/yolo_trt_cone_follower.launch` 的 `default=` | AMI 下次选任务自动生效（不用重启 task_manager） |
| 节点 CFG 参数（launch 没写的） | `rosparam set /yolo_trt_cone_follower/<名字> <值>`（**选任务前**）；或改 `scripts/yolo_trt_cone_follower.py` 顶部 `CFG` | 同上 |
| roslaunch 命令行参数 | `~/catkin_ws/src/ami_bridge/scripts/task_manager.py` 的 `_accel()` `args` 列表 | 改后重启 task_manager |

**launch 里写死的参数**（rosparam 顶不掉）：`max_speed`、`speed_start`、`drive_sign`、`steer_sign`、
`speed_ramp_rate_*`、`speed_reset_lost_frames`、`speed_hard_reset_lost_frames`、`image_topic`、`cmd_topic`、
`onnx_path`、`engine_path`、`model_imgsz`、`fp16`、`enable_rslidar`、`blue_class_id`、`orange_class_id`。

**只在 CFG 里、可用 rosparam 的参数**（选任务前设）：`max_angular`、`k_steer`、`conf_thres`、`iou_thres`、
`fit_min_points`、`centerline_track_ratio`、`straight_dx_deadband_px`、`straight_angle_deadband_rad`、
`angular_output_alpha`、`track_x_alpha`、`speed_ramp_require_motion`、`run_finished_enable`、
`run_finished_lost_frames`、`publish_debug`。

常用命令：

```bash
rosparam set /yolo_trt_cone_follower/max_angular 1.0              # 0.5 m/s→72°、1.8 m/s→40°（默认 0.22）
rosparam set /yolo_trt_cone_follower/speed_ramp_require_motion false  # 无轮速/odom 反馈时
rosparam set /yolo_trt_cone_follower/conf_thres 0.6
rosparam set /yolo_trt_cone_follower/straight_dx_deadband_px 15
rosparam set /yolo_trt_cone_follower/publish_debug true
rosparam set /task_manager/idle_guard false    # 仅当 task_manager 已加该参数（见 §6.4）
```

### 6.2 车上手工补 `task_fin_ticks`（vcu_bridge）

`~/catkin_ws/src/vcu_bridge/launch/vcu_bridge.launch`（**手工改，别整文件覆盖**）：

1. 在 `<arg name="cmdvel_timeout" ... />` 行后插入：
   ```xml
   <arg name="task_fin_ticks" default="100" />
   ```
2. 在 `<param name="cmdvel_timeout" ... />` 行后插入：
   ```xml
   <param name="task_fin_ticks" value="$(arg task_fin_ticks)" />
   ```

重启并确认：

```bash
rosnode kill /vcu_bridge
roslaunch vcu_bridge vcu_bridge.launch
# 日志应出现 task_fin -> 0x1800106 B3=1, 100 ticks (~10000ms)
```

### 6.3 待修：转向比 `steer_ratio`（关键模块，需确认）

`vcu_bridge_node.py`：
- `__init__` 加 `self.steer_ratio = float(rospy.get_param("~steer_ratio", 1.0))`；
- `_d2s()` 里算完 `s` 后、夹钳前加 `s = s * self.steer_ratio`。

`vcu_bridge.launch` 加 `<arg name="steer_ratio" default="3.0" />` + `<param ... />`。

效果：CAN 转角 = 前轮角 × 3（方向盘角），实际前轮恢复到应有角度。改后按 §3.2 验证。

### 6.4 待修：task_manager idle 守护开关（约 +6 行）

`task_manager.py` 的 `_idle_loop` 增加 `~idle_guard`（默认 true，1 s 轮询），手动测试时
`rosparam set /task_manager/idle_guard false`，避免它和手动 yolo 抢 `/cmd_vel`。

### 6.5 task_manager `_accel()` 必须传的参数

- `enable_rslidar:=false`
- `drive_sign:=1.0`（**默认 -1，会发负速度**）
- `onnx_path:=/home/agilex/catkin_ws/models/best.onnx`

---

## 7. 常见现象 → 排查速查

### 7.1 CAN 里 10 帧只有 3 帧正常、其余全零（后轮转不起来）

原因：`/cmd_vel` 有**两个发布者**（task_manager 的 idle 守护 50 Hz 灌零 + yolo ~30 Hz）。

```bash
rostopic info /cmd_vel     # Publishers 应只有 /yolo_trt_cone_follower
rostopic hz /cmd_vel       # 正常 ~30 Hz；~80 Hz = 两个发布者
```

解决：手动跑 yolo 前 `rosnode kill /task_manager`；或给 task_manager 加 `idle_guard`（§6.4）。

### 7.2 `/yolo_trt_debug_image` 是空白、没有横幅

```bash
rosnode info /yolo_trt_cone_follower | head -40   # Publications 里有没有 debug 话题
rostopic hz /yolo_trt_debug_image
rosparam get /yolo_trt_cone_follower/publish_debug
```

- 没有 debug 话题 → `publish_debug=false`：`rosparam set .../publish_debug true` 后重新选任务；
- 有话题但没帧 → 节点没收到图像/处理异常，`rosrun rqt_console rqt_console` 看 `/rosout` 报错
  （task_manager 起的 yolo 日志被它吞掉，屏幕上看不到）；
- 确认你看的是 `/yolo_trt_debug_image`，不是 `/camera/color/image_raw`（原始图永远无叠加）。

### 7.3 有速度请求、没有转角

1. 先确认发布者：`rostopic info /cmd_vel`——若不是 yolo，找那个节点（`rosnode list`）；
2. 若是 yolo：看 debug 横幅：
   - `STOP` → 没 tracking，速度是丢线 30 帧内的惯性；
   - `TRK/ACC` 且 `w=0` → 死区/参数问题（`straight_dx_deadband_px`、`k_steer`、`max_angular` 被残留值改过）；
3. 清残留参数：`rosparam delete /yolo_trt_cone_follower`，再重新选任务。

### 7.4 yolo 起来就退出 / task_manager 报 FAILED

- 看 task_manager 终端：`[tm] - accel (rc)`、`[tm] FAILED`；
- 常见：`onnx_path` 指错、engine 与 TensorRT 7.1.3 不匹配（删旧 engine 让它用 trtexec 重建）、
  相机话题没数据；
- 用 `rosrun rqt_console rqt_console` 看 `/rosout` 里的具体异常。

### 7.5 转角只有应有值的 1/3

`[已知问题]` §6.3 的 `steer_ratio`。判据：发 `v=0.3, ω=0.0902`，CAN 应为 `1D 4C`（75°方向盘），
若是 `09 C4`（25°）则还没修。

### 7.6 速度量纲混乱（50 / 5000 / 2000）

- ROS 侧（`/cmd_vel`、yolo 参数）**一律 m/s**：0.5 = 0.5 m/s；
- CAN `0x1800105` B0-1 是 **×0.01 m/s**：0.5 m/s → `00 32`（50），20 m/s → `13 88`（5000）；
- 不要往 ROS 参数里填 CAN 数值。
- VCU 回传的 `0x1800203` B0 车速量纲**至今未对真 VCU 验证**；怀疑时用"10 m 计时"标定。

### 7.7 无锥桶就不动 / 丢线就停

- 丢线 ≥ `speed_reset_lost_frames`（默认 30 帧）→ 停车并发 `run_finished`；
- 想让手动测试时"无锥也继续走"：启动前
  ```bash
  rosparam set /yolo_trt_cone_follower/speed_reset_lost_frames ... # ⚠️ launch 里写死，rosparam 无效！
  ```
  **正确做法**：手动 roslaunch 时加 launch 参数 `speed_reset_lost_frames:=1000000000`，
  并 `rosparam set /yolo_trt_cone_follower/run_finished_enable false`；仅限短距离测试。
- 正式跑**不建议**关掉这个保护（中途丢线继续盲跑会出赛道）。

---

## 8. 录像（可选，用于复盘）

```bash
ls -d ~/Desktop ~/桌面 2>/dev/null      # 先确认桌面目录名
rosrun image_view video_recorder image:=/camera/color/image_raw \
  _filename:=/home/agilex/Desktop/rec1.avi
# Ctrl-C 正常退出才会写完文件；ls -lh 检查大小
```

- `-f` 不是它的参数（会被忽略，默认写 `output.avi` 到当前目录）；
- 录 `/camera/color/image_raw` 是原始图；录 `/yolo_trt_debug_image` 才能看到检测/中线；
- 跑任务时同时录会抢 CPU，可能拉低 yolo 帧率。

---

## 9. 每轮测试记录模板

| 项 | 内容 |
|---|---|
| 日期/场地 | |
| 车上版本（`md5sum` 关键文件） | task_manager / yolo node / yolo launch / vcu_bridge launch |
| 参数 | `max_speed`、`max_angular`、`conf_thres`、`steer_sign`、`steer_ratio`、`max_steer_angle` |
| 门控 | 真 VCU / 假 VCU，AS_State 来源 |
| 结果 | 是否循迹、横偏、转角（CAN B2-3）、速度（CAN B0-1）、是否压锥 |
| 完成链 | run_finished / COMPLETE / 0x1800106 B3 脉宽 / AS Finished / AMI 显示 |
| 文件 | candump 日志路径、录像路径 |
| 备注 | |

---

## 10. 待办状态（2026-11-04）

| 项 | 状态 |
|---|---|
| D435 出图（USB3 线） | `[已核]` 实车 |
| `realsense2_camera` apt 驱动 + `/camera/color/image_raw` | `[已核]` 实车 |
| yolo TensorRT engine 加载、锥桶检测、中线、ROS 侧转向符号 | `[已核]` 实车（影子模式） |
| 地面低速闭环行驶 | `[待测]` §4 |
| AMI 任务链全流程 | `[待测]` §5 |
| `steer_ratio=3` 修复（转角只有 1/3） | `[已知问题]` 未修，关键模块 |
| `task_manager` idle 守护与手动 yolo 抢 `/cmd_vel` | `[已知问题]` 未修 |
| `task_fin_ticks=100`（AS Finished 脉冲） | `[待补]` 车上 launch 缺 |
| 车上 task_manager 版本（是否含 run_finished 完成链） | `[待确认]` §1.3 |
| 新 YOLOv5 3 类模型（bc/rc/yc，1280 输入） | 暂不使用（后处理不兼容，需改代码） |
