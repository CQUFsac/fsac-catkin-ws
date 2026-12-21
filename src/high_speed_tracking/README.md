high_speed_tracking 上车运行说明（本车：Ubuntu 18.04 + ROS Melodic + Python 2.7）
================================================================================

⚠️ 本文件已按【本车环境】改写。原版教程是照松灵(AgileX)官方镜像 ~/songling-code
   （Noetic + python3）写的，本车工作区是 ~/catkin_ws、解释器是 python2.7，
   原版的路径/命令直接照抄会失败（改了什么见文末"与原教程的差异"）。
⚠️ 本 Windows 工作区不能编译、不能运行 ROS；以下命令都在【工控机】上执行。
   本包改动只做过语法与 py2/py3 兼容性静态核对，未实机验证。

--------------------------------------------------------------------------------
0. 包的路径
--------------------------------------------------------------------------------
  源码：~/catkin_ws/src/high_speed_tracking/
    ├── scripts/high_speed_tracking_node.py   感知节点（检测→BEV→中线）
    ├── scripts/calibrate_homography.py       现场标定工具
    ├── scripts/detectors.py                  检测后端（PyTorch / TensorRT）
    ├── scripts/track_geometry.py             透视变换 / 配对 / 中线拟合
    ├── launch/high_speed_tracking.launch
    └── config/{homography.yaml, tracking.yaml}

--------------------------------------------------------------------------------
1. 权限（拖拽拷贝后必做）
--------------------------------------------------------------------------------
  chmod +x ~/catkin_ws/src/high_speed_tracking/scripts/*.py

  说明：roslaunch/rosrun 直接执行 scripts/*.py，文件没有 +x 会报
  Permission denied（devel/lib 里是指向源文件的符号链接，权限看源文件）。

--------------------------------------------------------------------------------
2. 编译（纯 Python 包，无 msg/srv）
--------------------------------------------------------------------------------
  cd ~/catkin_ws
  catkin_make
  source devel/setup.bash

  以后每个新终端都要：
  source ~/catkin_ws/devel/setup.bash

  自检：
  rospack find high_speed_tracking
    → 期望 /home/agilex/catkin_ws/src/high_speed_tracking
  ls -l ~/catkin_ws/devel/lib/high_speed_tracking/
    → 期望 4 个指向 src 下脚本的符号链接

  ⛔ 不要用 catkin_make --pkg high_speed_tracking：
     catkin_make 没有 --pkg 选项（那是 catkin build 的写法），会直接报
     "unrecognized arguments: --pkg"。

  ★ 只需第一次 catkin_make；之后改本包 .py 不再需要编译（档位 A）。
    若用 catkin_make --only-pkg-with-deps 编译过，它会留下包白名单，
    下次普通 catkin_make 只会建白名单内的包，需复位：
     catkin_make -DCATKIN_WHITELIST_PACKAGES=""

--------------------------------------------------------------------------------
3. 相机
--------------------------------------------------------------------------------
  本工程图像话题固定为 /camera/color/image_raw（默认值，不用改）：

  rostopic list | grep image
  rostopic hz /camera/color/image_raw     # 应看到稳定帧率
  rosrun rqt_image_view rqt_image_view    # 先确认能出图

--------------------------------------------------------------------------------
4. 现场标定（必须在跑节点之前做）
--------------------------------------------------------------------------------
  ⚠️ config/homography.yaml 出厂是 calibrated: false，此状态下节点启动即退出
     （日志：标定文件尚未完成现场标定）。所以顺序是：先标定 → 再跑节点。

  4.1 摆两排锥桶并量三个距离（米）：near_width_m / far_width_m / row_distance_m
      四个点尽量成矩形或梯形；标定与运行时相机位置、角度、分辨率必须不变。

  4.2 启动标定工具（注意 _output_file 用【绝对路径】）：

  rosrun high_speed_tracking calibrate_homography.py \
    _image_topic:=/camera/color/image_raw \
    _output_file:=/home/agilex/catkin_ws/src/high_speed_tracking/config/homography.yaml \
    _near_width_m:=1.5 \
    _far_width_m:=1.5 \
    _row_distance_m:=5.0

  ⛔ 不要再写 _output_file:=$(rospack find high_speed_tracking)/config/homography.yaml：
     没 source 工作区时 rospack find 返回空，路径会退化成 /config/homography.yaml，
     保存必失败（Permission denied）。用上面的绝对路径最稳。

  4.3 在窗口里依次点击四个锥桶的【底边中点】（锥桶与地面接触点，
      不要点中心/顶部），顺序：近左 → 近右 → 远右 → 远左。
      按键：u 撤销上一个点 / r 清空重选 / c 保存 / q 或 Esc 退出。

  4.4 成功判据：
      日志出现「标定已保存并通过矩阵校验: ...」
      grep -n 'calibrated' ~/catkin_ws/src/high_speed_tracking/config/homography.yaml
        → 期望 calibrated: true

--------------------------------------------------------------------------------
5. 启动高速循迹感知节点
--------------------------------------------------------------------------------
  5.1 TensorRT（车上已有 3 类锥桶 engine，推荐）

  roslaunch high_speed_tracking high_speed_tracking.launch \
    model_backend:=tensorrt \
    engine_path:=/home/agilex/catkin_ws/deploy_xavier/deploy_xavier/best_v8n_3c_640_fp16.engine \
    image_topic:=/camera/color/image_raw

  5.2 PyTorch .pt（把 <模型目录> 换成你实际的目录；yolov5_root 已由 launch 指向
      $(find scout_deeplearning)/yolov5_autopilot，无需手填）

  roslaunch high_speed_tracking high_speed_tracking.launch \
    model_backend:=pytorch \
    weights_path:=/home/agilex/<模型目录>/cone.pt \
    image_topic:=/camera/color/image_raw

  5.3 只有 .onnx（节点会调 trtexec 现场构建 engine；trtexec 必须在 PATH 里）

  roslaunch high_speed_tracking high_speed_tracking.launch \
    model_backend:=tensorrt \
    onnx_path:=/home/agilex/<模型目录>/cone.onnx \
    engine_path:=/home/agilex/<模型目录>/cone.engine \
    image_topic:=/camera/color/image_raw

  5.4 需要 CPU 推理：改 config/tracking.yaml 的 device: cpu、fp16: false
      （CPU 推理慢，不建议高速运行）

  说明：launch 里节点是 required="true"，节点一旦退出整个 roslaunch 也会退出，
       这是排查时最容易看出来的信号。

--------------------------------------------------------------------------------
6. 查看运行结果
--------------------------------------------------------------------------------
  6.1 原图检测框 / BEV 与中线
  rosrun rqt_image_view rqt_image_view
    选 /high_speed_tracking/debug_image  → 检测框、类别、置信度、地面点、标定区域
    选 /high_speed_tracking/bev_image    → 蓝点左边界、橙点右边界、黄线配对、绿色中线

  6.2 状态
  rostopic echo /high_speed_tracking/tracking_status
    正常例：{"tracking": true, "detections": 8, "left": 4, "right": 4,
             "pairs": 4, "inliers": 4, "processing_ms": 18.5}
    tracking=是否成功生成中线；left/right=透视后落在标定区域内的左右锥桶数；
    pairs=成功配对对数；inliers=过完异常点过滤后的中点数。

  6.3 中线坐标
  rostopic echo /high_speed_tracking/centerline   # geometry_msgs/PolygonStamped，单位米
    x = 车辆前方距离；y = 左侧为正；z 固定 0
    原点是标定近排左右点的中点；要用车头为原点需另加平移/TF。

--------------------------------------------------------------------------------
7. 排障（本包最常见）
--------------------------------------------------------------------------------
| 现象 | 原因 | 处理 |
|---|---|---|
| cd: .../songling-code: No such file | 旧教程路径，本车工作区是 ~/catkin_ws | cd ~/catkin_ws |
| catkin_make: unrecognized arguments: --pkg | catkin_make 无 --pkg | 去掉，直接 catkin_make |
| Permission denied（rosrun/roslaunch） | 脚本没 +x | 见第 1 节 chmod +x |
| ImportError: No module named rospy | 用 python3 跑了 | 本包脚本 shebang 已改 python(2.7)，确认拷的是新版 |
| 标定文件尚未完成现场标定 | homography.yaml 还是 calibrated: false | 先做第 4 节 |
| 尚未收到相机图像 | 相机没起 / 话题不对 | 先做第 3 节 |
| trtexec: command not found | 5.3 路线需要 trtexec 在 PATH | 用 5.1 现成 engine，或把 TRT 的 bin 加进 PATH |
| ImportError: tensorrt / pycuda | 该 python 没有 TRT 绑定 | 核对本车 JetPack/TRT 安装 |
| 日志「输入图像尺寸 ... 与标定尺寸 ... 不一致」 | 相机分辨率与标定时不符 | 恢复标定时的分辨率，或重新标定 |

--------------------------------------------------------------------------------
8. 已知待办（本次刻意未改，需要时再处理）
--------------------------------------------------------------------------------
  a) config/tracking.yaml 的 trt_output_layout 目前是 yolov5，而车上 3 类锥桶
     engine 是 YOLOv8 输出（[1,7,8400]，无 objectness）。用 5.1 的 engine 时
     应改成 yolov8，否则类别/得分解析不对。
  b) config/homography.yaml 出厂 calibrated: false，必须现场标定（第 4 节）。

--------------------------------------------------------------------------------
与原教程的差异（本次改动）
--------------------------------------------------------------------------------
  1. ~/songling-code → ~/catkin_ws（本车工作区；原路径在工控机上不存在）
  2. catkin_make --pkg <包> → catkin_make（catkin_make 无 --pkg 选项）
  3. 模型路径去掉「/home/你的用户名/models/cone.??」占位符，改为本车实际 engine 路径
  4. _output_file 由 $(rospack find ...) 改为绝对路径（未 source 时会写失败）
  5. 补上第 1 步 chmod +x 和"先标定再跑节点"的前置说明
  6. 四个脚本 shebang 由 python3 改为 python（2.7），并改为 py2/py3 兼容写法
     （原代码用了 subprocess.run、inspect.signature、yaml sort_keys，2.7 下会报错）
  7. 增加排障表与已知待办
