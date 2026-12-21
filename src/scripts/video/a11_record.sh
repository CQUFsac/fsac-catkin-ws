#!/usr/bin/env bash
# a11_record.sh —— A11 无人车跑动视频录制（第三版：车上无雷达；虚拟视角=规划路径+实际轨迹）
#
# 用法:
#   ./a11_record.sh [输出目录] [--rviz] [--audio] [--d435] [--no-bag] [--fps N] [--dry-run]
#
#   默认输出目录: ~/a11_video/<时间戳>/
#   --audio    屏录同时录系统音频（自动试 pulse -> alsa）。用于三路"按声音对齐"，
#              并且让 C 自己带音轨。工控机没有麦克风时会自动降级为"只有画面"。
#   --rviz     让本脚本自己开一个 rviz。**一般不要加**：U 型循迹由
#              `roslaunch scout_imu_ins imu_ins_uturn.launch` 拉起时已经自带 rviz（用 uturn_path.rviz），
#              再加 --rviz 会多开一个窗口。只在"rviz 由本脚本统一管理"时才用。
#   --d435     顺带起 d435_image_pub.py（发 /camera/color/image_raw）。
#              只有车上确实有 D435、想把它当"感知画面"或补任务 1/3 的相机输入时才加。
#   --no-bag   不录 rosbag（只屏录）
#   --fps N    屏录帧率，默认 30
#   --dry-run  只做自检，不启动任何录制
#
# 视角分工（A11.1.3）:
#   A 第三人称 = 外部相机（含音频，一次开机到底）
#   B 第一视角 = 车载手机/运动相机（横屏、独立录制、含音频）
#   C 虚拟视角 = 本脚本的屏录（rviz 窗口 + 毫秒时钟窗口）
#               内容 = 规划路径(绿线) + 实际轨迹/位姿。**车上无雷达 ⇒ 没有点云**。
#   => A/B 靠"拍手+闪光"物理标记对齐；C 靠屏幕上的毫秒时钟"打板"或音频对齐。
#      详见 02_三视角同步录制方案.md、03_虚拟视角与U型路径.md
#
# 只在工控机的图形会话(NoMachine)里运行；不会启动 roscore / 车控节点 / U 型循迹。
# ⚠️ 未在工控机实测。请先跑 --dry-run 看自检结果, 并首次试录一遍。

set -u

OUTDIR=""
USE_RVIZ=0
USE_AUDIO=0
USE_D435=0
USE_BAG=1
FPS=30
DRY=0

while [ $# -gt 0 ]; do
  case "$1" in
    --rviz)    USE_RVIZ=1 ;;
    --audio)   USE_AUDIO=1 ;;
    --d435)    USE_D435=1 ;;
    --no-bag)  USE_BAG=0 ;;
    --dry-run) DRY=1 ;;
    --fps)     shift; FPS="${1:-30}" ;;
    -h|--help) sed -n '2,32p' "$0"; exit 0 ;;
    -*)        printf 'unknown option: %s\n' "$1" >&2; exit 2 ;;
    *)         OUTDIR="$1" ;;
  esac
  shift
done

say() { printf '%s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
[ -n "$OUTDIR" ] || OUTDIR="$HOME/a11_video/$(date +%Y%m%d_%H%M%S)"

BAG_PID=""; FF_PID=""; RVIZ_PID=""; D435_PID=""
AUDIO_OK=0
AUDIO_FMT=""

say "===================== A11 录制自检 ====================="

# --- 1. 图形会话 -------------------------------------------------------------
[ -n "${DISPLAY:-}" ] || die "没有 DISPLAY —— 必须在工控机的图形会话(NoMachine)里运行本脚本"
say "[ok]   DISPLAY=$DISPLAY"

# --- 2. 必需工具 -------------------------------------------------------------
if command -v ffmpeg >/dev/null 2>&1; then
  say "[ok]   ffmpeg = $(command -v ffmpeg)"
else
  die "找不到 ffmpeg。请先执行: sudo apt install ffmpeg"
fi

if command -v rosbag >/dev/null 2>&1; then
  say "[ok]   rosbag = $(command -v rosbag)"
else
  say "[缺]   rosbag —— 本次将只屏录、不录备份 bag"
  USE_BAG=0
fi

# --- 3. 分辨率（x11grab 必须与 X 屏幕一致） ----------------------------------
GEOM="1920x1080"
if command -v xdpyinfo >/dev/null 2>&1; then
  G="$(xdpyinfo 2>/dev/null | awk '/dimensions:/ {print $2; exit}')"
  [ -n "$G" ] && GEOM="$G"
  say "[ok]   屏幕分辨率 = $GEOM"
else
  say "[warn] 没有 xdpyinfo，分辨率回退为 $GEOM（若与实际不符，屏录会裁切/失败）"
fi

# --- 4. 音频（可选；先试 pulse 再试 alsa，各录 1 秒做预检） -------------------
if [ "$USE_AUDIO" = "1" ]; then
  for fmt in pulse alsa; do
    if timeout 8 ffmpeg -hide_banner -loglevel error -f "$fmt" -i default -t 1 -f null - >/dev/null 2>&1; then
      AUDIO_OK=1; AUDIO_FMT="$fmt"; break
    fi
  done
  if [ "$AUDIO_OK" = "1" ]; then
    say "[ok]   音频采集可用: -f $AUDIO_FMT -i default（用于三路按声音对齐）"
  else
    say "[warn] pulse / alsa 都采不到音频 —— 本次屏录只有画面。"
    say "       请改用「屏幕毫秒时钟打板」或「bag 事后渲染 C」两种对齐法（见 02_三视角同步录制方案.md §2）"
  fi
else
  say "[--]   未启用 --audio：屏录只有画面（C 的对齐请用打板法）"
fi

# --- 5. roscore / 关键话题 ---------------------------------------------------
if ! timeout 10 rostopic list >/dev/null 2>&1; then
  die "roscore 不可达（rostopic list 失败）。请确认自启动脚本已把节点拉起"
fi
TOPICS="$(timeout 15 rostopic list 2>/dev/null || true)"
say "[ok]   roscore 可达，共 $(printf '%s\n' "$TOPICS" | grep -c . ) 个话题"

MISSING=""
check_topic() {
  if printf '%s\n' "$TOPICS" | grep -qx "$1"; then
    say "  [ok] $1"
  else
    say "  [缺] $1"
    MISSING="$MISSING $1"
  fi
}

# 可选话题：只报告有无，不计入 MISSING（本次车上无雷达；相机也可能没有）
note_topic() {
  if printf '%s\n' "$TOPICS" | grep -qx "$1"; then
    say "  [有] $1"
  else
    say "  [无] $1（可选）"
  fi
}

say "-- 虚拟视角(C) 相关 --"
check_topic "/tf"
check_topic "/tf_static"
check_topic "/odom"
check_topic "/imu/data"
check_topic "/imu_ins/recorded_path"
say "       （本次车上无雷达，不检查 /rslidar_points；第三格不显示点云）"
say "-- 车控/状态相关 --"
check_topic "/cmd_vel"
check_topic "/vcu_bridge/as_state"
check_topic "/task_manager/status"
check_topic "/ami_bridge/task_id"
say "-- 感知画面（可选：取决于车上有没有相机）--"
note_topic "/camera/color/image_raw"
note_topic "/yolo_trt_debug_image"
if [ "$USE_D435" = "1" ]; then
  say "       （--d435 已开启：本脚本会起 d435_image_pub.py 发 /camera/color/image_raw）"
fi

[ -n "$MISSING" ] && say "[warn] 以下话题当前没有发布者:$MISSING   （rosbag 不会对缺失话题报错，只会少录）"
say "       ⚠️ /imu_ins/recorded_path 是 latch 话题：只有 imu_path_nav 起来之后才有。"

# --- 6. 磁盘 -----------------------------------------------------------------
mkdir -p "$OUTDIR" || die "无法创建输出目录 $OUTDIR"
AVAIL_KB="$(df -Pk "$OUTDIR" | awk 'NR==2 {print $4}')"
say "[ok]   输出目录 = $OUTDIR（可用 $(( AVAIL_KB / 1024 )) MB）"
[ "$AVAIL_KB" -lt 5242880 ] && say "[warn] 可用空间 < 5 GB，屏录 + bag 可能写满"

# --- 7. 虚拟视角的 rviz 配置 -------------------------------------------------
RVIZ_CFG=""
if [ "$USE_RVIZ" = "1" ]; then
  if command -v rospack >/dev/null 2>&1; then
    PKG="$(rospack find scout_imu_ins 2>/dev/null || true)"
    if [ -n "$PKG" ]; then
      # 优先用 U 型专用配置（规划路径 + 实际轨迹，无点云）
      if [ -f "$PKG/rviz/uturn_path.rviz" ]; then
        RVIZ_CFG="$PKG/rviz/uturn_path.rviz"
      elif [ -f "$PKG/rviz/imu_path.rviz" ]; then
        RVIZ_CFG="$PKG/rviz/imu_path.rviz"
      fi
    fi
  fi
  if [ -n "$RVIZ_CFG" ]; then
    say "[ok]   rviz 配置 = $RVIZ_CFG"
    say "       ⚠️ 确认窗口里 Time 面板已展开且字号够大（打板对齐要用它）"
  else
    say "[warn] 找不到 scout_imu_ins 的 rviz 配置 —— rviz 将以默认配置启动（需手动加显示与 Time 面板）"
  fi
fi

say "========================================================"
say ""

if [ "$DRY" = "1" ]; then
  say "== dry-run：自检结束，未启动任何录制 =="
  exit 0
fi

# --- 8. 启动各录制件 ---------------------------------------------------------
if [ "$USE_BAG" = "1" ]; then
  # 说明: 刻意不含图像话题（体积爆炸）；本次车上无雷达，也不录点云。
  #       bag 只做状态 / 轨迹 / 规划路径的备份。
  BAG_TOPICS="/rosout /tf /tf_static /imu/data /odom /scout_status /cmd_vel"
  BAG_TOPICS="$BAG_TOPICS /vcu_bridge/as_state /vcu_bridge/speed /vcu_bridge/steer_angle"
  BAG_TOPICS="$BAG_TOPICS /vcu_bridge/ebs_state /vcu_bridge/vcu_fault_code /vcu_bridge/r2d_status"
  BAG_TOPICS="$BAG_TOPICS /vcu_bridge/brake_state /vcu_bridge/steer_state"
  BAG_TOPICS="$BAG_TOPICS /vcu_bridge/hv_voltage /vcu_bridge/lv_voltage"
  BAG_TOPICS="$BAG_TOPICS /task_manager/status /task_manager/active_task /task_manager/task_done"
  BAG_TOPICS="$BAG_TOPICS /ami_bridge/task_id /ami_bridge/task_name"
  BAG_TOPICS="$BAG_TOPICS /imu_ins/recorded_path /imu_ins/path_marker /imu_ins/status"
  rosbag record -O "$OUTDIR/backup.bag" $BAG_TOPICS > "$OUTDIR/rosbag.log" 2>&1 &
  BAG_PID=$!
  say "[start] rosbag record (pid $BAG_PID) -> $OUTDIR/backup.bag"
fi

if [ "$USE_D435" = "1" ]; then
  if [ -f "$SCRIPT_DIR/d435_image_pub.py" ]; then
    python "$SCRIPT_DIR/d435_image_pub.py" > "$OUTDIR/d435.log" 2>&1 &
    D435_PID=$!
    say "[start] d435_image_pub.py (pid $D435_PID) -> /camera/color/image_raw"
  else
    say "[warn] 找不到 $SCRIPT_DIR/d435_image_pub.py —— 跳过"
  fi
fi

if [ "$USE_RVIZ" = "1" ]; then
  if [ -n "$RVIZ_CFG" ]; then
    rosrun rviz rviz -d "$RVIZ_CFG" > "$OUTDIR/rviz.log" 2>&1 &
  else
    rosrun rviz rviz > "$OUTDIR/rviz.log" 2>&1 &
  fi
  RVIZ_PID=$!
  say "[start] rviz (pid $RVIZ_PID) —— 摆好窗口即可（规划路径/轨迹会自己出现，无需加点云）"
fi

sleep 2

date '+%Y-%m-%d %H:%M:%S' > "$OUTDIR/start_walltime.txt"

# 屏录。注意: 刻意不加 -shortest —— 音频中途掉线时不能让视频录制跟着提前结束。
if [ "$AUDIO_OK" = "1" ]; then
  ffmpeg -hide_banner -loglevel warning -y \
    -thread_queue_size 1024 -f x11grab -draw_mouse 0 -framerate "$FPS" -video_size "$GEOM" -i "$DISPLAY" \
    -thread_queue_size 1024 -f "$AUDIO_FMT" -i default \
    -map 0:v -map 1:a \
    -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p \
    -c:a aac -b:a 128k \
    "$OUTDIR/screen_record.mp4" > "$OUTDIR/ffmpeg.log" 2>&1 &
else
  ffmpeg -hide_banner -loglevel warning -y \
    -thread_queue_size 1024 -f x11grab -draw_mouse 0 -framerate "$FPS" -video_size "$GEOM" -i "$DISPLAY" \
    -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p \
    "$OUTDIR/screen_record.mp4" > "$OUTDIR/ffmpeg.log" 2>&1 &
fi
FF_PID=$!
say "[start] 屏录 (pid $FF_PID) -> $OUTDIR/screen_record.mp4   [$GEOM @ ${FPS}fps 音频=$([ "$AUDIO_OK" = "1" ] && echo "$AUDIO_FMT" || echo 无)]"
say ""

cat <<'EOF'
------------------------- 请按这个顺序做 -------------------------
【0】摆车：车头对准 U 型第一段直道方向（回放以"起 replay 那一刻"的位姿为原点）
     手机(B) 横屏夹好并开始录像（飞行模式、锁 AE/AF、全程不碰）
     第三人称相机(A) 开始连续录像（含音频，中途不关机）
【1】起 U 型循迹 + 虚拟视角 rviz（另开终端，车此时不会动）：
       roslaunch scout_imu_ins imu_ins_uturn.launch replay_speed:=0.5
     判据：rviz 里出现绿色 U 型线
【2】打板（把 C 拉进同一条时间轴，只做一次）
     让 A 在【同一段连续录制】里：
       (a) 先凑近拍一下显示器 —— 画面里要能看清毫秒时钟读数
       (b) 再走到车前，拍手 + 闪灯 3 次（手机(B) 也拍得到这 3 次）
     => A 与 B 靠这 3 次标记对齐；C 靠 (a) 里的屏幕时钟锚定
【3】触发循迹（定原点、开始发 /cmd_vel；门控未开 ⇒ 车仍不动）：
       rosservice call /imu_ins/start_replay
【4】走 AS Ready 流程 -> VCU 给 Go（门控打开）-> 车按 U 型行驶
【5】回程末段仍在动时，按 RES 上的 EBS 按钮 -> 车由 EBS 停住 -> AS Emergency
     蓝灯闪烁 + 蜂鸣 8-10 秒（此时不要关 TS）
【6】先停手机录像（保持整段连续）-> 回到本终端按 ENTER 停止录制
------------------------------------------------------------------
EOF

# --- 9. 收尾（SIGINT 让 ffmpeg / rosbag 正常封文件） -------------------------
stop_all() {
  say ""
  say "== 停止录制 =="
  for p in ${FF_PID:-} ${BAG_PID:-} ${D435_PID:-} ${RVIZ_PID:-}; do
    [ -n "$p" ] && kill -INT "$p" 2>/dev/null && say "  SIGINT -> pid $p"
  done
  sleep 3
  for p in ${FF_PID:-} ${BAG_PID:-} ${D435_PID:-} ${RVIZ_PID:-}; do
    [ -n "$p" ] && kill -0 "$p" 2>/dev/null && kill -TERM "$p" 2>/dev/null
  done
  sleep 1
}
# trap 要在等待 ENTER 之前装好：否则录制中按 Ctrl-C 会留下 ffmpeg / rosbag 孤儿进程
trap 'stop_all; exit 130' INT TERM

read -r _DUMMY || true
stop_all

say ""
say "== 产物 =="
ls -lh "$OUTDIR"
say ""
command -v ffprobe >/dev/null 2>&1 && \
  say "屏录时长: $(ffprobe -v error -show_entries format=duration -of default=nw=1:nk=1 "$OUTDIR/screen_record.mp4" 2>/dev/null) s"
say ""
say "下一步："
say "  1) 检查 bag 完整性: rosbag info \"$OUTDIR/backup.bag\""
say "  2) 把手机录像导出为原始文件（不要用剪辑软件二次处理）"
say "  3) 分窗格拼接: ./a11_render_split.sh -a <第三人称视频> -b <手机第一视角> -c \"$OUTDIR/screen_record.mp4\" -o A11_final.mp4"
say "  4) 逐条过 01_录制编排与检查清单.md 的 §4.6 收工质检"
