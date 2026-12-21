#!/usr/bin/env bash
# autorec.sh —— 工控机自动录屏：分段 + 滚动删旧 + 自动等 X 就绪 + 编码器自动降级
#
# 用法:
#   ./autorec.sh                                  # 前台跑（Ctrl-C 停止）；随开机自动跑见 05_自动录屏.md
#   ./autorec.sh --fps 10 --width 960 --seg 300 --keep 12
#   ./autorec.sh --display :0 --out "$HOME/a11_video/auto"
#   ./autorec.sh --ext mp4                        # 默认 mkv（被杀/断电也不容易整段损坏）
#   ./autorec.sh --offset 0,0 --geom 1920x1080    # 只录屏幕左上角一块
#
# 设计要点（都是踩过的坑）:
#   * 开机自启时图形会话可能还没起来 ⇒ 脚本**一直等**，每 30 s 打一行日志，
#     直到能连上 X 再开录（所以可以放心塞进开机自启动）。
#   * 编码器按 h264_nvenc -> h264_nvmpi -> libx264 顺序**各试编 1 秒实测**，
#     能用哪个用哪个（Jetson 上常常是 nvmpi 而不是 nvenc）。
#   * 分段 + 只保留最近 --keep 段 ⇒ 不会把磁盘写满。
#   * 单实例锁：重复启动直接退出，不会开出两个录制进程。
#   * 段名带时间戳（rec_YYYYmmdd_HHMMSS）⇒ 事后按时间戳就能定位某次测试。
#
# ⚠️ 未在工控机实测。首次跑请照 05_自动录屏.md 的"自检三步"来。

set -u

FPS=15
SEG=300          # 每段秒数
KEEP=12          # 保留最近多少段（滚动删除更旧的）
WIDTH=1280       # 缩放宽度；0 = 原始分辨率
CRF=28           # 质量（越小越清晰、文件越大）；libx264 用 crf，nv 系用 cq
OUTDIR="$HOME/a11_video/auto"
FORCE_DISPLAY=""
OFFSET="0,0"
GEOM=""          # 空 = 自动取屏幕分辨率
EXT="mkv"
MARKFILE=""

while [ $# -gt 0 ]; do
  case "$1" in
    --fps)     shift; FPS="${1:-15}" ;;
    --seg)     shift; SEG="${1:-300}" ;;
    --keep)    shift; KEEP="${1:-12}" ;;
    --width)   shift; WIDTH="${1:-1280}" ;;
    --crf)     shift; CRF="${1:-28}" ;;
    --out)     shift; OUTDIR="${1:-$OUTDIR}" ;;
    --display) shift; FORCE_DISPLAY="${1:-}" ;;
    --offset)  shift; OFFSET="${1:-0,0}" ;;
    --geom)    shift; GEOM="${1:-}" ;;
    --ext)     shift; EXT="${1:-mkv}" ;;
    --mark)    shift; MARKFILE="${1:-}" ;;
    -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
    *) printf 'unknown option: %s\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

say() { printf '[%s] %s\n' "$(date '+%F %T')" "$*"; }
die() { printf '[%s] ERROR: %s\n' "$(date '+%F %T')" "$*" >&2; exit 1; }

# ---------------------------------------------------------------- 单实例锁
mkdir -p "$OUTDIR" || die "无法创建输出目录 $OUTDIR"
exec 9>"$OUTDIR/.autorec.lock" || die "无法打开锁文件"
if ! flock -n 9; then
  say "已有 autorec 实例在跑（$OUTDIR/.autorec.lock），本次直接退出"
  exit 0
fi

# ---------------------------------------------------------------- 前置工具
command -v ffmpeg >/dev/null 2>&1 || die "找不到 ffmpeg。请先：sudo apt install ffmpeg"
command -v xdpyinfo >/dev/null 2>&1 || say "警告：没有 xdpyinfo，无法自动探测显示号/分辨率"

# ---------------------------------------------------------------- 等 X 就绪
detect_display() {
  local d
  if [ -n "$FORCE_DISPLAY" ]; then
    xdpyinfo -display "$FORCE_DISPLAY" >/dev/null 2>&1 && { printf '%s' "$FORCE_DISPLAY"; return 0; }
    return 1
  fi
  for d in "${DISPLAY:-}" :0 :1 :2 :3 :10 :1001; do
    [ -n "$d" ] || continue
    xdpyinfo -display "$d" >/dev/null 2>&1 && { printf '%s' "$d"; return 0; }
  done
  return 1
}

say "等待图形会话（X）就绪 …… 输出目录 $OUTDIR"
WAITED=0
while true; do
  if D="$(detect_display)"; then
    say "找到可用显示：$D"
    break
  fi
  sleep 5
  WAITED=$((WAITED + 5))
  if [ $((WAITED % 30)) -eq 0 ]; then
    say "还没等到 X（已等 ${WAITED}s）。若你正在 NoMachine 里操作，请在会话终端里执行 echo \$DISPLAY 看看是几号，然后 --display 指定它"
  fi
done

GEOM="$(xdpyinfo -display "$D" 2>/dev/null | awk '/dimensions:/ {print $2; exit}')"
[ -n "$GEOM" ] || GEOM="1920x1080"
say "屏幕分辨率：$GEOM（录制偏移 $OFFSET）"

# ---------------------------------------------------------------- 编码器实测降级
try_encoder() {
  timeout 20 ffmpeg -hide_banner -loglevel error -nostdin \
    -f lavfi -i testsrc=size=320x240:rate=10 -t 1 $1 -f null - >/dev/null 2>&1
}

ENC_NAME=""; ENC_ARGS=""
if try_encoder "-c:v h264_nvenc -preset p1 -cq $CRF"; then
  ENC_NAME="h264_nvenc（硬件）"; ENC_ARGS="-c:v h264_nvenc -preset p1 -cq $CRF"
elif try_encoder "-c:v h264_nvmpi -qmin 1 -qmax 51"; then
  ENC_NAME="h264_nvmpi（Jetson 硬件）"; ENC_ARGS="-c:v h264_nvmpi"
elif try_encoder "-c:v libx264 -preset ultrafast -crf $CRF"; then
  ENC_NAME="libx264 ultrafast（CPU）"; ENC_ARGS="-c:v libx264 -preset ultrafast -crf $CRF"
else
  die "三种编码器都试编失败；请手动确认 ffmpeg 是否可用（ffmpeg -version）"
fi
say "编码器：$ENC_NAME"

SCALE_ARGS=""
if [ "$WIDTH" -gt 0 ] 2>/dev/null; then
  SCALE_ARGS="-vf scale=${WIDTH}:-2"
fi

# ---------------------------------------------------------------- 滚动删旧
clean_old() {
  local n
  n="$(ls -1t "$OUTDIR"/rec_*."$EXT" 2>/dev/null | wc -l)"
  if [ "$n" -gt "$KEEP" ]; then
    ls -1t "$OUTDIR"/rec_*."$EXT" | tail -n +$((KEEP + 1)) | while read -r f; do
      rm -f -- "$f" && say "删除旧段：$(basename "$f")"
    done
  fi
}

(
  while true; do
    sleep 30
    clean_old
  done
) &
CLEAN_PID=$!

# ---------------------------------------------------------------- 开始录
say "开始录屏：${FPS}fps，每段 ${SEG}s，保留最近 ${KEEP} 段，格式 .$EXT"
[ -n "$MARKFILE" ] && printf '%s autorec start | %s | %s\n' "$(date '+%F %T')" "$D" "$GEOM" >> "$MARKFILE"

ffmpeg -hide_banner -loglevel warning -nostdin \
  -thread_queue_size 1024 \
  -f x11grab -draw_mouse 0 -framerate "$FPS" -video_size "$GEOM" -i "${D}+${OFFSET}" \
  $SCALE_ARGS $ENC_ARGS -pix_fmt yuv420p \
  -f segment -segment_time "$SEG" -reset_timestamps 1 -strftime 1 \
  "$OUTDIR/rec_%Y%m%d_%H%M%S.$EXT" &
FF_PID=$!

cleanup() {
  say "收到退出信号，停止录制 ……"
  kill -INT "$FF_PID" 2>/dev/null
  sleep 2
  kill -0 "$FF_PID" 2>/dev/null && kill -TERM "$FF_PID" 2>/dev/null
  kill "$CLEAN_PID" 2>/dev/null
  sleep 1
  say "已停止。目录内容："
  ls -lh "$OUTDIR" 2>/dev/null
}
trap 'cleanup; exit 0' INT TERM

wait "$FF_PID"
RC=$?
kill "$CLEAN_PID" 2>/dev/null
if [ "$RC" -ne 0 ]; then
  say "ffmpeg 退出码 $RC —— 常见原因：显示号不对（用 --display 指定）、X 权限（XAUTHORITY）、或磁盘满"
fi
say "录制结束（退出码 $RC）"
ls -lh "$OUTDIR" 2>/dev/null
