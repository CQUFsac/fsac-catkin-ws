#!/usr/bin/env bash
# rec_screen.sh —— 工控机内录屏（面向"两窗口"：rviz + CAN 终端），可烧入时间戳
#
# 用法:
#   ./rec_screen.sh                       # 录整屏，文件名带时间戳，按 q 或 Ctrl-C 停
#   ./rec_screen.sh --seconds 30          # 只录 30 秒（第一次试录用这个）
#   ./rec_screen.sh --no-ts               # 不烧时间戳
#   ./rec_screen.sh --font /path/x.ttf    # 手动指定时间戳用的字体
#   ./rec_screen.sh --fps 10 --width 1280 # 更省 CPU / 更小文件
#   ./rec_screen.sh --display :0 --out ~/a11_video
#
# 三重自检（任何一项不通过只降级、不罢工）:
#   1) 显示号：$DISPLAY 不可用时自动试 :0 :1 :2 :3 :10 :1001
#   2) 时间戳：确认有 drawtext 滤镜 + 找得到字体，并**试编 1 秒**验证滤镜串；否则自动不烧
#   3) 编码器：h264_nvenc → h264_nvmpi → libx264 各**试编 1 秒**，能用哪个用哪个
#
# 停止：在终端里按 q（或 Ctrl-C）—— ffmpeg 会正常封文件。**别用 kill -9**。
#
# 2026-10-13 修复：原来把参数拼成一个字符串再用 $VAR 展开，drawtext 文本里的空格
#   会把 -vf 的值拆成两个参数（后半截被当成输出文件名 ⇒ "Unable to find a suitable
#   output format"）。现在改用 bash 数组传参，空格不再需要靠引号赌运气。
#
# ⚠️ 未在工控机做过完整实测（本机没有 ffmpeg、x11grab 是 Linux 专有）。

set -u

OUTDIR="$HOME/a11_video"
FPS=15
CRF=28
WIDTH=0              # 0 = 原始分辨率
EXT="mp4"
FORCE_DISPLAY=""
FORCE_FONT=""
USE_TS=1
SECONDS_LIMIT=""

while [ $# -gt 0 ]; do
  case "$1" in
    --out)     shift; OUTDIR="${1:-$OUTDIR}" ;;
    --fps)     shift; FPS="${1:-15}" ;;
    --crf)     shift; CRF="${1:-28}" ;;
    --width)   shift; WIDTH="${1:-0}" ;;
    --ext)     shift; EXT="${1:-mp4}" ;;
    --display) shift; FORCE_DISPLAY="${1:-}" ;;
    --font)    shift; FORCE_FONT="${1:-}" ;;
    --seconds) shift; SECONDS_LIMIT="${1:-}" ;;
    --no-ts)   USE_TS=0 ;;
    -h|--help) sed -n '2,28p' "$0"; exit 0 ;;
    *) printf 'unknown option: %s\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

say() { printf '[%s] %s\n' "$(date '+%F %T')" "$*"; }
die() { printf '[%s] ERROR: %s\n' "$(date '+%F %T')" "$*" >&2; exit 1; }

# ------------------------------------------------------------------ 0. 工具
command -v ffmpeg >/dev/null 2>&1 || die "找不到 ffmpeg。先执行：sudo apt install ffmpeg"
mkdir -p "$OUTDIR" || die "无法创建输出目录 $OUTDIR"

exec 9>"$OUTDIR/.rec_screen.lock" || die "无法打开锁文件"
if ! flock -n 9; then
  say "已有一个 rec_screen 在跑（$OUTDIR/.rec_screen.lock），本次退出"
  exit 0
fi

# ------------------------------------------------------------------ 1. 显示号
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

command -v xdpyinfo >/dev/null 2>&1 || die "没有 xdpyinfo（sudo apt install x11-utils）—— 取不到屏幕分辨率"
if D="$(detect_display)"; then
  say "显示号 = $D"
else
  die "找不到可用的 X 显示。请在 NoMachine 会话的终端里 echo \$DISPLAY 看真实值，再用 --display 指定"
fi

GEOM="$(xdpyinfo -display "$D" 2>/dev/null | awk '/dimensions:/ {print $2; exit}')"
[ -n "$GEOM" ] || die "取不到屏幕分辨率"
say "屏幕分辨率 = $GEOM（录制偏移 0,0）"

# 低分辨率告警：这几乎总是"抓错了屏"
case "$GEOM" in
  640x480|800x600|1024x768)
    say "⚠️ 分辨率只有 $GEOM —— 这通常是【没接显示器 / 没有图形会话】时的默认值，"
    say "   很可能不是你正在看的那个桌面。请在你的桌面终端里执行："
    say "     echo \$DISPLAY ; xdpyinfo | grep dimensions"
    say "   若那里显示的分辨率更大，就用 ./rec_screen.sh --display :N 指定那一块屏。"
    ;;
esac

# ------------------------------------------------------------------ 2. 时间戳叠加
TS_FILTER=""
if [ "$USE_TS" = "1" ]; then
  if ffmpeg -hide_banner -filters 2>/dev/null | grep -qw drawtext; then
    FONT=""
    if [ -n "$FORCE_FONT" ]; then
      if [ -f "$FORCE_FONT" ]; then FONT="$FORCE_FONT"; else say "时间戳：--font 指定的文件不存在：$FORCE_FONT"; fi
    fi
    if [ -z "$FONT" ]; then
      for f in /usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf \
               /usr/share/fonts/truetype/dejavu/DejaVuSans.ttf \
               /usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf \
               /usr/share/fonts/truetype/ubuntu/UbuntuMono-R.ttf \
               /usr/share/fonts/truetype/ubuntu-font-family/UbuntuMono-R.ttf; do
        [ -f "$f" ] && { FONT="$f"; break; }
      done
    fi
    if [ -z "$FONT" ] && command -v find >/dev/null 2>&1; then
      FONT="$(find /usr/share/fonts /usr/local/share/fonts -name '*.ttf' 2>/dev/null | head -n 1)"
    fi
    if [ -n "$FONT" ]; then
      TS_TEXT='%{localtime\:%Y-%m-%d %H\:%M\:%S}'
      TRY_FILTER="drawtext=fontfile=${FONT}:text='${TS_TEXT}':x=w-tw-24:y=h-th-24:fontsize=30:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=8"
      if timeout 25 ffmpeg -hide_banner -loglevel error -nostdin \
           -f lavfi -i testsrc=size=320x240:rate=10 -t 1 -vf "$TRY_FILTER" -f null - >/dev/null 2>&1; then
        TS_FILTER="$TRY_FILTER"
        say "时间戳：开启（右下角，字体 $FONT）"
      else
        say "时间戳：滤镜试编失败 ⇒ 本次不烧时间戳（candump 的 -t a 仍带时间）"
      fi
    else
      say "时间戳：没找到任何字体 ⇒ 本次不烧时间戳"
      say "        想烧就装一个：sudo apt install fonts-dejavu-core，或用 --font 指定一个 ttf"
      say "        （不装也行：candump 的 -t a 本身就带时间，画面里能直接看到）"
    fi
  else
    say "时间戳：这个 ffmpeg 没编译 drawtext 滤镜 ⇒ 本次不烧时间戳"
  fi
else
  say "时间戳：按要求关闭（--no-ts）"
fi

# ------------------------------------------------------------------ 3. 编码器实测降级
try_enc() {
  timeout 25 ffmpeg -hide_banner -loglevel error -nostdin \
    -f lavfi -i testsrc=size=320x240:rate=10 -t 1 "$@" -f null - >/dev/null 2>&1
}
ENC_NAME=""; ENC_ARGS=()
if try_enc -c:v h264_nvenc -preset p1 -cq "$CRF"; then
  ENC_NAME="h264_nvenc（硬件）"; ENC_ARGS=( -c:v h264_nvenc -preset p1 -cq "$CRF" )
elif try_enc -c:v h264_nvmpi; then
  ENC_NAME="h264_nvmpi（Jetson 硬件）"; ENC_ARGS=( -c:v h264_nvmpi )
elif try_enc -c:v libx264 -preset ultrafast -crf "$CRF"; then
  ENC_NAME="libx264 ultrafast（CPU）"; ENC_ARGS=( -c:v libx264 -preset ultrafast -crf "$CRF" )
else
  die "三种编码器都试编失败，请先手动确认：ffmpeg -version"
fi
say "编码器 = $ENC_NAME"

# ------------------------------------------------------------------ 4. 组参数（**用数组**，不靠引号赌空格）
VF=""
if [ "$WIDTH" -gt 0 ] 2>/dev/null; then VF="scale=${WIDTH}:-2"; fi
if [ -n "$TS_FILTER" ]; then
  if [ -n "$VF" ]; then VF="${VF},${TS_FILTER}"; else VF="$TS_FILTER"; fi
fi

OUT="$OUTDIR/rec_$(date +%Y%m%d_%H%M%S).$EXT"
FF=( -hide_banner -loglevel warning -thread_queue_size 1024
     -f x11grab -draw_mouse 0 -framerate "$FPS" -video_size "$GEOM" -i "${D}+0,0" )
if [ -n "$VF" ]; then FF+=( -vf "$VF" ); fi
FF+=( "${ENC_ARGS[@]}" -pix_fmt yuv420p )
if [ -n "$SECONDS_LIMIT" ]; then FF+=( -t "$SECONDS_LIMIT" ); fi
FF+=( "$OUT" )

# ------------------------------------------------------------------ 5. 开录
say "==================== 开始录制 ===================="
say "文件：$OUT"
say "参数：${FPS}fps  ${GEOM}  crf/cq=$CRF  格式 .$EXT"
[ -n "$SECONDS_LIMIT" ] && say "限时：${SECONDS_LIMIT} 秒"
say "实际命令（出问题可复制去单独调）："
say "  ffmpeg ${FF[*]}"
cat <<'EOF'
停止方法：在**这个终端**里按 q，或按 Ctrl-C（ffmpeg 会正常封文件）
不要用 kill -9 —— mp4 会变成播不了的残件
提示：把 rviz 摆左半屏、CAN 终端摆右半屏；终端字体放大到 Ctrl+Shift+'+' 最大
EOF
say "================================================="

T0=$(date +%s)
ffmpeg "${FF[@]}"
RC=$?
ELAPSED=$(( $(date +%s) - T0 ))

say "ffmpeg 退出码 = $RC（运行 ${ELAPSED}s）"
if [ "$RC" -ne 0 ] && [ "$ELAPSED" -le 3 ]; then
  say "启动即失败 ⇒ 优先怀疑：① 显示号/分辨率不是你在看的那块屏（用 --display 指定）"
  say "                        ② X 权限（export XAUTHORITY=\$HOME/.Xauthority）"
  say "                        ③ 滤镜参数（看上面 ffmpeg 的报错原文）"
fi

if [ -s "$OUT" ]; then
  ls -lh "$OUT"
  command -v ffprobe >/dev/null 2>&1 && \
    say "时长 = $(ffprobe -v error -show_entries format=duration -of default=nw=1:nk=1 "$OUT" 2>/dev/null) s"
  say "自检：ffplay \"$OUT\" 看一遍 —— 两个窗口都在、时间戳可读、画面不黑"
else
  say "⚠️ 文件不存在或 0 字节：看上面 ffmpeg 的报错原文（脚本已把完整命令打印出来了）"
fi
