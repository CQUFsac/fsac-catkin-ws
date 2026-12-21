#!/usr/bin/env bash
# a11_render_split.sh —— 把三路素材拼成 A11 要求的"分窗格"成片（第二版：支持三路）
#
# 用法:
#   ./a11_render_split.sh -a <第三人称> -b <手机第一视角> [-c <屏录虚拟视角>] -o <输出.mp4> \
#                         [-sa 秒] [-sb 秒] [-sc 秒] [-W 1920]
#
#   -a   第三人称（外部相机，含音频）—— 必填
#   -b   第一视角（车载手机/运动相机）—— 必填
#   -c   虚拟视角（a11_record.sh 产出的 screen_record.mp4）—— 可选；不给就是两格布局
#   -o   输出文件 —— 必填
#   -sa/-sb/-sc  各自裁掉开头多少秒（把三路的"同步标记"对齐到同一时刻）
#   -W   成片宽度，默认 1920（高度按 16:9 自动取 1080）
#
# 布局（给 -c 时）:
#   ┌───────────────┬─────────┐
#   │               │   B     │
#   │      A        ├─────────┤
#   │               │   C     │
#   └───────────────┴─────────┘
#   A 占左 2/3（面积最大、第三人称主镜头），右侧上 B 下 C。
#   每格用 force_original_aspect_ratio + pad 做等比缩放加黑边，因此三路画幅比例不同也能拼。
#
# 规则约束（A11.1.3）:
#   * 只做等比缩放 + 拼接；不变速、不加特效、不遮挡。
#   * 音轨取 A（外部机位）；若 A 没声音，可自行改用 -map 1:a。
#   * 成片总长必须 <= 150 秒（脚本会检查）。
#
# ⚠️ 未在工控机实测过 ffmpeg 命令；首次使用请先用短视频验证。

set -u

A=""; B=""; C=""; OUT=""; SA=""; SB=""; SC=""; W="1920"

while [ $# -gt 0 ]; do
  case "$1" in
    -a)  shift; A="${1:-}" ;;
    -b)  shift; B="${1:-}" ;;
    -c)  shift; C="${1:-}" ;;
    -o)  shift; OUT="${1:-}" ;;
    -sa) shift; SA="${1:-}" ;;
    -sb) shift; SB="${1:-}" ;;
    -sc) shift; SC="${1:-}" ;;
    -W)  shift; W="${1:-1920}" ;;
    -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
    *)   printf 'unknown option: %s\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

say() { printf '%s\n' "$*"; }

[ -n "$A" ] && [ -n "$B" ] && [ -n "$OUT" ] || { say "缺参数，见 --help"; exit 2; }
[ -f "$A" ] || { say "找不到 A(第三人称): $A"; exit 1; }
[ -f "$B" ] || { say "找不到 B(第一视角): $B"; exit 1; }
if [ -n "$C" ] && [ ! -f "$C" ]; then say "找不到 C(屏录): $C"; exit 1; fi
command -v ffmpeg >/dev/null 2>&1 || { say "找不到 ffmpeg（sudo apt install ffmpeg）"; exit 1; }

# 尺寸（全取偶数，避免 yuv420p pad 失败）
W=$(( W / 2 * 2 ))
H=$(( W * 9 / 16 / 2 * 2 ))
RW=$(( W / 3 / 2 * 2 ))
LW=$(( W - RW ))
RH=$(( H / 2 / 2 * 2 ))

SSA=""; SSB=""; SSC=""
[ -n "$SA" ] && SSA="-ss $SA"
[ -n "$SB" ] && SSB="-ss $SB"
[ -n "$SC" ] && SSC="-ss $SC"

say "A(第三人称) = $A  ${SA:+（裁头 ${SA}s）}"
say "B(第一视角) = $B  ${SB:+（裁头 ${SB}s）}"
[ -n "$C" ] && say "C(虚拟视角) = $C  ${SC:+（裁头 ${SC}s）}"
say ""

if [ -n "$C" ]; then
  say "布局: A 占左侧 ${LW}x${H}，右侧上 B 下 C 各 ${RW}x${RH} => 成片 ${W}x${H}"
  FC="[0:v]scale=${LW}:${H}:force_original_aspect_ratio=decrease,pad=${LW}:${H}:(ow-iw)/2:(oh-ih)/2,setsar=1[a];"
  FC="${FC}[1:v]scale=${RW}:${RH}:force_original_aspect_ratio=decrease,pad=${RW}:${RH}:(ow-iw)/2:(oh-ih)/2,setsar=1[b];"
  FC="${FC}[2:v]scale=${RW}:${RH}:force_original_aspect_ratio=decrease,pad=${RW}:${RH}:(ow-iw)/2:(oh-ih)/2,setsar=1[c];"
  FC="${FC}[b][c]vstack=inputs=2[bc];[a][bc]hstack=inputs=2[v]"
  ffmpeg -hide_banner -y $SSA -i "$A" $SSB -i "$B" $SSC -i "$C" \
    -filter_complex "$FC" \
    -map "[v]" -map 0:a? \
    -c:v libx264 -preset medium -crf 18 -pix_fmt yuv420p \
    -c:a aac -b:a 128k -movflags +faststart \
    "$OUT"
else
  LW2=$(( W / 2 / 2 * 2 ))
  RW2=$(( W - LW2 ))
  say "布局: 两格并排（没有给 -c）A ${LW2}x${H} | B ${RW2}x${H} => 成片 ${W}x${H}"
  FC="[0:v]scale=${LW2}:${H}:force_original_aspect_ratio=decrease,pad=${LW2}:${H}:(ow-iw)/2:(oh-ih)/2,setsar=1[a];"
  FC="${FC}[1:v]scale=${RW2}:${H}:force_original_aspect_ratio=decrease,pad=${RW2}:${H}:(ow-iw)/2:(oh-ih)/2,setsar=1[b];"
  FC="${FC}[a][b]hstack=inputs=2[v]"
  ffmpeg -hide_banner -y $SSA -i "$A" $SSB -i "$B" \
    -filter_complex "$FC" \
    -map "[v]" -map 0:a? \
    -c:v libx264 -preset medium -crf 18 -pix_fmt yuv420p \
    -c:a aac -b:a 128k -movflags +faststart \
    "$OUT"
fi
RC=$?

if [ "$RC" -ne 0 ]; then
  say ""
  say "ffmpeg 失败（退出码 $RC）。常见原因："
  say "  * -sa/-sb/-sc 裁到的时间点超出了素材长度"
  say "  * 某路素材不是视频流（例如误把 .png 传进来）"
  say "  * 输出目录不可写"
  exit "$RC"
fi

say ""
say "== 完成: $OUT =="
ls -lh "$OUT"

if command -v ffprobe >/dev/null 2>&1; then
  D="$(ffprobe -v error -show_entries format=duration -of default=nw=1:nk=1 "$OUT" 2>/dev/null)"
  if [ -n "$D" ]; then
    say "成片时长: ${D} s"
    awk -v d="$D" 'BEGIN {
      if (d + 0 > 150) printf "⚠️  超过 A11 的 150 秒上限，需要用 -sa/-sb/-sc 把首尾裁到 150s 以内\n";
      else printf "✅ 时长在 150 秒以内\n";
    }'
  else
    say "[warn] ffprobe 读不到时长，请手工确认 <= 150 s"
  fi
  say ""
  say "自检（对着 A11.1.3 逐条过）:"
  say "  * 三格都连续、横屏、无变速/特效   -> 人工看一遍"
  say "  * 三格时间对齐（看同步标记那一下）-> 逐帧停一下确认"
  say "  * 音轨还在、能听见待驶鸣笛        -> ffplay \"$OUT\" 听一遍"
  say "  * 结尾是由 EBS 停车、蓝灯闪烁可见 -> 人工看一遍"
fi
