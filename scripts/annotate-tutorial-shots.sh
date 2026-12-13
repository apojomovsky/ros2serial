#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The tutorial annotation render: redraws the spec over the raw captures.
#
# Each section names one raw capture; every draw uses raw-capture pixels.
# Rectangles use a fixed 3px red stroke tight around the target. Each
# callout draws a filled red disc holding a white bold number plus a
# white-on-dark plate carrying the label, placed in free space next to
# its target. Arrows appear only where a label cannot sit next to its
# target. Rerun it after any re-capture; it rewrites every annotated
# image from the raws and the spec. Usage:
# annotate-tutorial-shots.sh [--spec FILE] [--raw DIR] [--out DIR]
#
# Type uses DejaVu Sans Bold, which fc-list reports in the CI image, so
# the plates render the same everywhere convert runs. The raws carry a
# 20px page offset that some viewers apply; +repage drops it so the draws
# land where every viewer shows the pixels.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

SPEC="$root/docs/images/tutorial/annotations.txt"
RAW="$root/docs/images/tutorial/raw"
OUT="$root/docs/images/tutorial"
while [ $# -gt 0 ]; do
  case $1 in
    --spec) [ $# -ge 2 ] || { echo "usage: annotate-tutorial-shots.sh [--spec FILE] [--raw DIR] [--out DIR]" >&2; exit 2; }; SPEC=$2; shift 2 ;;
    --raw) [ $# -ge 2 ] || { echo "usage: annotate-tutorial-shots.sh [--spec FILE] [--raw DIR] [--out DIR]" >&2; exit 2; }; RAW=$2; shift 2 ;;
    --out) [ $# -ge 2 ] || { echo "usage: annotate-tutorial-shots.sh [--spec FILE] [--raw DIR] [--out DIR]" >&2; exit 2; }; OUT=$2; shift 2 ;;
    -h|--help) echo "usage: annotate-tutorial-shots.sh [--spec FILE] [--raw DIR] [--out DIR]"; exit 0 ;;
    *) echo "annotate-tutorial-shots: unknown argument $1" >&2; exit 2 ;;
  esac
done
[ -f "$SPEC" ] || { echo "annotate-tutorial-shots: no spec at $SPEC" >&2; exit 2; }
[ -d "$RAW" ] || { echo "annotate-tutorial-shots: no raw dir at $RAW" >&2; exit 2; }
mkdir -p "$OUT" || exit 1

FONT=DejaVu-Sans-Bold
TEXT_SIZE=16
NUM_SIZE=18
DISC_R=14
PLATE_GAP=8
PAD_X=10
PAD_Y=6
ACCENT=#D92D20
PLATE_FILL=#202124
STROKE_W=3
ARROW_HEAD=16

font_list=$(convert -list font 2>/dev/null) || { echo "annotate-tutorial-shots: convert cannot list fonts" >&2; exit 2; }
case $font_list in
  *"Font: $FONT"*) ;;
  *) echo "annotate-tutorial-shots: font $FONT is missing" >&2; exit 2 ;;
esac

isnum() { case $1 in ''|*[!0-9]*) return 1 ;; *) return 0 ;; esac; }

shot=""
draws=()
crop=""
width=0
height=0
flush() {
  [ -n "$shot" ] || return 0
  [ -f "$RAW/$shot" ] || { echo "annotate-tutorial-shots: raw capture missing: $shot" >&2; exit 2; }
  if [ -n "$crop" ]; then
    convert "$RAW/$shot" +repage -crop "$crop" +repage "${draws[@]}" -strip "$OUT/$shot" || exit 1
  elif [ "${#draws[@]}" -gt 0 ]; then
    convert "$RAW/$shot" +repage "${draws[@]}" -strip "$OUT/$shot" || exit 1
  else
    convert "$RAW/$shot" +repage -strip "$OUT/$shot" || exit 1
  fi
  echo "annotate-tutorial-shots: $OUT/$shot"
}

arrow_head() {
  awk -v x1="$1" -v y1="$2" -v x2="$3" -v y2="$4" -v head="$ARROW_HEAD" 'BEGIN {
    dx = x2 - x1; dy = y2 - y1; len = sqrt(dx*dx + dy*dy);
    if (len < 1) { printf "%d,%d %d,%d %d,%d", x2, y2, x2, y2, x2, y2; exit }
    ux = dx / len; uy = dy / len; L = head; A = 0.45;
    c = cos(A); s = sin(A);
    ax = x2 - L*(ux*c - uy*s); ay = y2 - L*(ux*s + uy*c);
    bx = x2 - L*(ux*c + uy*s); by = y2 - L*(-ux*s + uy*c);
    printf "%d,%d %d,%d %d,%d", x2, y2, ax, ay, bx, by
  }'
}

label_size() {
  convert -font "$FONT" -pointsize "$1" "label:$2" -format "%w %h" info:
}

while IFS= read -r line || [ -n "$line" ]; do
  case $line in ''|\#*) continue ;; esac
  case $line in
    \[*\])
      flush
      shot=${line#[}
      shot=${shot%]}
      [ -n "$shot" ] || { echo "annotate-tutorial-shots: empty section name" >&2; exit 2; }
      draws=()
      crop=""
      dims=$(identify -format "%w %h" "$RAW/$shot" 2>/dev/null) || { echo "annotate-tutorial-shots: raw capture missing: $shot" >&2; exit 2; }
      width=${dims% *}
      height=${dims#* }
      ;;
    crop*)
      set -- $line
      [ $# -eq 5 ] || { echo "annotate-tutorial-shots: bad crop: $line" >&2; exit 2; }
      isnum "$2" && isnum "$3" && isnum "$4" && isnum "$5" || { echo "annotate-tutorial-shots: bad crop: $line" >&2; exit 2; }
      [ "${#draws[@]}" -eq 0 ] && [ -z "$crop" ] || { echo "annotate-tutorial-shots: crop comes first, once: $line" >&2; exit 2; }
      [ "$2" -lt "$width" ] && [ "$3" -lt "$height" ] || { echo "annotate-tutorial-shots: crop outside $shot: $line" >&2; exit 2; }
      [ "$(( $2 + $4 ))" -le "$width" ] && [ "$(( $3 + $5 ))" -le "$height" ] || { echo "annotate-tutorial-shots: crop outside $shot: $line" >&2; exit 2; }
      crop="${4}x${5}+${2}+${3}"
      width=$4
      height=$5
      ;;
    rect*)
      set -- $line
      [ $# -eq 5 ] || { echo "annotate-tutorial-shots: bad rect: $line" >&2; exit 2; }
      isnum "$2" && isnum "$3" && isnum "$4" && isnum "$5" || { echo "annotate-tutorial-shots: bad rect: $line" >&2; exit 2; }
      [ "$2" -lt "$width" ] && [ "$3" -lt "$height" ] || { echo "annotate-tutorial-shots: rect outside $shot: $line" >&2; exit 2; }
      draws+=(-stroke "$ACCENT" -strokewidth "$STROKE_W" -fill none -draw "rectangle $2,$3 $(( $2 + $4 )),$(( $3 + $5 ))")
      ;;
    arrow*)
      set -- $line
      [ $# -eq 5 ] || { echo "annotate-tutorial-shots: bad arrow: $line" >&2; exit 2; }
      isnum "$2" && isnum "$3" && isnum "$4" && isnum "$5" || { echo "annotate-tutorial-shots: bad arrow: $line" >&2; exit 2; }
      head=$(arrow_head "$2" "$3" "$4" "$5")
      draws+=(-stroke "$ACCENT" -strokewidth "$STROKE_W" -fill none -draw "line $2,$3 $4,$5" -fill "$ACCENT" -draw "polygon $head")
      ;;
    callout*)
      num=${line#callout }
      num=${num%% *}
      rest=${line#callout $num }
      x=${rest%% *}
      rest=${rest#"$x "}
      y=${rest%% *}
      text=${rest#"$y "}
      isnum "$num" && isnum "$x" && isnum "$y" && [ -n "$text" ] || { echo "annotate-tutorial-shots: bad callout: $line" >&2; exit 2; }
      [ "$x" -lt "$width" ] && [ "$y" -lt "$height" ] || { echo "annotate-tutorial-shots: callout outside $shot: $line" >&2; exit 2; }
      metrics=$(label_size "$TEXT_SIZE" "$text") || { echo "annotate-tutorial-shots: cannot measure label: $line" >&2; exit 2; }
      text_w=${metrics% *}
      text_h=${metrics#* }
      plate_w=$(( text_w + 2 * PAD_X ))
      plate_h=$(( text_h + 2 * PAD_Y ))
      plate_x0=$(( x + DISC_R + PLATE_GAP ))
      plate_y0=$(( y - plate_h / 2 ))
      num_metrics=$(label_size "$NUM_SIZE" "$num") || { echo "annotate-tutorial-shots: cannot measure number: $line" >&2; exit 2; }
      num_w=${num_metrics% *}
      num_h=${num_metrics#* }
      draws+=(-fill "$ACCENT" -draw "circle $x,$y $(( x + DISC_R )),$y")
      draws+=(-fill "$PLATE_FILL" -draw "roundrectangle $plate_x0,$plate_y0 $(( plate_x0 + plate_w )),$(( plate_y0 + plate_h )) 6,6")
      # label: inherits the stroke, so a rect drawn earlier would outline
      # the glyphs; reset it inside each label group.
      draws+=( '(' -background none -fill white -stroke none -font "$FONT" -pointsize "$NUM_SIZE" "label:$num" ')' -geometry "+$(( x - num_w / 2 ))+$(( y - num_h / 2 ))" -composite )
      draws+=( '(' -background none -fill white -stroke none -font "$FONT" -pointsize "$TEXT_SIZE" "label:$text" ')' -geometry "+$(( plate_x0 + (plate_w - text_w) / 2 ))+$(( plate_y0 + (plate_h - text_h) / 2 ))" -composite )
      ;;
    *) echo "annotate-tutorial-shots: unknown op: $line" >&2; exit 2 ;;
  esac
done <"$SPEC"
flush
