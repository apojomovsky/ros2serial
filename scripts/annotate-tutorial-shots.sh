#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The tutorial annotation render: redraws the spec over the raw captures.
#
# Reads a spec of rectangles, arrows and numbered callouts and renders the
# annotated page images with ImageMagick convert, nothing else. A section
# names one raw capture; its optional crop comes first in raw-capture
# pixels, and every draw after it uses cropped-image pixels. Rerun it after
# any re-capture; it rewrites every annotated image from the raws and the
# spec. Usage:
# annotate-tutorial-shots.sh [--spec FILE] [--raw DIR] [--out DIR]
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
    convert "$RAW/$shot" -crop "$crop" +repage "${draws[@]}" "$OUT/$shot" || exit 1
  elif [ "${#draws[@]}" -gt 0 ]; then
    convert "$RAW/$shot" "${draws[@]}" "$OUT/$shot" || exit 1
  else
    cp "$RAW/$shot" "$OUT/$shot"
  fi
  echo "annotate-tutorial-shots: $OUT/$shot"
}

arrow_head() {
  awk -v x1="$1" -v y1="$2" -v x2="$3" -v y2="$4" 'BEGIN {
    dx = x2 - x1; dy = y2 - y1; len = sqrt(dx*dx + dy*dy);
    if (len < 1) { printf "%d,%d %d,%d %d,%d", x2, y2, x2, y2, x2, y2; exit }
    ux = dx / len; uy = dy / len; L = 14; A = 0.45;
    c = cos(A); s = sin(A);
    ax = x2 - L*(ux*c - uy*s); ay = y2 - L*(ux*s + uy*c);
    bx = x2 - L*(ux*c + uy*s); by = y2 - L*(-ux*s + uy*c);
    printf "%d,%d %d,%d %d,%d", x2, y2, ax, ay, bx, by
  }'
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
      [ $# -ge 5 ] || { echo "annotate-tutorial-shots: bad rect: $line" >&2; exit 2; }
      isnum "$2" && isnum "$3" && isnum "$4" && isnum "$5" || { echo "annotate-tutorial-shots: bad rect: $line" >&2; exit 2; }
      [ "$2" -lt "$width" ] && [ "$3" -lt "$height" ] || { echo "annotate-tutorial-shots: rect outside $shot: $line" >&2; exit 2; }
      color=${6:-red}
      draws+=(-stroke "$color" -strokewidth 3 -fill none -draw "rectangle $2,$3 $(( $2 + $4 )),$(( $3 + $5 ))")
      ;;
    arrow*)
      set -- $line
      [ $# -ge 5 ] || { echo "annotate-tutorial-shots: bad arrow: $line" >&2; exit 2; }
      isnum "$2" && isnum "$3" && isnum "$4" && isnum "$5" || { echo "annotate-tutorial-shots: bad arrow: $line" >&2; exit 2; }
      color=${6:-red}
      head=$(arrow_head "$2" "$3" "$4" "$5")
      draws+=(-stroke "$color" -strokewidth 3 -fill none -draw "line $2,$3 $4,$5" -fill "$color" -draw "polygon $head")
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
      draws+=(-fill red -draw "circle $x,$y $(( x + 13 )),$y" -fill white -pointsize 18 -annotate "+$(( x - 5 ))+$(( y + 6 ))" "$num" -fill black -pointsize 16 -annotate "+$(( x + 20 ))+$(( y + 6 ))" "$text")
      ;;
    *) echo "annotate-tutorial-shots: unknown op: $line" >&2; exit 2 ;;
  esac
done <"$SPEC"
flush
