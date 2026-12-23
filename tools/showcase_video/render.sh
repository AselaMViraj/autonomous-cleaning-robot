#!/usr/bin/env bash
# Polish the cleaning-robot screen recording into a ~1:55 showcase video.
#
#   ./render.sh "<recording>.webm"            -> showcase_1080p.mp4, showcase_github.mp4, showcase_teaser.gif
#
# Needs ffmpeg. Put this script next to the cards/ folder. Times below are in the original recording.
set -euo pipefail
SRC="${1:?usage: ./render.sh recording.webm}"
HERE="$(cd "$(dirname "$0")" && pwd)"
CARDS="$HERE/cards"
WORK="$HERE/work"
H=${H:-1080}                       # output height (1080, or 720 for a quick draft)
W=$(( H * 16 / 9 ))
FPS=30
CRF=${CRF:-20}
mkdir -p "$WORK"

# name | start (s) | length (s) | speed | caption overlay
SEGMENTS=(
  "01_hello|180|60|6|c_hello"
  "02_map|240|300|25|c_map"
  "03_look|540|1860|186|c_look"
  "04_wipe_a|2400|2600|400|c_wipe"
  "05_wipe_island|5000|48|4|c_wipe4"
  "06_wipe_b|5048|4452|400|c_wipe"
  "07_wipe_ottoman|9500|36|4|c_wipe4"
  "08_wipe_c|9536|1204|400|c_wipe"
  "09_floor|10740|3760|200|c_floor"
)
FIT="scale=${W}:${H}:force_original_aspect_ratio=decrease,pad=${W}:${H}:(ow-iw)/2:(oh-ih)/2:color=black,setsar=1"
ENC=(-an -c:v libx264 -preset veryfast -crf "$CRF" -pix_fmt yuv420p -r $FPS)

card() {   # card <png> <seconds> <out>
  ffmpeg -v error -y -loop 1 -t "$2" -i "$1" \
    -vf "scale=${W}:${H},fade=t=in:st=0:d=0.5,fade=t=out:st=$(awk "BEGIN{print $2-0.5}"):d=0.5" "${ENC[@]}" "$3"
}

echo "== cards"
[ -s "$WORK/00_title.mp4" ] || card "$CARDS/title.png" 4 "$WORK/00_title.mp4"
[ -s "$WORK/99_end.mp4" ] || card "$CARDS/end.png" 5 "$WORK/99_end.mp4"

for seg in "${SEGMENTS[@]}"; do
  IFS='|' read -r name start len speed cap <<<"$seg"
  out_len=$(awk "BEGIN{printf \"%.3f\", $len/$speed}")
  fo=$(awk "BEGIN{printf \"%.3f\", $out_len-0.25}")
  if [ -s "$WORK/$name.mp4" ]; then echo "== $name: already rendered, skipping"; continue; fi
  echo "== $name: ${len}s from ${start}s at ${speed}x -> ${out_len}s"
  ffmpeg -v error -y -ss "$start" -t "$len" -i "$SRC" -i "$CARDS/$cap.png" -filter_complex \
    "[0:v]setpts=(PTS-STARTPTS)/$speed,fps=$FPS,$FIT[v];[1:v]scale=${W}:${H}[o];[v][o]overlay=format=auto,fade=t=in:st=0:d=0.25,fade=t=out:st=$fo:d=0.25[out]" \
    -map "[out]" "${ENC[@]}" "$WORK/$name.mp4"
done

echo "== 10_done + 3 s hold on the final map"
rm -f "$WORK/10_done.mp4"
if [ ! -s "$WORK/10a_done.mp4" ]; then
  ffmpeg -v error -y -ss 14500 -t 90 -i "$SRC" -i "$CARDS/c_done.png" -filter_complex \
    "[0:v]setpts=(PTS-STARTPTS)/10,fps=$FPS,$FIT[v];[1:v]scale=${W}:${H}[o];[v][o]overlay=format=auto[out]" \
    -map "[out]" "${ENC[@]}" "$WORK/10a_done.mp4"
fi
# last frame of the run (without caption) -> hold it for 3 s with the final caption
ffmpeg -v error -y -sseof -1 -i "$SRC" -update 1 -vf "$FIT" "$WORK/last.png"
ffmpeg -v error -y -loop 1 -t 3 -i "$WORK/last.png" -i "$CARDS/c_hold.png" -filter_complex \
  "[0:v]scale=${W}:${H},setsar=1[v];[1:v]scale=${W}:${H}[o];[v][o]overlay=format=auto,fade=t=out:st=2.5:d=0.5[out]" \
  -map "[out]" "${ENC[@]}" "$WORK/10b_hold.mp4"

echo "== joining"
( cd "$WORK" && ls -1 [0-9]*.mp4 | sort | sed "s/^/file '/;s/$/'/" > list.txt )
ffmpeg -v error -y -f concat -safe 0 -i "$WORK/list.txt" -c copy -movflags +faststart "$HERE/showcase_${H}p.mp4"

echo "== GitHub version (plays inline in a README; under 10 MB)"
ffmpeg -v error -y -i "$HERE/showcase_${H}p.mp4" -vf "scale=1280:-2" -c:v libx264 -preset slow -crf 30 \
  -pix_fmt yuv420p -movflags +faststart -an "$HERE/showcase_github.mp4"

echo "== GIF teaser (floor coverage, 8 s)"
ffmpeg -v error -y -i "$WORK/09_floor.mp4" -t 8 -vf "fps=12,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4" \
  "$HERE/showcase_teaser.gif"

ls -lh "$HERE"/showcase_*
echo "done"
