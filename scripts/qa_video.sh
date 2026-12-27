#!/bin/zsh
# Extract ffprobe facts, key stills and a 2 fps contact sheet for visual QA.
set -euo pipefail
cd "$(dirname "$0")/.."
VIDEO="${1:-out/ahsan-foo-robot-sort.mp4}"
TAG="${2:-main}"
OUT="previews/qa/$TAG"
rm -rf "$OUT"
mkdir -p "$OUT"
echo "== ffprobe =="
ffprobe -v error -show_entries format=duration,size,bit_rate:stream=index,codec_name,codec_type,width,height,r_frame_rate,pix_fmt,nb_frames,channels,sample_rate -of default=noprint_wrappers=1 "$VIDEO"
echo "== contact sheet (2 fps -> 4x7) =="
ffmpeg -y -hide_banner -loglevel error -i "$VIDEO" -vf "fps=2,scale=480:-1,tile=4x7:padding=4:margin=4:color=0x111111" -frames:v 1 -update 1 "$OUT/contact_2fps.jpg"
for t in 0 2.4 4.4 6.6 8.8 11.1 13.9; do
  ffmpeg -y -hide_banner -loglevel error -ss "$t" -i "$VIDEO" -frames:v 1 -update 1 -q:v 2 "$OUT/key_${t}.jpg"
done
echo "wrote $OUT"
