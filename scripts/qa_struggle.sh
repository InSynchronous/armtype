#!/bin/zsh
# QA stills + 2 fps contact sheet for the 18.5 s exploratory cut.
set -euo pipefail
cd "$(dirname "$0")/.."
VIDEO="out/ahsan-foo-robot-sort-struggle.mp4"
OUT="previews/qa/struggle"
rm -rf "$OUT"
mkdir -p "$OUT"
echo "== ffprobe =="
ffprobe -v error -show_entries format=duration,size,bit_rate:stream=index,codec_name,codec_type,width,height,r_frame_rate,pix_fmt,nb_frames,channels,sample_rate -of default=noprint_wrappers=1 "$VIDEO"
echo "== contact sheet (2 fps, 4x10) =="
ffmpeg -y -hide_banner -loglevel error -i "$VIDEO" -vf "fps=2,scale=400:-1,tile=4x10:padding=4:margin=4:color=0x111111" -frames:v 1 -update 1 "$OUT/contact_2fps.jpg"
# key moments: start / N miss / H miss / H abort / O1 miss / final
for spec in "0:start" "1.35:n-miss" "3.72:h-miss" "6.25:h-abort" "1.72:n-slip" "9.1:s-abort" "11.55:a2-miss" "12.9:a2-abort" "16.45:o2-abort" "18.2:final"; do
  t="${spec%%:*}"; name="${spec##*:}"
  ffmpeg -y -hide_banner -loglevel error -ss "$t" -i "$VIDEO" -frames:v 1 -update 1 -q:v 2 "$OUT/key_${name}_${t}.jpg"
done
echo "wrote $OUT"
