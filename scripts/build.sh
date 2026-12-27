#!/bin/zsh
# Full v2 pipeline: FR3 Jacobian IK -> checks -> 1080p frames -> audio -> encodes.
set -euo pipefail
cd "$(dirname "$0")/.."
echo "== FR3 IK self-test =="
node src/test-fr3-ik.js
echo "== trajectory plan =="
node src/plan.js
node scripts/export_layout.mjs
echo "== independent trajectory checks =="
node scripts/verify_trajectory.mjs
echo "== independent three.js FK / clearance audit =="
node scripts/audit_plan.mjs
echo "== real-mesh geometry audit (FR3 + vacuum tool vs bench + letters) =="
node scripts/audit_geometry.mjs | tee out/geometry-audit.log
echo "== render 1080p frames =="
rm -rf frames
node src/render.mjs --all --out=frames --prefix=f --w=1920 --h=1080 --quality=96 --workers=2
echo "== audio bed =="
python3 scripts/make_audio.py
ffmpeg -y -hide_banner -loglevel error -i out/audio.wav -af loudnorm=I=-17:TP=-1.5:LRA=9 -ar 48000 out/audio_master.wav
echo "== encode main =="
scripts/encode.sh out/ahsan-foo-robot-sort.mp4 out/audio_master.wav frames
echo "== encode silent =="
scripts/encode.sh out/ahsan-foo-robot-sort-silent.mp4 "" frames
echo "== annotated HUD cut =="
rm -rf out/hud_overlays frames_hud
python3 scripts/hud.py --in frames --out frames_hud --workers 4
scripts/encode.sh out/ahsan-foo-robot-sort-hud.mp4 out/audio_master.wav frames_hud
echo "== poster =="
ffmpeg -y -hide_banner -loglevel error -ss 13.7 -i out/ahsan-foo-robot-sort.mp4 -frames:v 1 -update 1 -q:v 1 out/poster.jpg
echo "== QA stills + contact sheet =="
scripts/qa_video.sh out/ahsan-foo-robot-sort.mp4 main
