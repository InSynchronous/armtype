#!/bin/zsh
# Minimal exploratory cut: unsteady IK targets, failed grasps, aborted placements,
# all-white infinity-cove set, no post effects, no audio track.
set -euo pipefail
cd "$(dirname "$0")/.."
echo "== exploratory policy plan (IK) =="
node src/plan_struggle.js
echo "== independent trajectory audit =="
node scripts/audit_struggle.mjs | tee out/plan-audit-struggle.log
echo "== real-mesh geometry audit =="
node scripts/audit_geometry.mjs --traj=src/trajectory_struggle.json | tee out/geometry-audit-struggle.log
echo "== render 1080p frames (minimal all-white look, no post effects) =="
rm -rf frames_struggle
node src/render.mjs --all --out=frames_struggle --prefix=f --w=1920 --h=1080 --quality=96 --workers=2 --traj=src/trajectory_struggle.json --query="look=minimal" | tee out/render-struggle.log
echo "== encode silent cut =="
scripts/encode.sh out/ahsan-foo-robot-sort-struggle.mp4 "" frames_struggle
echo "== poster =="
ffmpeg -y -hide_banner -loglevel error -ss 18.2 -i out/ahsan-foo-robot-sort-struggle.mp4 -frames:v 1 -update 1 -q:v 1 out/poster-struggle.jpg
echo "== QA =="
scripts/qa_struggle.sh
