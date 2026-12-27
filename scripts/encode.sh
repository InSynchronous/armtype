#!/bin/zsh
# Encode rendered frames (and optional audio bed) into a final H.264 MP4.
# JPEG frames are full-range; convert to limited-range BT.709 yuv420p for
# predictable playback on browsers, QuickTime, VLC and social platforms.
# Usage: scripts/encode.sh [output.mp4] [audio.wav] [frames_dir]
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${1:-out/ahsan-foo-robot-sort.mp4}"
AUDIO="${2:-}"
FRAMES_DIR="${3:-frames}"
mkdir -p "$(dirname "$OUT")"
SEQ="$FRAMES_DIR/f_%04d.jpg"
VENC=(-c:v libx264 -preset slow -crf 16 -pix_fmt yuv420p -profile:v high -level 4.2
      -vf "scale=in_range=full:out_range=limited,format=yuv420p"
      -color_range tv -colorspace bt709 -color_primaries bt709 -color_trc bt709
      -x264-params colorprim=bt709:transfer=bt709:colormatrix=bt709
      -movflags +faststart)

if [[ -n "$AUDIO" && -f "$AUDIO" ]]; then
  ffmpeg -y -hide_banner -loglevel error -framerate 30 -i "$SEQ" -i "$AUDIO" \
    "${VENC[@]}" -c:a aac -b:a 192k -ar 48000 -shortest "$OUT"
else
  ffmpeg -y -hide_banner -loglevel error -framerate 30 -i "$SEQ" \
    "${VENC[@]}" "$OUT"
fi
ffprobe -v error -show_entries format=duration,size,bit_rate:stream=codec_name,codec_type,width,height,pix_fmt,color_range,color_space,r_frame_rate,nb_frames,channels,sample_rate -of default=noprint_wrappers=1 "$OUT"
