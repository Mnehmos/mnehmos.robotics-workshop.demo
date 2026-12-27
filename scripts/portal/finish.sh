#!/bin/sh
set -eu
tmp=$1
out=docs/portal
ffmpeg -loglevel error -y -i "$out/E40.mp4" -i "$tmp/mount.mp4" -filter_complex '[0:v]split[a][b];[a]trim=end_frame=401,setpts=PTS-STARTPTS[start];[b]trim=start_frame=401,setpts=PTS-STARTPTS[end];[start][1:v][end]concat=n=3:v=1:a=0,hqdn3d=5:4:6:5' -threads 4 -crf 26 -movflags +faststart "$tmp/final.mp4"
cp "$tmp/final.mp4" "$out/E40.mp4"
ffmpeg -loglevel error -y -i "$out/E40.mp4" -filter_complex 'fps=6,scale=448:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=120[p];[b][p]paletteuse=dither=bayer' -loop 0 "$out/E40.gif"
