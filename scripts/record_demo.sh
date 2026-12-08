#!/usr/bin/env bash
# Enregistre la démonstration (F6) : capture d'écran vidéo + conversion en GIF.
#
#   ./scripts/record_demo.sh            # 40 s, plein écran
#   DURATION=60 ./scripts/record_demo.sh
#
# Pré-requis : ffmpeg (sudo apt install ffmpeg), session X11
# (sous Wayland, utiliser l'enregistreur intégré de Gazebo ou OBS).
set -euo pipefail

DURATION="${DURATION:-40}"
OUT_DIR="$(cd "$(dirname "$0")/.." && pwd)/media"
MP4="$OUT_DIR/demo.mp4"
GIF="$OUT_DIR/demo.gif"
SIZE="$(xdpyinfo 2>/dev/null | awk '/dimensions/{print $2}')"
SIZE="${SIZE:-1920x1080}"

mkdir -p "$OUT_DIR"
command -v ffmpeg >/dev/null || { echo "ffmpeg introuvable : sudo apt install ffmpeg"; exit 1; }

echo "Lancez la démo dans un autre terminal :  ros2 launch robot_sim demo.launch.py"
echo "Enregistrement de ${DURATION}s de l'écran (${SIZE}) dans 5 s..."
sleep 5

ffmpeg -y -loglevel error -video_size "$SIZE" -framerate 25 \
       -f x11grab -i "${DISPLAY:-:0}" -t "$DURATION" \
       -c:v libx264 -pix_fmt yuv420p "$MP4"
echo "Vidéo : $MP4"

# GIF accéléré x2, 960 px de large, palette optimisée.
ffmpeg -y -loglevel error -i "$MP4" \
       -vf "setpts=0.5*PTS,fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" \
       "$GIF"
echo "GIF   : $GIF"
