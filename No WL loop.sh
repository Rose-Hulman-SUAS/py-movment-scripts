#!/bin/bash
set -euo pipefail

# ================================================================
# RoseTest Gazebo + ArduPilot SITL + complex_auto_standby launcher
# ================================================================

SESSION="rose_sitl"
LAT="39.503958"
LON="-87.321228"
ALT_MSL="160"
HDG="0"
LOCATION_NAME="RoseTest"

ARDUPILOT_DIR="$HOME/ardupilot"
GAZEBO_REPO="$HOME/gz_ws/src/ardupilot_gazebo"
AUTONOMY_DIR="$HOME/flight_software/sitl_test"
AUTONOMY_SCRIPT="complex_auto_standby.py"

# Disable ArduPilot Lua scripting so WP_LOOP cannot run.
DISABLE_SCRIPTING_PARAM_FILE="/tmp/disable_wp_loop.parm"
cat > "$DISABLE_SCRIPTING_PARAM_FILE" <<EOF
SCR_ENABLE 0
SCR_DEBUG_OPTS 0
EOF

# Find the existing iris_runway.sdf wherever the repo keeps it.
ORIG_WORLD="$(find "$GAZEBO_REPO" -name iris_runway.sdf | head -n 1)"
if [[ -z "${ORIG_WORLD}" ]]; then
    echo "ERROR: Could not find iris_runway.sdf under $GAZEBO_REPO"
    exit 1
fi

ROSE_WORLD="$(dirname "$ORIG_WORLD")/iris_runway_rosetest.sdf"

# Create/update ArduPilot named SITL location.
mkdir -p "$HOME/.config/ardupilot"
LOC_FILE="$HOME/.config/ardupilot/locations.txt"

if [[ -f "$LOC_FILE" ]]; then
    grep -v "^${LOCATION_NAME}=" "$LOC_FILE" > "${LOC_FILE}.tmp" || true
    mv "${LOC_FILE}.tmp" "$LOC_FILE"
fi

echo "${LOCATION_NAME}=${LAT},${LON},${ALT_MSL},${HDG}" >> "$LOC_FILE"

echo "Created/updated SITL location:"
grep "^${LOCATION_NAME}=" "$LOC_FILE"

# Copy and patch the Gazebo world.
cp "$ORIG_WORLD" "$ROSE_WORLD"

python3 - <<PY
from pathlib import Path
import re

path = Path(r"$ROSE_WORLD")
text = path.read_text()
lat = "$LAT"
lon = "$LON"
alt = "$ALT_MSL"
hdg = "$HDG"

spherical = f"""
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <latitude_deg>{lat}</latitude_deg>
      <longitude_deg>{lon}</longitude_deg>
      <elevation>{alt}</elevation>
      <heading_deg>{hdg}</heading_deg>
    </spherical_coordinates>"""

if "<spherical_coordinates>" in text:
    text = re.sub(r"\s*<spherical_coordinates>.*?</spherical_coordinates>", "\n" + spherical, text, flags=re.S)
else:
    text = re.sub(r"(<world\\b[^>]*>)", r"\\1\n" + spherical, text, count=1)

path.write_text(text)
print(f"Patched Gazebo world: {path}")
PY

echo "Stopping old sessions/processes..."
tmux kill-session -t "$SESSION" 2>/dev/null || true
pkill -f "complex_auto_standby.py" 2>/dev/null || true
pkill -f "mavproxy.py" 2>/dev/null || true
pkill -f "sim_vehicle.py" 2>/dev/null || true
pkill -f "arducopter" 2>/dev/null || true
pkill -fi "wp_loop" 2>/dev/null || true

# Remove common SITL Lua script locations that may contain WP_LOOP.
rm -f "$HOME/ardupilot/ArduCopter/scripts/"*wp*loop* 2>/dev/null || true
rm -f "$HOME/ardupilot/ArduCopter/scripts/"*WP*LOOP* 2>/dev/null || true
rm -f "$HOME/APM/scripts/"*wp*loop* 2>/dev/null || true
rm -f "$HOME/APM/scripts/"*WP*LOOP* 2>/dev/null || true

# Start tmux session.
tmux new-session -d -s "$SESSION" -n "sitl"

# Pane 0: Gazebo
tmux send-keys -t "$SESSION":0 \
"cd '$GAZEBO_REPO' && gz sim -v4 -r '$ROSE_WORLD'" C-m

# Pane 1: ArduPilot SITL + MAVProxy.
# Important changes:
#   --wipe clears old SITL params/missions
#   --add-param-file disables scripting at boot
tmux split-window -h -t "$SESSION":0
tmux send-keys -t "$SESSION":0.1 \
"sleep 5; cd '$ARDUPILOT_DIR' && python3 Tools/autotest/sim_vehicle.py \
-v ArduCopter \
-f gazebo-iris \
--model JSON \
-L '$LOCATION_NAME' \
--wipe \
--add-param-file='$DISABLE_SCRIPTING_PARAM_FILE' \
--map \
--console \
--out=127.0.0.1:14550 \
--out=127.0.0.1:14551" C-m

# Pane 2: Camera streaming enable + viewer.
tmux split-window -v -t "$SESSION":0.0
tmux send-keys -t "$SESSION":0.2 \
"sleep 12; \
gz topic -l | grep -i streaming; \
gz topic -t /world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image/enable_streaming -m gz.msgs.Boolean -p 'data: 1'; \
gst-launch-1.0 -v \
udpsrc port=5600 caps='application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264' \
! rtph264depay ! avdec_h264 ! videoconvert ! autovideosink sync=false" C-m

# Pane 3: Belt-and-suspenders disable scripting after boot.
tmux split-window -v -t "$SESSION":0.1
tmux send-keys -t "$SESSION":0.3 \
"sleep 14; mavproxy.py --master=127.0.0.1:14551 --cmd='param set SCR_ENABLE 0; param set SCR_DEBUG_OPTS 0; param save; exit'" C-m

# Pane 4: Python standby mission script.
tmux split-window -v -t "$SESSION":0.1
tmux send-keys -t "$SESSION":0.4 \
"sleep 22; cd '$AUTONOMY_DIR' && source .venv/bin/activate && python3 '$AUTONOMY_SCRIPT'" C-m

tmux select-layout -t "$SESSION":0 tiled

echo ""
echo "Started tmux session: $SESSION"
echo "Attach with: tmux attach -t $SESSION"
echo "Target location: $LAT, $LON"
echo "Gazebo world copy: $ROSE_WORLD"
echo "Mission Planner UDP: 127.0.0.1:14550"
echo "Python script UDP: 127.0.0.1:14551"
echo ""
echo "Important: do not run the older gnome-terminal launcher at the same time."
echo "Watch the SITL pane. You should NOT see any AP: WP_LOOP messages."
