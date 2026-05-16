#!/usr/bin/env bash

# Make this script executable (first run safe)
chmod +x "$0" 2>/dev/null || true

ARDUPILOT_DIR="$HOME/ardupilot"
GAZEBO_DIR="$HOME/gz_ws/src/ardupilot_gazebo"

STREAM_TOPIC="/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image/enable_streaming"

# ---- Terminal 1: Gazebo ----
gnome-terminal --title="Gazebo" -- bash -c "
cd \"$GAZEBO_DIR\" || exit 1
gz sim -v4 -r iris_runway.sdf 
exec bash
"

sleep 3

# ---- Terminal 2: ArduPilot SITL ----
gnome-terminal --title="ArduPilot SITL" -- bash -c "
cd \"$ARDUPILOT_DIR\" || exit 1
python3 Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14551
exec bash
"

sleep 8

# ---- Terminal 3: Streaming + Video ----
gnome-terminal --title="Camera Stream" -- bash -c "
echo 'Waiting for streaming topic...'
until gz topic -l | grep -qi enable_streaming; do sleep 1; done

gz topic -l | grep -i streaming

gz topic -t \"$STREAM_TOPIC\" -m gz.msgs.Boolean -p 'data: 1'

gst-launch-1.0 -v \
  udpsrc port=5600 caps='application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264' \
  ! rtph264depay ! avdec_h264 ! videoconvert ! autovideosink sync=false

exec bash
"

