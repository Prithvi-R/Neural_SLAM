#!/usr/bin/env bash
set -e

# Define paths dynamically relative to script location
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

echo "Sourcing ROS2 and workspace setup..."
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi

if [ -f "${SCRIPT_DIR}/install/setup.bash" ]; then
    source "${SCRIPT_DIR}/install/setup.bash"
fi

# Ensure output recording path directory exists
mkdir -p "${SCRIPT_DIR}"

# Check if there's any existing recording and remove it to avoid conflicts
if [ -f "${SCRIPT_DIR}/recording.mkv" ]; then
    rm "${SCRIPT_DIR}/recording.mkv"
fi

echo "Starting SimpleScreenRecorder on DISPLAY=:1..."
# Update the output recording file path dynamically in settings.conf
if [ -f "${SCRIPT_DIR}/settings.conf" ]; then
    sed -i "s|file=.*|file=${SCRIPT_DIR}/recording.mkv|g" "${SCRIPT_DIR}/settings.conf"
fi

DISPLAY=:1 simplescreenrecorder --settingsfile="${SCRIPT_DIR}/settings.conf" --start-recording --no-systray &
REC_PID=$!

# Give the recorder 3 seconds to spin up
sleep 3

echo "Launching Pseudo RGB-D SLAM pipeline..."
# Launch the ROS2 nodes (Broadcaster, Depth Estimator, Pseudo SLAM, Viewer, RViz)
DISPLAY=:1 ros2 launch pseudo_rgbd_slam slam_launch.py &
LAUNCH_PID=$!

# Wait 55 seconds to process all 616 frames in the dataset and map the desk
echo "Running pipeline and recording... (Waiting 55 seconds)"
sleep 55

echo "Gracefully shutting down ROS2 launch..."
# Send SIGINT to let ORB-SLAM2 print stats and shutdown cleanly
kill -INT $LAUNCH_PID || true
sleep 5

# Ensure it is terminated
kill -9 $LAUNCH_PID 2>/dev/null || true

echo "Gracefully stopping screen recorder to save the video..."
kill -INT $REC_PID || true
sleep 3
kill -9 $REC_PID 2>/dev/null || true

echo "Pipeline script finished. Video saved at ${SCRIPT_DIR}/recording.mkv"
