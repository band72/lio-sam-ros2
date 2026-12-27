#!/bin/bash
# ==============================================================================
# LIO-SAM Survey Mapping Runner
# ==============================================================================
# This script automates the process of launching LIO-SAM, playing a ROS2
# bag file, and optionally extracting the final PCD map.
# ==============================================================================

WORKSPACE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"

usage() {
    cat <<'EOF'
Usage: ./run_survey.sh RECORDING [options]

  --params FILE     settings: a file, or the name of one in config/ (default: params.yaml)
  --rate SPEED      playback speed, 1 = as recorded (default: 0.4, or 0.2 for 64 channels and more).
                    Lower it if mapping falls behind.
  --map-dir FOLDER  where to save the map, inside your home folder
                    (default: a new folder in ~/Downloads/LIO_SAM_MAP for each run)
  --use-landmarks   report survey targets on lio_sam/detected_target; does not change the map
EOF
}

fail() {
    echo "ERROR: $1" >&2
    exit 2
}

BAG_FILE=""
USE_LANDMARKS="false"
PARAMS="params.yaml"
RATE=""
MAP_DIR=""

while [ $# -gt 0 ]; do
    case "$1" in
        --params|--rate|--map-dir)
            [ $# -ge 2 ] || fail "$1 needs a value."
            case "$1" in
                --params) PARAMS="$2" ;;
                --rate) RATE="$2" ;;
                --map-dir) MAP_DIR="$2" ;;
            esac
            shift ;;
        --use-landmarks) USE_LANDMARKS="true" ;;
        -h|--help) usage; exit 0 ;;
        -*) usage >&2; fail "Unknown option: $1" ;;
        *) [ -z "$BAG_FILE" ] || fail "More than one recording: $BAG_FILE and $1"
           BAG_FILE="$1" ;;
    esac
    shift
done

if [ -z "$BAG_FILE" ]; then
    usage >&2
    exit 2
fi
[ -e "$BAG_FILE" ] || fail "This recording does not exist: $BAG_FILE"

if [ -f "$WORKSPACE/config/$PARAMS" ]; then
    PARAMS="$WORKSPACE/config/$PARAMS"
elif [ -f "$PARAMS" ]; then
    PARAMS="$(realpath "$PARAMS")"
else
    fail "No such settings file: $PARAMS"
fi

if [ -z "$RATE" ]; then
    CHANNELS="$(sed -n 's/^ *N_SCAN: *\([0-9]*\).*/\1/p' "$PARAMS")"
    if [ "${CHANNELS:-0}" -ge 64 ]; then RATE=0.2; else RATE=0.4; fi
fi

if [ -z "$MAP_DIR" ]; then
    RECORDING="$(basename "$BAG_FILE")"
    MAP_DIR="$HOME/Downloads/LIO_SAM_MAP/${RECORDING//\'/}_$(date +%Y%m%d_%H%M%S)"
fi
MAP_DIR="$(realpath -ms "$MAP_DIR")"
# LIO-SAM puts the home folder in front of the destination itself
MAP_DEST="${MAP_DIR#"$(realpath -ms "$HOME")"}/"
[[ "$MAP_DEST" != "$MAP_DIR/" && "$MAP_DEST" == /?* && "$MAP_DEST" != *\'* ]] ||
    fail "The map folder must be inside $HOME, without ' in its name: $MAP_DIR"

echo "======================================================================"
echo " Starting LIO-SAM High-Precision Survey Run"
echo "======================================================================"

# 1. Source ROS2 and workspace
echo "=> Sourcing ROS2 and local workspace..."
source /opt/ros/jazzy/setup.bash
source "$WORKSPACE/install/setup.bash"

# 2. Launch LIO-SAM in the background
echo "=> Launching LIO-SAM with $PARAMS"
ros2 launch lio_sam run.launch.py use_landmarks:=$USE_LANDMARKS "params_file:=$PARAMS" &
LIO_PID=$!

# 3. Wait for nodes to initialize
echo "=> Waiting 5 seconds for LIO-SAM to initialize RViz and mapping nodes..."
sleep 5

# 4. Play the bag file
echo "=> Playing dataset: $BAG_FILE at ${RATE}x speed"
echo "----------------------------------------------------------------------"
ros2 bag play "$BAG_FILE" --clock --rate "$RATE"

# 5. Wait for backlog to finish processing before saving
echo "----------------------------------------------------------------------"
echo "=> Bag playback finished!"
echo "   Because you are using high-precision settings, LIO-SAM may still be"
echo "   processing the backlog of frames in the background."
echo ""
echo "   WAIT until you see the loop closures in the terminal output, or until"
echo "   the map stops updating in RViz."
echo ""
read -r -p "   Do you want to save the final map as a PCD file? [y/N]: " SAVE_MAP

if [[ "$SAVE_MAP" =~ ^[Yy]$ ]]; then
    # 6. Save the Map
    echo "=> Saving Map to: $MAP_DIR"
    REPLY_TEXT="$(ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.0, destination: '$MAP_DEST'}" 2>&1)"
    if [[ "$REPLY_TEXT" == *"success=True"* ]]; then
        echo "=> Map saved: $MAP_DIR"
    else
        echo "$REPLY_TEXT"
        echo "=> ERROR: the map was NOT saved. LIO-SAM is still running, so you can try again in another terminal."
    fi
else
    echo "=> Skipping PCD map save."
fi

# 7. Cleanup
echo "----------------------------------------------------------------------"
echo "=> Press Ctrl+C to stop LIO-SAM and exit this script completely."
wait $LIO_PID
