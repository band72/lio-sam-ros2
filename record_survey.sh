#!/bin/bash
# ==============================================================================
# LIO-SAM ROS2 Bag Recording Script
# ==============================================================================
# This script records the essential LiDAR and IMU topics required to run 
# LIO-SAM later. It saves them into a designated output folder.
#
# Usage: ./record_survey.sh [output_bag_name] [--lidar TOPIC] [--imu TOPIC]
#
# For an Ouster and the IMU inside it:
#   ./record_survey.sh --lidar /ouster/points --imu /ouster/imu
# ==============================================================================

BAG_NAME=""
LIDAR="/points_raw"
IMU="/imu_correct"

while [ $# -gt 0 ]; do
    case "$1" in
        --lidar|--imu)
            [ $# -ge 2 ] || { echo "ERROR: $1 needs a topic." >&2; exit 2; }
            if [ "$1" = "--lidar" ]; then LIDAR="$2"; else IMU="$2"; fi
            shift ;;
        -*) echo "ERROR: unknown option: $1" >&2
            echo "Usage: ./record_survey.sh [output_bag_name] [--lidar TOPIC] [--imu TOPIC]" >&2
            exit 2 ;;
        *) BAG_NAME="$1" ;;
    esac
    shift
done

if [ -z "$BAG_NAME" ]; then
    BAG_NAME="lio_sam_survey_$(date +%Y%m%d_%H%M%S)"
fi

echo "======================================================================"
echo " Starting LIO-SAM Data Recording"
echo "======================================================================"
echo "=> Saving bag to: $BAG_NAME"
echo "=> Recording topics: $LIDAR, $IMU"
echo "=> Press Ctrl+C to stop recording when you are finished."
echo "----------------------------------------------------------------------"

source /opt/ros/jazzy/setup.bash

ros2 bag record -o "$BAG_NAME" "$LIDAR" "$IMU"

echo "----------------------------------------------------------------------"
echo "=> Recording stopped."
