#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
for pkg in gazebo_ros gazebo_plugins cv_bridge xacro robot_state_publisher rqt_image_view
do
  ros2 pkg prefix "$pkg"
done
python3 -c 'import cv2, qrcode, numpy, cv_bridge, matplotlib; from pyzbar.pyzbar import decode'
gazebo --version
