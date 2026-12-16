# X3 QR search on Gazebo Classic 11 and ROS 2 Humble

Use the copied drone_description and drone_gazebo packages in the same workspace. The Classic velocity plugin applies force and torque to the practice X3. It approximates attitude control and has no individual rotor dynamics. No Fuel downloads or external bridge process are needed.

## Ubuntu 22.04 with Humble

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-robot-state-publisher ros-humble-cv-bridge ros-humble-rqt-image-view python3-opencv python3-numpy python3-qrcode python3-pil python3-pyzbar libzbar0 python3-matplotlib python3-pytest python3-colcon-common-extensions
source /opt/ros/humble/setup.bash
bash src/drone_qr/scripts/check_environment.sh
python3 src/drone_qr/scripts/generate_qr.py
colcon build --symlink-install --packages-up-to drone_qr
source install/setup.bash
ros2 launch drone_qr drone_qr.launch.py debug_view:=true
```

Run from the workspace root on a graphical desktop. For a workspace on a volume with spaces, quote the cd path. If colcon rejects spaces, create a symlink with a space-free name and build from that location. Use gui:=false for server only (the camera still requires a rendering context). Use auto_start:=false to omit the controller and start it manually with ros2 run drone_qr search_controller --ros-args -p use_sim_time:=true. Stop with Ctrl+C.

## Checks

```bash
colcon test --packages-select drone_qr --event-handlers console_direct+
python3 -m pytest src/drone_qr/test --junitxml=build/drone_qr/pytest.xml
colcon test-result --verbose
ros2 topic list
ros2 topic info -v /X3/gazebo/command/twist
ros2 topic hz /x3/down_camera/image
ros2 topic echo /x3/down_camera/camera_info --once
ros2 topic echo /model/x3/odometry --once
ros2 topic echo /qr/status
ros2 topic echo /qr/found
```

Expect one velocity publisher and three distinct JSON reports. The final status should be DONE with continuing odometry. Check results under results/<timestamp> with python3 src/drone_qr/scripts/verify_mission.py followed by the run directory. See docs/DEMO_AND_SUBMISSION.md for evidence.

If startup stalls, check /clock, /qr/frame, odometry and both control subscribers. If gzserver reports interface access denied, use a normal Ubuntu terminal. If texture folders are absent, regenerate before building. A missing libhover_velocity.so requires the packages-up-to build. Do not start the old hover node alongside the search controller.
