# Classic command handbook

Run the build sequence in README from the workspace root. Source Humble before building to discover ament packages. Source install/setup.bash in each terminal after building so ROS resolves the local package. If ros2 pkg prefix drone_gazebo points to another workspace, open a fresh terminal.

| Command | Purpose and expected output | Failure check |
|---|---|---|
| colcon list --packages-up-to drone_qr | Before building, expect description, gazebo and qr | Check the copied src folders |
| ros2 launch drone_qr drone_qr.launch.py --show-args | Check installed launch, expect four switches | Rebuild after adding resources |
| ros2 node list | During startup find controller, detector and logger | Check server log and ROS_DOMAIN_ID |
| ros2 topic echo /clock --once | Confirm simulation time | Unpause Gazebo |
| ros2 topic hz /x3/down_camera/image | Check camera rate, nominally 15 Hz in simulation time | Check rendering, plugin and real time factor |
| ros2 topic echo /qr/frame --once | Expect timestamp and possibly empty codes | Check calibration and odometry timestamps |
| ros2 topic echo /qr/found | Listen before takeoff for three IDs | Inspect debug image and status |
| ros2 run rqt_image_view rqt_image_view /qr/debug_image | View orange outlines | Check image transport selection |
| colcon test-result --verbose | Inspect pytest XML after README tests | Generate XML explicitly if zero tests appear |

For an isolated node restart, first stop the corresponding existing process. Run ros2 run drone_qr qr_detector, ros2 run drone_qr mission_logger or ros2 run drone_qr search_controller with --ros-args -p use_sim_time:=true. A controller restart begins a new mission.
