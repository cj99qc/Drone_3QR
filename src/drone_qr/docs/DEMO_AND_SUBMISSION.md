# Recording and submission

Launch with debug_view:=true auto_start:=false. Arrange Gazebo and rqt_image_view side by side. Select /qr/debug_image. In a sourced terminal start ros2 topic echo /qr/found before recording the desktop. Then run ros2 run drone_qr search_controller --ros-args -p use_sim_time:=true in another sourced terminal. Capture takeoff, lane changes, three pauses, the DONE log and several seconds of hover.

Save a visible orange outline and ID. Inspect the cached PNGs because camera and status arrive independently. Check detections.csv, mission.log and mission_summary.json from the same results directory with the verifier. Include the video, screenshot, raw results, README and the drone_qr, drone_gazebo and drone_description source folders. Disclose Classic and the idealized force controller.

## LinkedIn draft

I built an autonomous QR inventory simulation using ROS 2 Humble and Gazebo Classic. The drone flew a lawnmower search at 2.5 m, paused to confirm each QR label and located all three boxes in 73.8 seconds of simulation time. In this simulated yard, the mean horizontal error was 4.9 mm across the three boxes.
