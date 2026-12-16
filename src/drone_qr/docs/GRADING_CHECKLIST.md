# Gazebo Classic grading evidence

Run directory R is results/20261216_011306_751541. Use the sourced workspace root for commands. Classic uses direct ROS plugins. The detector uses OpenCV for processing and ZBar for payload decoding.

| Requirement | Implementation | Verification | Expected and observed | Status |
|---|---|---|---|---|
| Yard (20) | yard_qr.sdf and x3.urdf.xacro | ros2 launch drone_qr drone_qr.launch.py debug_view:=true | User GUI showed floor, drone and three crates. Three distinct camera captures show readable stickers. | PASS |
| Interfaces (15) | Classic plugins and launch | ros2 topic info /X3/gazebo/command/twist and README checks | One publisher and one subscriber. Flight trajectory and calibrated camera overlays demonstrate working control and sensors. | PASS |
| Reader (25) | qr_detector and search_controller | Inspect BOX_*.png and detections.csv in R | All three IDs outlined in orange at 5/5, one internal report each | PASS |
| Public delivery | Controller.step | ros2 topic echo /qr/found before takeoff | Expect three messages. Logger observes /qr/status so independent topic count is unavailable. | UNVERIFIED |
| Search (25) | Mission.update | Inspect mission.log and route.png | Three 2.6 s confirmation intervals, two resumes and DONE on final leg | PASS |
| Sustained hover | Controller.step | ros2 topic echo /model/x3/odometry after DONE | Expect steady position. Log ends at DONE at 2.50 m. | UNVERIFIED |
| Accuracy and timing (15 including submission) | mission_logger | python3 src/drone_qr/scripts/verify_mission.py results/20261216_011306_751541 | All axes within 0.30 m, 73.8 simulation seconds and 73.86 wall seconds under 180 | PASS |
| Submission | DEMO_AND_SUBMISSION.md | Review recording and files | Screenshots, CSV, plots and draft available. Side-by-side video outstanding. | UNVERIFIED |
