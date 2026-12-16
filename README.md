# Drone 3QR

An autonomous X3 drone searches a simulated yard in Gazebo Classic, confirms three QR labels with a downward-facing camera and estimates their world coordinates. After the third confirmation it returns above the origin and lands. A separate window shows the results.

## Run on Ubuntu 22.04 with ROS 2 Humble

Install the [simulation dependencies](src/drone_qr/README.md) and `python3-pyqt5`. From the repository root run

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to drone_qr
source install/setup.bash
ros2 launch drone_qr drone_qr.launch.py debug_view:=true
```

Each run writes to `results/<timestamp>/`. Open `mission_report.txt` for the final coordinates or `detections.csv` for per-box measurements. The ground target is (0, 0, 0) m. The drone centre rests about 0.06 m above the ground.

## Tests

```bash
python3 -m pytest src/drone_qr/test
```
