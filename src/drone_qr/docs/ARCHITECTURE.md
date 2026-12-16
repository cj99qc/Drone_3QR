# Classic data flow

Gazebo loads libgazebo_ros_init for /clock and libgazebo_ros_factory for spawning. robot_state_publisher expands the X3 description supplied by launch. spawn_entity.py waits for the description and factory service. The camera plugin publishes image and camera_info under /x3/down_camera. The practice plugin reads /X3/enable and /X3/gazebo/command/twist and produces /model/x3/odometry.

The detector matches camera timestamps to nearby world poses. /qr/frame carries each frame's current estimates and consecutive counts, including empty frames. The controller waits for this heartbeat and odometry. It owns /qr/found and /qr/box_pose so candidate observations cannot announce a result prematurely. The logger consumes /qr/status and caches /qr/debug_image. Only the evaluator knows the reference XY values.

INITIALIZE → TAKEOFF → SEARCH → CONFIRM → REPORT → RESUME → SEARCH. Three IDs lead to DONE with position feedback. A lost candidate expires after six seconds. The reverse sweep provides one retry. Sensor loss during flight or the mission deadline leads to ERROR and zero velocity commands.
