# Code walkthrough

Start with `coordinate_transform.py` and `pid_controller.py`: they are pure, testable mathematics. `qr_detector.py` converts images, detects valid payloads, debounces five frames, annotates, localizes, and publishes JSON. `search_controller.py` implements the finite-state mission and closed-loop waypoint control. `mission_logger.py` keeps evaluation ground truth outside perception/control. The launch file wires Gazebo, bridge, and nodes; `yard_qr.sdf` defines the yard and boxes.
