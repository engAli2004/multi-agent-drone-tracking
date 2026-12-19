# Vision-Based Drone Pursuit of a Ground Robot
**ROS 2 Humble · PX4 Autopilot (SITL) · Gazebo Classic · YOLOv8n · MAVLink**

https://github.com/user-attachments/assets/dcbaedc4-c625-4dc6-919d-b1c4c62388e7

## Overview
A simulation of two robots in Gazebo: a TurtleBot3 drives a random path on the ground, and a PX4 multirotor follows it from the air using only its camera.

The drone does not use waypoints or the TurtleBot's position. Each camera frame goes through YOLOv8n, the centre of the detected bounding box is compared with the image centre, and a proportional controller turns that pixel error into body-frame velocity setpoints sent to PX4 over MAVLink.

Everything runs in software-in-the-loop (SITL) simulation. No flight hardware is involved.

## How it works
| Stage | What happens | Where |
|---|---|---|
| Camera | Frames arrive on `/camera/image_raw` and are converted with `cv_bridge` | `src/yolo_tracker.py` |
| Detection | YOLOv8n (`conf = 0.3`); the first detected box is used as the target | `src/yolo_tracker.py` |
| Control | `vx = -Kp · e_y`, `vy = Kp · e_x`, with `Kp = 0.005` m/s per pixel; each axis is limited to ±2.5 m/s and altitude is held (`vz = 0`) | `src/yolo_tracker.py` |
| Flight link | `SET_POSITION_TARGET_LOCAL_NED` (velocity only, `MAV_FRAME_BODY_NED`) over UDP `127.0.0.1:14540` with `pymavlink` | `src/yolo_tracker.py` |
| Target motion | TurtleBot3 `random_walk` node | separate workspace (`agv_control` package, not in this repo) |

Notes on the design:
- The pixel-to-velocity mapping assumes a downward-looking camera: a target above the image centre makes the drone fly forward, one to the right makes it fly right.
- The tracker ignores the YOLO class label and follows the first box. A COCO-trained model often mislabels the untextured simulated TurtleBot, so following the box geometry keeps tracking going. The trade-off is that any other detected object can be picked as the target.
- One velocity setpoint is sent per processed frame. PX4 leaves Offboard mode if setpoints stop arriving, so the frame rate (camera rate and YOLO inference time) matters.
- If no box is detected, the drone is commanded to hover (`vx = vy = 0`).

## Requirements
- Ubuntu 22.04 with ROS 2 Humble (provides `rclpy` and `cv_bridge`)
- TurtleBot3 Gazebo packages
- PX4-Autopilot built for SITL with Gazebo Classic, using a vehicle model whose camera publishes to `/camera/image_raw` <!-- TODO: name the PX4 model / camera bridge used -->
- Python packages: `pip3 install -r requirements.txt` (the YOLOv8n weights `yolov8n.pt` are downloaded automatically on first run)

## Running the simulation
Open four terminals.

1. **Ground robot in Gazebo**
   ```bash
   source /opt/ros/humble/setup.bash
   export TURTLEBOT3_MODEL=burger
   ros2 launch turtlebot3_gazebo empty_world.launch.py
   ```
2. **Ground robot motion**
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/multi_agent_ws/install/setup.bash
   ros2 run agv_control random_walk
   ```
3. **PX4 SITL**
   ```bash
   cd ~/PX4-Autopilot
   HEADLESS=1 make px4_sitl gazebo
   ```
4. **Vision tracker**
   ```bash
   source /opt/ros/humble/setup.bash
   cd ~/multi-agent-drone-tracking
   python3 src/yolo_tracker.py
   ```

The tracker waits for a MAVLink heartbeat, then streams setpoints. It does not arm the vehicle or change the flight mode: take off and switch PX4 to Offboard mode yourself (for example from QGroundControl) once the tracker is running.

## Results
Demo: see the video above (`media/chase_demo.mp4`).

| Metric | Value |
|---|---|
| Mean pixel error while tracking | _TODO_ |
| Time to centre the target after it enters the frame | _TODO_ |
| Share of frames with the target detected | _TODO_ |
| Processing rate (frames per second) | _TODO_ |

<!-- TODO: fill these from a logged run, e.g. by recording error_x / error_y per frame -->

## Limitations
- Proportional control only, so the drone can overshoot and lag behind a turning target.
- No depth estimate: the controller only centres the target in the image and does not estimate distance or 3D position.
- The first detected box is followed, with no tracking ID, so a second object in view can steal the target.
- Tested in simulation only.

## Next steps
- Replace the P controller with PID and tune it against logged tracking error.
- Project pixel coordinates to ground coordinates using camera intrinsics and altitude.
- Add a tracker (e.g. ByteTrack) so the drone keeps the same target.
- Log tracking error per frame and report the metrics above.

## License
MIT. See [LICENSE](LICENSE).
