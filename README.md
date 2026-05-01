## Implemented Pipeline

```
Gazebo Ignition world
        |
        | /camera/image_raw
        v
OpenCV box_detector node
        |
        | /target_box = [detected, normalized_error_x, area_ratio]
        v
Ackermann controller node
        |
        | /cmd_vel
        v
Gazebo AckermannSteering plugin
```

## Key Features

- Ackermann steering plugin integrated in `ack.urdf.xacro`.
- Camera sensor integrated on the robot front link.
- ROS 2 to Gazebo bridges configured through `config/bridge.yaml`.
- OpenCV perception node detects the cube/box target using contour geometry.
- Decoys are rejected using aspect ratio, circularity, rectangularity, extent, vertex count, and corner count.
- Controller uses visual servoing from image error.
- Robot does not spin in place.
- Object shuffling is supported through launch arguments and `shuffle_shapes.py`.
- Debug image, mask image, and text topics are published for verification.

## Repository Structure

```text
greenswip_ws/
├── README.md
├── docs/
│   ├── ARCHITECTURE.md
│   ├── DEBUG_AND_PROMPT_LOG.md
│   └── Debug_and_Prompt_Log.pdf
└── src/
    └── greenswip_ackermann/
        ├── config/
        │   └── bridge.yaml
        ├── greenswip_ackermann/
        │   ├── ackermann_controller_node.py
        │   ├── box_detector_node.py
        │   └── shuffle_shapes.py
        ├── launch/
        │   └── sim.launch.py
        ├── urdf/
        │   └── ack.urdf.xacro
        ├── worlds/
        │   └── shapes.sdf
        ├── package.xml
        ├── setup.cfg
        └── setup.py
```

## Assumptions

- ROS 2 Humble environment on Ubuntu 22.04 or compatible setup.
- Gazebo Ignition command is available as `ign gazebo`.
- ROS-Gazebo bridge packages are installed and expose `ros_gz_bridge` and `ros_gz_sim`.
- The assignment allows defining custom topic names, so the workspace uses the topic map below.

## Topic Map

| Topic | Direction | Message Type | Purpose |
|---|---|---|---|
| `/camera/image_raw` | Gazebo to ROS | `sensor_msgs/msg/Image` | Robot camera feed |
| `/target_box` | ROS internal | `std_msgs/msg/Float32MultiArray` | Detector output: `[detected, error_x, area_ratio]` |
| `/cmd_vel` | ROS to Gazebo | `geometry_msgs/msg/Twist` | Velocity command consumed by Ackermann plugin |
| `/odom` | Gazebo to ROS | `nav_msgs/msg/Odometry` | Robot odometry |
| `/clock` | Gazebo to ROS | `rosgraph_msgs/msg/Clock` | Simulation time |
| `/box_detector/debug_image` | ROS internal | `sensor_msgs/msg/Image` | Annotated camera image |
| `/box_detector/mask_image` | ROS internal | `sensor_msgs/msg/Image` | Binary perception mask |
| `/box_detector/debug_text` | ROS internal | `std_msgs/msg/String` | Perception decision log |
| `/ackermann_controller/debug_text` | ROS internal | `std_msgs/msg/String` | Controller decision log |

## Dependencies

Install ROS 2 and Gazebo bridge dependencies before building. Example for ROS 2 Humble:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-cv-bridge \
  ros-humble-ros-gz-sim \
  ros-humble-ros-gz-bridge \
  python3-opencv
```

## Build

From the workspace root:

```bash
cd greenswip_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run the Default World

```bash
ros2 launch greenswip_ackermann sim.launch.py
```

This starts:

- Gazebo Ignition with `worlds/shapes.sdf`
- robot spawn from `ack.urdf.xacro`
- robot state publisher
- ROS-Gazebo bridge
- OpenCV box detector
- Ackermann controller

## Run Shuffled Test Cases

The assignment requires the robot to work when the four objects are shuffled. Run at least three seeds for the video demonstration:

```bash
ros2 launch greenswip_ackermann sim.launch.py shuffle:=true seed:=1
ros2 launch greenswip_ackermann sim.launch.py shuffle:=true seed:=2
ros2 launch greenswip_ackermann sim.launch.py shuffle:=true seed:=3
```

The shuffle script only changes x/y object positions. It preserves z, roll, pitch, yaw, and each object's shape geometry.

Allowed ground-plane slots:

```text
(3.0,  0.7)
(3.0,  0.0)
(3.0, -0.7)
(3.0, -1.5)
```

## Debug and Verification Commands

List active topics:

```bash
ros2 topic list
```

Check detector output:

```bash
ros2 topic echo /target_box
```

Check controller output:

```bash
ros2 topic echo /cmd_vel
```

View camera/debug images:

```bash
rqt_image_view /camera/image_raw
rqt_image_view /box_detector/debug_image
rqt_image_view /box_detector/mask_image
```

## Perception Logic Summary

`box_detector_node.py` uses a staged OpenCV pipeline:

1. Convert camera frame to grayscale.
2. Apply Gaussian blur.
3. Build a dark-object mask inside a region of interest.
4. Extract external contours.
5. Compute contour features:
   - aspect ratio
   - area ratio
   - extent
   - circularity
   - rotated-rectangle fill ratio
   - polygon vertex count
   - corner count
6. Reject non-box shapes:
   - tall aspect ratio rejects cylinder/capsule
   - high circularity rejects sphere
   - low rectangularity or weak corners reject unstable contours
7. Publish the selected box centroid error and approximate area ratio.

Output format:

```text
/target_box = [detected, error_x, area_ratio]
```

Where:

- `detected = 1.0` means the box was selected.
- `error_x < 0` means the box is left of the image center.
- `error_x > 0` means the box is right of the image center.
- `area_ratio` increases as the robot gets closer to the box.

## Control Logic Summary

`ackermann_controller_node.py` converts target error into forward motion and steering:

- If no box is detected, the robot stops safely.
- If the box is visible, the robot moves forward and curves toward it.
- Angular velocity is derived from an approximate bicycle-model relation:

```text
angular_z = speed / wheel_base * tan(steer_angle)
```

- Speed is reduced during sharper turns and while approaching the target.
- The robot stops only after the box occupies the configured stop area for several consecutive frames.
- The controller never commands spin-in-place behavior.

## Important Parameters

Controller parameters in `ackermann_controller_node.py`:

| Parameter | Default | Meaning |
|---|---:|---|
| `wheel_base` | `0.295` | Wheelbase used in angular velocity conversion |
| `max_steer` | `0.524` rad | Steering saturation limit |
| `base_speed` | `0.32` m/s | Nominal forward speed |
| `min_speed` | `0.16` m/s | Minimum moving speed while target is seen |
| `kp_steer` | `0.70` | Proportional steering gain |
| `stop_area_ratio` | `0.60` | Stop when box is close enough |
| `stop_confirm_frames` | `4` | Consecutive frames required before stopping |

Detector thresholds are defined near the top of `box_detector_node.py`.
