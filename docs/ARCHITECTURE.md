# Architecture Notes

## System Goal

The system implements a ROS 2 perception-to-action pipeline for an Ackermann-steered mobile robot in Gazebo Ignition. The robot must detect a box target from camera input and drive toward it while ignoring sphere, cylinder, and capsule decoys.

## High-Level Flow

```text
Gazebo Ignition
  ├── world: shapes.sdf
  ├── robot: ack.urdf.xacro
  ├── camera sensor -> /camera/image_raw
  ├── AckermannSteering plugin <- /cmd_vel
  └── odometry -> /odom

ROS 2
  ├── ros_gz_bridge
  ├── robot_state_publisher
  ├── box_detector
  │     └── publishes /target_box
  └── ackermann_controller
        └── publishes /cmd_vel
```

## Package Components

| Component | File | Role |
|---|---|---|
| Robot description | `urdf/ack.urdf.xacro` | Defines chassis, wheels, steering joints, camera, and Ackermann plugin |
| World | `worlds/shapes.sdf` | Defines ground plane, target box, and decoys |
| Bridge config | `config/bridge.yaml` | Maps camera, cmd_vel, odom, and clock between Gazebo and ROS |
| Launch | `launch/sim.launch.py` | Starts Gazebo, robot spawn, bridges, detector, and controller |
| Detector | `box_detector_node.py` | Detects the box from camera image and publishes target error |
| Controller | `ackermann_controller_node.py` | Converts target error into forward velocity and steering-like angular velocity |
| Shuffle helper | `shuffle_shapes.py` | Randomly assigns objects to fixed ground-plane slots |

## Topic Contract

```text
/camera/image_raw                  sensor_msgs/Image
/target_box                        std_msgs/Float32MultiArray
/cmd_vel                           geometry_msgs/Twist
/odom                              nav_msgs/Odometry
/clock                             rosgraph_msgs/Clock
/box_detector/debug_image          sensor_msgs/Image
/box_detector/mask_image           sensor_msgs/Image
/box_detector/debug_text           std_msgs/String
/ackermann_controller/debug_text   std_msgs/String
```

## Perception Contract

The detector publishes:

```text
/target_box = [detected, error_x, area_ratio]
```

- `detected`: `1.0` when the target box is selected, otherwise `0.0`.
- `error_x`: normalized horizontal image error.
- `area_ratio`: approximate image coverage of the selected box.

## Control Contract

The controller subscribes to `/target_box` and publishes `/cmd_vel`.

The Gazebo Ackermann plugin receives `/cmd_vel` and applies steering through the configured steering and rear-wheel joints. The controller deliberately avoids commands with zero forward velocity and nonzero angular velocity, because that would resemble differential-drive spin-in-place behavior.

## Shuffling Design

`shuffle_shapes.py` modifies only the x/y pose entries of the four object models:

```text
target_box
decoy_sphere
decoy_capsule
decoy_cylinder
```

Allowed slots:

```text
(3.0,  0.7)
(3.0,  0.0)
(3.0, -0.7)
(3.0, -1.5)
```

The script preserves object geometry and z/roll/pitch/yaw values, so the test changes placement but not shape identity.
