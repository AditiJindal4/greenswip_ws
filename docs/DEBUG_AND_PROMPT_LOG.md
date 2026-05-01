## The Debug & Prompt Log

### A. Initial AI Prompts

AI assistance was used incrementally. The first prompts asked for requirement extraction, workspace layout guidance, and implementation direction rather than requesting a complete finished workspace in one step. Code was then requested only after the architecture, plugin choices, and node responsibilities were defined. Representative prompts were:

- Give exact requirements for this assignment and break them into ROS 2 deliverables.
- Suggest a clean ROS 2 workspace layout for this assignment and guide me on which files I should create for launch, URDF/Xacro, bridge configuration, perception, control, shuffling, and documentation.
- Guide me on the Gazebo Ignition plugins and ROS-Gazebo bridge directions needed for an Ackermann robot with a camera; do not assume a differential-drive robot.
- Update the URDF/Xacro to include the correct camera sensor and Ackermann steering plugin while preserving the original visual and collision structure.
- Using this basic perception idea - subscribe to `/camera/image_raw`, isolate the object region, find the target centroid, and publish `[detected, error_x, area_ratio]` - write the first detector node.
- Improve the detector using the current robust logic: contour filtering, aspect ratio, extent, circularity, rotated-rectangle fill ratio, polygon vertices, corner checks, and debug image/mask/text topics.
- Using this basic controller idea - steer proportionally from image error and drive forward until the target is close - write an initial Ackermann-compatible controller node.
- Improve the controller using the current logic: steering saturation, bicycle-model angular conversion, speed reduction on sharp turns, area-based stop confirmation, and no spin-in-place behavior.
- Create a shuffle script that randomly assigns the box, sphere, cylinder, and capsule only to `(3.0, 0.7)`, `(3.0, 0.0)`, `(3.0, -0.7)`, and `(3.0, -1.5)`, while preserving each shape.
- Create `README.md` and `docs/ARCHITECTURE.md` for the final ROS 2 project, including run commands, topic map, architecture summary, and debugging commands.

### B. AI Hallucinations and Corrections

The AI responses were useful for planning and first drafts, but the implementation required verification and correction before the workspace worked reliably.

- **Workspace over-assumption:** early guidance sometimes implied a generic ROS 2 package layout. The final structure was adjusted to match the actual package name, launch file, config folder, URDF folder, world file, and Python node entry points.
- **Gazebo version mismatch:** some suggestions mixed Gazebo Classic, Ignition Gazebo, and newer Gazebo Sim plugin names. The final system uses the Ignition command path and Ignition-compatible plugin names.
- **Missing sensor system:** adding a camera sensor to the URDF was not sufficient. The world also needed the Gazebo Sensors system with an Ogre2 render engine so images were published reliably.
- **Incorrect kinematic behavior:** some controller drafts resembled differential-drive logic by stopping and rotating in place. This was replaced with forward visual-servo tracking and saturated finite-radius steering.
- **Over-simple perception:** the first detector logic was too close to basic thresholding. The final detector adds contour geometry checks and debug outputs so the box is selected while sphere, cylinder, and capsule decoys are rejected.
- **Unbounded shuffling:** early randomization ideas moved objects arbitrarily. The final shuffle utility only reassigns the four objects to the specified slots while preserving geometry and orientation.
- **Documentation gaps:** the first notes did not explain the topic contract or debugging workflow clearly enough. `README.md` and `ARCHITECTURE.md` were added to make the repository submission self-contained.

### C. Debugging Procedure

- Validated the SDF world and robot spawn before launching perception or control.
- Brought up bridge mappings one topic at a time: `/clock`, `/camera/image_raw`, `/cmd_vel`, and `/odom`.
- Verified the camera stream before tuning OpenCV thresholds.
- Used `/box_detector/debug_image`, `/box_detector/mask_image`, and `/box_detector/debug_text` to inspect contour rejection reasons.
- Checked that `/cmd_vel` contained forward motion while turning and did not include spin-in-place commands.
- Repeated shuffled tests using deterministic seeds so failures could be reproduced.

## Robustness Evaluation

The workspace supports a launch-time shuffle mode. With shuffle enabled, the four objects are reassigned to the allowed positions `(3.0, 0.7)`, `(3.0, 0.0)`, `(3.0, -0.7)`, and `(3.0, -1.5)`. The z coordinate, roll, pitch, yaw, and shape geometry are preserved.

```bash
ros2 launch greenswip_ackermann sim.launch.py shuffle:=true seed:=1
ros2 launch greenswip_ackermann sim.launch.py shuffle:=true seed:=2
ros2 launch greenswip_ackermann sim.launch.py shuffle:=true seed:=3
```

These seeded runs are intended for the required 2-3 minute demonstration video. Each run should show the Gazebo window, active terminal output, detector debug stream, and the robot reaching the box after the shuffle.
