# teleop_core

ROS 2 Jazzy package for teleoperation using the 3D Systems Touch haptic device.

It is the hub that turns Touch stylus motion into robot commands. While the
clutch button is held, each node maps the stylus motion since the press
(the "anchor") onto the robot pose captured at the same moment. It also applies
viewer/robot-base frame rotations and scaling.

## Tested Environment
| Software | Version |
|:---:|:---:|
| Operating System   | Ubuntu 24.04 |
| ROS Distro         | Jazzy |
| 3DS Touch connection | USB |
| 3DS Touch Driver   | 2025_12_10 |
| OpenHaptics        | 3.4 |

## Dependencies

- A ROS 2 driver for the Touch that publishes the
  [CRTK](https://github.com/collaborative-robotics/crtk-docs)-style topics below, e.g.
  [jhu-saw/sawSensablePhantom](https://github.com/jhu-saw/sawSensablePhantom) (ROS 2 build).
  With the default single-device config, the device is named `arm`:

  | Topic | Type |
  |---|---|
  | `/arm/measured_cp` | `geometry_msgs/PoseStamped` |
  | `/arm/button1`, `/arm/button2` | `sensor_msgs/Joy` (`buttons[0]` = pressed) |

  The bimanual node expects two devices named `left` and `right`.
- `rclpy`, `PyKDL` (`python_orocos_kdl_vendor`), `numpy`. Install with rosdep:

```bash
cd ~/research/colcon_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/teleop_core --ignore-src -y
```

## Build

```bash
cd ~/research/colcon_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select teleop_core
source install/setup.bash
colcon test --packages-select teleop_core && colcon test-result --verbose
```

> If you use pyenv, make sure `/usr/bin/python3` (the Jazzy interpreter) builds
> and runs the package. A pyenv interpreter cannot import `rclpy` or `PyKDL`.

## Nodes

All topic names are parameters (or can be remapped with `-r old:=new`).

### `teleop_xarm7` — xArm7, minimally invasive surgery
```bash
ros2 run teleop_core teleop_xarm7
```
- Button 2 (hold): clutch, which drives the arm. When released, the current robot
  pose is republished so the arm holds still.
- Button 1 (press): toggle the RCM position lock (rotation only while locked).
- Subscribes: `/arm/*`, `/rcm_pos` (`PoseStamped`). Publishes: `/go_to_pose` (`PoseStamped`).
- Parameters: `rate` (100), `position_scale` (5), `orientation_scale` (1),
  `viewer_R_robotbase` (row-major 3x3, default identity), `*_topic`.

### `teleop_kinova_gen3` — Kinova Gen3 7-DoF
```bash
ros2 run teleop_core teleop_kinova_gen3
# or, with the MuJoCo sim, Touch driver and resolved-rate controller in one go:
ros2 launch kinova_gen3_mujoco mujoco_haptic_teleop.launch.py
```
- Button 1 (front button, `/arm/front`), hold: clutch. The press anchors the stylus and
  tool poses, and motion since then drives the arm. On release the current tool pose is
  sent once, so the arm stops where it is.
  If the stylus stream stops while clutched, the arm holds until the clutch is pressed again.
- Button 2 (back button, `/arm/back`), hold: move the hand's fingers, according to the
  hand mode on `/hand/mode` (`std_msgs/String`, latched; default `curl`, set by
  `hand_mode_gui`). Each mode keeps its own alternation:
  - `curl`: the first press curls, then extend, curl, ... on `/hand/curl_command`.
  - `spread`: the first press spreads finger1 and finger2, then close, spread, ... on
    `/hand/spread_command`.

  While held, `+1` or `-1` (`std_msgs/Float64`) is published every cycle, and `0` once on
  release. Changing mode while held stops the motion until the next press. Independent of
  the clutch. In the MuJoCo
  sim, `kinova_gen3_mujoco`'s `hand_tendon_motor` drives the tendon-coupled fingers from it.
- Subscribes: `/arm/measured_cp`, `/arm/front` (`Joy`), `/cartesian_pose_publisher/pose`
  (`PoseStamped`, `base_link`). That pose is the frame the stylus tip drives: whichever
  `tip_frame` the pose publisher streams. In the MuJoCo sim with the hand mounted, that's
  the hand's `grasp_center`. Publishes: `/resolved_rate_controller/desired_pose`
  (`PoseStamped`), consumed by `kinova_gen3_resolved_rate_control`.
- Parameters: `rate` (100), `position_scale` (1, start-up value; changed live by a
  `std_msgs/Float64` on `position_scale_topic`, default `/teleop/position_scale`),
  `orientation_scale` (1), `viewer_R_robotbase` (default `[0,-1,0, 1,0,0, 0,0,1]`: operator behind the robot,
  looking along its +x), `clutch_topic`, `grasp_topic`, `curl_command_topic`, `haptic_timeout` / `robot_pose_timeout` (0.25 s),
  `*_topic`.
- With the default mapping, moving the stylus right, up, or away from you moves the tool
  -y, +z, or +x in `base_link`. Stylus rotations map about the same axes, whatever the
  stylus or tool orientation.

### `hand_mode_gui` — teleop panel: curl / spread switch and button tiles
```bash
ros2 run teleop_core hand_mode_gui   # also started by kinova_gen3_mujoco's teleop launch
```
A small window titled "Teleop panel":
- **Mode switch:** CURL mode (green) or SPREAD mode (blue). It publishes `curl` / `spread`
  on `/hand/mode` (latched) at start-up and on every click. `teleop_kinova_gen3` uses it to
  decide what the back button does.
- **Button tiles** (display only), read from `/arm/front` and `/arm/back`:
  - *Button 1 (front) CLUTCH*: orange while pressed.
  - *Button 2 (back) HAND*: the current mode's colour while pressed, with the mode's
    action in its label.
  - Dark grey means released. Light grey "no signal" means the Touch driver hasn't
    published yet.

- **Position scale buttons:** `0.5x` / `1x` / `2x` (the selected one is purple). A click
  publishes the scale on `/teleop/position_scale` (`std_msgs/Float64`, latched), and
  `teleop_kinova_gen3` applies it at once. Mid-clutch, the node re-anchors at the current
  stylus pose and last commanded tool pose, so the arm doesn't jump; only motion after the
  click uses the new scale.

Parameters: `initial_mode` (`curl`), `position_scales` (`[0.5, 1.0, 2.0]`),
`initial_position_scale` (1.0; the teleop launch passes its `position_scale`),
`hand_mode_topic`, `position_scale_topic`, `front_topic`, `back_topic`. Needs a display.

### `teleop_fr3` — Franka Research 3 on Husky
```bash
ros2 run teleop_core teleop_fr3
```
- Button 2 (hold): clutch.
- Subscribes: `/arm/*`, `/direct_transform` (`Pose`). Publishes: `/go_to_pose` (`Pose`).
- Parameters: `rate` (10), `position_scale` (1), `orientation_scale` (1),
  `viewer_R_robotbase`, `*_topic`.

### `teleop_cmd` — bimanual UVMS (RexROV)
```bash
ros2 run teleop_core teleop_cmd
```
- Per device: hold button 2 to drive that arm. Press button 1 while holding
  button 2 to toggle that side's gripper.
- Both devices, button 1 only: pilot the vehicle by moving both styluses together.
- Subscribes: `/{left,right}/{button1,button2,measured_cp}`, `/arm1/pose`, `/arm2/pose`
  (`Float32MultiArray` `[x,y,z,rx,ry,rz]`).
- Publishes: `/Xd1`, `/Xd2`, `/grippers`, `/rexrov/cmd_vel` (parameter `cmd_vel_topic`).

Example with a remapped robot topic and a different desk orientation:
```bash
ros2 run teleop_core teleop_xarm7 --ros-args \
  -r /rcm_pos:=/my_robot/pose \
  -p position_scale:=2.0 \
  -p viewer_R_robotbase:="[-1.0,0.0,0.0, 0.0,-1.0,0.0, 0.0,0.0,1.0]"
```

## Config

`config/*.yaml` hold UR5 joint-space trajectories that were used by the earlier
`follow_traj` node (not included in this version). They are installed to
`share/teleop_core/config`.

## Publications
The following are publications by the ARMLAB that use this teleoperation package:

1. Sitler, J., Sowrirajan, S., and Wang, L. (2024). "A Bimanual Teleoperation Framework
   for Light Duty Underwater Vehicle-Manipulator Systems." *21st International Conference
   on Ubiquitous Robots* ([Preprint](https://arxiv.org/abs/2404.03790))
