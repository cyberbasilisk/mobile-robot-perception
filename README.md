## Camera-Based Mobile Robot Perception
A custom differential-drive robot with a simulated camera that finds a colored target, centers it in the image, drives up to it, and stops at a set distance. Built with ROS2 Jazzy and Gazebo Harmonic.

### What it does

The follower runs a small state machine.

| State | Condition | Action |
|---|---|---|
| `SEARCH` | No target seen recently | Rotate in place until one appears |
| `TRACK` | Target seen, but off-center | Rotate to center it in the image |
| `APPROACH` | Target centered, still far | Drive forward, steering to keep it centered |
| `ARRIVED` | LIDAR range ahead is under the stop distance | Stop |

### Packages

| Package | Purpose |
|---|---|
| `diff_drive_bringup` | Robot description (URDF/xacro with LIDAR and camera), Gazebo worlds including `target_world.sdf`, Gazebo ↔ ROS2 bridge config, simulation launch file |
| `custom_perception` | `color_detector_node`, `target_follower_node`, and a launch file that starts both |


### Detection

`color_detector_node` uses classical computer vision, with no trained model.

1. Convert the image to HSV, where color is separate from brightness.
2. Threshold for the target color. Red wraps around the hue axis, so it needs two ranges.
3. Clean up noise with a morphological opening.
4. Take the largest contour, and ignore it if it's smaller than `min_area`.
5. Publish its bounding box as a `Detection2D`.

The score is the fraction of the bounding box that the blob fills, which is a crude stand-in for confidence.

Images are converted from `sensor_msgs/Image` to NumPy directly, which avoids a `cv_bridge` dependency.

The detector and the follower only share the `/detections` topic, which uses the standard `vision_msgs` type. The detector can be swapped for a different one (for example a neural-network detector) without touching the follower.

The detector also publishes an annotated image on `/detections/image`, which shows a box around the target in RViz.


### Target Following

`target_follower_node` turns the horizontal offset of the target's box center into a normalized error between -1 and 1 and steers against it. Distance comes from the LIDAR (the smallest reading in a narrow arc straight ahead) instead of estimating it from box size, which is more reliable. If no detection arrives for `lost_timeout` seconds, it goes back to searching.

### Parameters

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| detector | `target_color` | `red` | `red`, `green` or `blue` |
| detector | `min_area` | 150 | Smallest blob (px²) that counts |
| follower | `stop_distance` | 0.6 m | LIDAR range at which it stops |
| follower | `approach_speed` | 0.15 m/s | Forward speed |
| follower | `search_speed` | 0.4 rad/s | Rotation speed while searching |
| follower | `turn_gain` | 0.8 | Steering strength per unit of error |
| follower | `center_tolerance` | 0.12 | How centered counts as centered |
| follower | `lost_timeout` | 1.0 s | Time without a detection before searching again |
| follower | `target_class` | (any) | Only follow detections with this class |

### Robot and world

- Custom differential-drive robot: box chassis, two drive wheels, a low-friction caster, and a 360° LIDAR.
- 640 × 480 camera facing forward from the front of the chassis, set to 15 Hz of simulation time.
- `target_world.sdf`: an 8 × 6 m walled room with a red cylinder (the target) plus a green box and a blue cylinder as distraction, so the detector has to pick the right color.

### Running it

**Requirements:** Ubuntu 24.04, ROS2 Jazzy (desktop), and Gazebo Harmonic (`gz-harmonic`, from the OSRF apt repository).

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-vision-msgs python3-opencv

mkdir -p ~/ros2_ws && cd ~/ros2_ws
git clone <this-repo-url> src
colcon build
source install/setup.bash
```

```bash
# Terminal 1: simulation
ros2 launch diff_drive_bringup spawn_robot.launch.py world:=target_world.sdf

# Terminal 2: detector + target follower
ros2 launch custom_perception target_following.launch.py

# or follow a different color:
ros2 launch custom_perception target_following.launch.py target_color:=green
```

In RViz, add an **Image** display on `/detections/image` (set reliability to Best Effort if it's blank) to see what the detector sees.

Only one node should publish to `/cmd_vel` at a time. Make sure `target_follower_node` is the only publisher.

### Limitations

- **Color only.** Any object of the target color matches, and the detector knows nothing about shape or what an object is.
- **Lighting sensitive.** The thresholds were tuned for this world's lighting.
- **No obstacle avoidance.** While approaching, the robot relies only on the LIDAR stop distance. Something between the robot and the target would stop it or be driven into, depending on where it sits.
- **Low camera.** The camera sits a few centimeters off the ground, so tall objects are cut off at the top of the frame when the robot gets close.
- **Slow simulation.** On the development machine the sim ran below real time, so the camera published about 9 Hz instead of the configured 15 Hz.

### Tech stack

![ROS2](https://img.shields.io/badge/ROS2-22314E?style=flat&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-F58113?style=flat&logo=gazebo&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat&logo=opencv&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-E95420?style=flat&logo=ubuntu&logoColor=white)

### What's next

- A YOLO detector node that publishes the same `/detections` messages, with a comparison against the current color detector (accuracy, frame rate, failure cases).

- Combine the detection's bearing with LIDAR range to place the target on a map and navigate to it with Nav2.
