# ROS2 Search and Rescue

An autonomous **search-and-rescue** ROS 2 package that combines SLAM-based maze exploration with vision-based coloured-beacon detection. As the robot drives itself through an unknown maze in Gazebo, it identifies coloured "beacons" (stacked pairs of coloured cylinders) from its RGB-D camera, projects each beacon into the world frame, and publishes the resulting map of beacon locations, rescue path, and 3D markers for live visualisation in RViz.

This package builds on the autonomous exploration foundation from [ros2-demonstration1](https://github.com/Gowrishankar-1/ros2-demonstration1) and adds the **perception + world-mapping** layer required for the search-and-rescue task.

---

## Table of Contents
- [What This Repo Contains](#what-this-repo-contains)
- [System Architecture](#system-architecture)
- [Topics](#topics)
- [Beacon Configuration](#beacon-configuration)
- [Learning Objectives](#learning-objectives)
- [Dependencies](#dependencies)
- [Build & Run](#build--run)
- [File Layout](#file-layout)

---

## What This Repo Contains

This is a ROS 2 Python package (`ament_python`) that provides:

1. **Autonomous maze exploration** — launched via `nav2_bringup` SLAM + Nav2 navigation stack and an external `ecte477_starter_python/maze_explorer3` node that handles frontier-based exploration. A delayed `std_msgs/String` publish on `/start_explore` kicks off the exploration ~15 s after launch.
2. **Coloured beacon perception** — an OpenCV pipeline that performs HSV colour segmentation on the colour camera stream to detect red, yellow, green, and blue regions, then pairs the two largest stacked regions into a candidate beacon (top colour + bottom colour).
3. **Beacon identification** — the detected top/bottom colour pair is matched against a YAML-loaded beacon table (`param/beacons_6.yaml`) to recover the beacon ID. Each beacon is only reported once.
4. **2D → 3D world projection** — using the depth image, camera intrinsics (`K`), and the latest odometry-derived pose, beacon pixel coordinates are back-projected through the camera model and transformed into the `map` frame.
5. **Visualisation + downstream publishing** — the SLAM occupancy grid is republished as a "rescue map", the full robot trajectory is published as a `nav_msgs/Path`, beacon positions are published as `visualization_msgs/MarkerArray` spheres, and a custom `shankar_messages/Beacon` message is emitted for each detected beacon.
6. **Pre-configured launch + RViz layout** — `launch/start_all.launch.xml` brings up the entire stack (SLAM, Nav2, explorer, image bridge, perception node, RViz) in one command.

## System Architecture

```
                 ┌──────────────────────┐
                 │   Gazebo simulation  │
                 │  (TurtleBot3 + maze) │
                 └──────────┬───────────┘
                            │ /camera/image_raw, /camera/depth, /camera/camera_info,
                            │ /odom, /scan, /tf
                            ▼
   ┌────────────────────────────────────────────────────────┐
   │  nav2_bringup SLAM  +  ecte477 navigation_launch       │
   │  maze_explorer3 (frontier exploration)                 │
   └──────────┬─────────────────────────────────────────────┘
              │ /map
              ▼
   ┌──────────────────────────────────────────────────────────┐
   │   demonstration2/my_node.py  ("param_reader")            │
   │                                                          │
   │   • HSV colour segmentation (red/yellow/green/blue)      │
   │   • Stacked-pair → beacon ID via beacons_6.yaml          │
   │   • Depth + K + odom → world-frame projection            │
   │   • De-duplication via found_beacons[]                   │
   └──────────┬───────────────────────────────────────────────┘
              │
              ├── /ecte477/rescue_map      (OccupancyGrid)
              ├── /ecte477/rescue_path     (Path)
              ├── /ecte477/rescue_markers  (MarkerArray)
              └── /ecte477/beacons         (shankar_messages/Beacon)
                            │
                            ▼
                         RViz2
```

## Topics

### Subscribed
| Topic | Type | QoS | Purpose |
|---|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | Transient local, Reliable | SLAM occupancy grid |
| `/odom` | `nav_msgs/Odometry` | Default | Robot pose → camera-to-world transform + trajectory |
| `/camera/image_raw` | `sensor_msgs/Image` | Volatile, Best effort | RGB frame for HSV detection |
| `/camera/depth` | `sensor_msgs/Image` | Volatile, Best effort | Depth for pixel → 3D back-projection |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Volatile, Best effort | Intrinsics `K` |

### Published
| Topic | Type | Purpose |
|---|---|---|
| `/ecte477/rescue_map` | `nav_msgs/OccupancyGrid` | Republished map for the rescue task |
| `/ecte477/rescue_path` | `nav_msgs/Path` | Cumulative robot trajectory in the `map` frame |
| `/ecte477/rescue_markers` | `visualization_msgs/MarkerArray` | 30 cm green spheres at each detected beacon |
| `/ecte477/beacons` | `shankar_messages/Beacon` | Custom message: ID, top colour, bottom colour, world position |

## Beacon Configuration

Beacons are defined in `param/beacons_6.yaml` as parallel arrays:

```yaml
param_reader:
    ros__parameters:
        beacons:
            id:     [0, 1, 2, 3]
            top:    ['red', 'blue',   'green',  'blue']
            bottom: ['yellow', 'red', 'yellow', 'green']
```

Each entry defines a beacon by the colour of its top half and bottom half. Update this file to match the beacons present in your simulation world.

## Learning Objectives

This project was built to consolidate the following ROS 2 / robotics concepts. Each one maps directly to code in `demonstration2/my_node.py`:

1. **Integrating SLAM, Nav2, and a custom perception node** in a single launch file (`launch/start_all.launch.xml`) — understanding how `nav2_bringup`, an external exploration node, an image bridge, and a domain-specific node compose into one runnable system.
2. **QoS profiles** — using `Transient Local + Reliable` for latched map data and `Volatile + Best Effort` for high-rate camera streams, instead of the default profile. Choosing the wrong QoS is one of the most common reasons "my subscriber doesn't receive anything" in ROS 2.
3. **Loading structured parameters from YAML** at runtime via `declare_parameter` with typed parameter types (`INTEGER_ARRAY`, `STRING_ARRAY`), driven by a `<param from="..."/>` block in the launch file.
4. **OpenCV + `cv_bridge` interop** — converting `sensor_msgs/Image` to OpenCV `Mat`, then doing Gaussian blur → BGR→HSV → multi-range `inRange` masking → morphological open → contour extraction → bounding box.
5. **HSV colour segmentation** — including the **dual-range red trick** (red wraps around the hue axis, so two ranges `0–20` and `160–180` are unioned).
6. **Pairing detections into a structured target** — sorting contours by area, taking the top two, ordering them by vertical centroid (`cy`) to identify "top" vs "bottom", and looking up the resulting colour pair in the YAML table.
7. **Pinhole camera back-projection** — using `K⁻¹ · [u, v, 1]ᵀ · depth` to lift a pixel into 3D camera coordinates, then applying the camera-frame → robot-frame axis swap (`z, -x, -y`) and the odometry-derived 4×4 SE(3) transform to land in world coordinates.
8. **Working with SE(3) transforms in Python** — using `tf_transformations` to convert `geometry_msgs/Pose` into a 4×4 homogeneous transform (see `transformations.py`, adapted from a community snippet).
9. **Designing a custom message** — consuming `shankar_messages/Beacon` (defined in a separate package) so that beacon information (ID, top, bottom, world position, timestamp) is published as one coherent typed unit.
10. **Building cumulative visual state** — appending to a `nav_msgs/Path` for the trajectory and to a `MarkerArray` for beacons, and re-publishing the whole array each time so RViz always shows the full set.
11. **Idempotent detection** — gating each beacon ID with a `found_beacons[]` flag so the same beacon is reported only once, regardless of how many frames it appears in.

## Dependencies

ROS 2 (tested on Humble) plus:

- `rclpy`, `nav_msgs`, `geometry_msgs`, `sensor_msgs`, `std_msgs`, `visualization_msgs`
- `cv_bridge`, `tf_transformations`
- Python: `opencv-python`, `imutils`, `numpy`
- External packages in the same workspace:
  - `ecte477` (Nav2 configuration + `navigation_launch.py`)
  - `ecte477_starter_python` (provides the `maze_explorer3` frontier explorer)
  - `shankar_messages` (defines the custom `Beacon.msg`)
  - `ros_gz_image` (depth image bridge from Gazebo)
  - `nav2_bringup`

> Note: `package.xml` currently has a few typos in dependency tags (`visualization_msg`, `snesor_msgs`, `cv_bride`). These are harmless at runtime as long as the underlying packages are installed in the workspace, but should be cleaned up.

## Build & Run

From the workspace root (`ros2_ws/`):

```bash
# Build only this package + its custom-message dependency
colcon build --packages-select shankar_messages demonstration2
source install/setup.bash

# Launch the full stack (Gazebo should already be running with the maze world)
ros2 launch demonstration2 start_all.launch.xml
```

What you should see:
- Gazebo simulating the maze world and the robot
- RViz showing the `rescue_map`, the cumulative `rescue_path`, and green spheres appearing at beacon locations as they are detected
- Terminal log lines such as `Beacon found: id=2, top=green, bottom=yellow, x=1.42, y=-0.83, z=0.00`

## File Layout

```
.
├── demonstration2/
│   ├── __init__.py
│   ├── my_node.py            # Main perception + mapping node
│   └── transformations.py    # Pose → 4×4 SE(3) helpers (community-sourced)
├── launch/
│   └── start_all.launch.xml  # Brings up SLAM, Nav2, explorer, perception, RViz
├── param/
│   └── beacons_6.yaml        # Beacon ID ↔ colour-pair table
├── resource/
│   └── demonstration2        # ament resource marker (required by ament_python)
├── rviz/
│   └── my_layout.rviz        # Pre-configured RViz display set
├── test/
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

---

Built as part of the **ECTE477 — Robotics & Perception** coursework.
