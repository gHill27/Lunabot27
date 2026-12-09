# Lunabotics Sim 2027

Simulation environment for our robot in the 2027 NASA Lunabotics challenge. Built for **ROS 2 Jazzy** and **Gazebo Harmonic** on **Ubuntu 24.04**.

**What you get:** the Artemis arena in Gazebo, our robot model with RealSense and Astra cameras plus a LiDAR, RTAB-Map for mapping, and Nav2 for autonomous navigation.

## Contents

1. [Quick start](#quick-start)
2. [First-time setup](#first-time-setup)
3. [Launch files](#launch-files)
4. [Mapping + Navigation (`Mapping.launch.py`)](#mapping--navigation-mappinglaunchpy)
5. [Launch arguments reference](#launch-arguments-reference)
6. [Common recipes](#common-recipes)
7. [Driving and sending goals](#driving-and-sending-goals)
8. [Optional nodes](#optional-nodes)
9. [Troubleshooting](#troubleshooting)

---

## Quick start

Already set up? Everything you need is three commands:

```bash
lunabot                                   # enter the venv + workspace overlay
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch lunabotics_sim Mapping.launch.py
```

Gazebo opens first. About 10 seconds later RTAB-Map starts, then Nav2 and RViz, then the startup node (see the [timeline](#startup-timeline)). Wait for all of them before sending goals.

---

## First-time setup

### 1. Install ROS 2 Jazzy

Follow the [official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then:

```bash
sudo apt install -y ros-jazzy-desktop ros-dev-tools python3-venv python3-pip \
  python3-rosdep python3-colcon-common-extensions
```

### 2. Clone the repo

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <repo_url>
```

### 3. Install ROS dependencies (apt, via rosdep)

```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null || true
rosdep update
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

ROS packages (Nav2, RTAB-Map, ros_gz, etc.) come from here, **not** from pip.

If rosdep misses any, install them by hand:

```bash
sudo apt install -y ros-jazzy-nav2-bringup ros-jazzy-rtabmap-ros ros-jazzy-ros-gz \
  ros-jazzy-robot-localization ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-image-view
```

### 4. Create the Python venv

Use the system Python explicitly (not conda), and keep `--system-site-packages` so the venv can see ROS's Python packages:

```bash
/usr/bin/python3 -m venv --system-site-packages ~/venvs/lunabotics
source ~/venvs/lunabotics/bin/activate
pip install -r ~/ros2_ws/src/<repo_name>/requirements.txt
```

Check that `~/venvs/lunabotics/pyvenv.cfg` shows `home = /usr/bin`.

### 5. Add the shell setup to `~/.bashrc`

Run this once:

```bash
cat >> ~/.bashrc << 'EOF'

# ===== Lunabotics =====
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=<pick_a_unique_number>

# pip refuses to install unless a virtualenv is active
export PIP_REQUIRE_VIRTUALENV=true

# Enter the Lunabotics environment (venv + workspace overlay)
lunabot() {
  while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
  source ~/venvs/lunabotics/bin/activate || return 1
  [ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
  echo "lunabotics venv active: $VIRTUAL_ENV"
}
EOF
exec bash
```

Notes:

- The venv is **not** activated automatically. Run `lunabot` in every terminal where you work on this project.
- If you use conda, disable auto-activation so it doesn't shadow the system Python: `conda config --set auto_activate_base false` (use `auto_activate` if that key is rejected).
- Pick a different `ROS_DOMAIN_ID` from your teammates if you share a network, or you'll see each other's topics.

### 6. Build

Always build with the venv active, so node scripts use the venv's Python:

```bash
lunabot
cd ~/ros2_ws
colcon build --symlink-install --packages-select lunabotics_sim
source install/setup.bash
```

### 7. Verify

```bash
lunabot
python -c "import rclpy, open3d; print('ok')"
```

If this prints `ok`, you're ready to launch.

---

## Launch files

| File | What it does | When to use it |
|---|---|---|
| `lunabotics_arena.launch.py` | Gazebo + arena, spawns the robot, robot state publisher, motor interface, and the ROS↔Gazebo bridge | Teleop, sensor checks, anything without autonomy |
| `Mapping.launch.py` | Everything above, **plus** camera sync, RTAB-Map, obstacle detection, Nav2, RViz, and the startup node | Mapping and autonomous navigation |

`Mapping.launch.py` includes `lunabotics_arena.launch.py`, so you never launch both.

### Arena only

```bash
ros2 launch lunabotics_sim lunabotics_arena.launch.py
```

This brings up the Artemis arena, spawns the robot, and starts `robot_state_publisher`, `motor_interface.py`, and the bridge (`/clock`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, `/imu`, camera topics, and the joint command/state topics).

---

## Mapping + Navigation (`Mapping.launch.py`)

```bash
ros2 launch lunabotics_sim Mapping.launch.py
```

### How it fits together

```mermaid
flowchart LR
    subgraph Arena["lunabotics_arena.launch.py"]
        GZ[Gazebo + arena] --> BR[ros_gz_bridge]
        RSP[robot_state_publisher]
        MI[motor_interface.py]
    end

    BR -- "/camera/camera/*" --> SYNC[rgbd_sync x2 + rgbdx_sync]
    SYNC -- "/rgbd_images" --> RTAB[RTAB-Map]
    BR -- "/scan, /odom" --> RTAB
    RTAB -- "/map" --> NAV2[Nav2]

    BR -- "depth image" --> D2C[point_cloud_xyz]
    D2C -- "/camera/depth_registered/points" --> OBS[obstacles_detection]
    OBS -- "obstacle cloud" --> NAV2

    NAV2 -- "/cmd_vel" --> BR
    NAV2 --- RVIZ[RViz2]
    START[startup.py] -.-> NAV2
```

In plain terms:

1. **Arena launch** starts Gazebo, spawns the robot, and bridges sensor data into ROS.
2. **Camera sync nodes** combine each camera's RGB, depth, and camera info into one `RGBDImage` message. A final node merges both cameras into a single `/rgbd_images` stream.
3. **RTAB-Map** (`rtabmap_slam`) fuses `/rgbd_images`, `/scan`, and `/odom` into an occupancy map on `/map`. Parameters live in `config/rtab_params.yaml`. It runs with `--delete_db_on_start`, so every launch begins with an empty map.
4. **Obstacle pipeline:** `point_cloud_xyz` converts the RealSense depth image into a downsampled point cloud, and `obstacles_detection` splits it into ground and obstacles. Nav2's costmaps use the obstacle cloud.
5. **Nav2** is launched with `navigation_launch.py` and `config/nav2_params.yaml` (planner, controller, behavior server, collision monitor, and so on). There is no `map_server` or AMCL here: RTAB-Map provides `/map` and the map→odom transform.
6. **RViz2** opens with Nav2's default view, so you can send goals.
7. **`startup.py`** (the startup spin node) runs last, once the rest of the stack is ready. Disable it with `run_startup:=false`.

### Startup timeline

Staggered starts keep nodes from racing each other. Times are seconds after launch.

| Time | What starts |
|---|---|
| 0 s | Gazebo + arena, `robot_state_publisher`, `motor_interface`, camera sync nodes |
| 4 s | Robot spawns in the arena |
| 5 s | ROS↔Gazebo bridge |
| 10 s | RTAB-Map, `rtabmap_viz` (if enabled), `point_cloud_xyz`, `obstacles_detection` |
| 12 s | Nav2 and RViz2 (if enabled) |
| 15 s | `startup.py` (if enabled) |

Give it about 20 seconds after Gazebo appears before sending a goal. Early Nav2 goals fail with TF or costmap errors.

---

## Launch arguments reference

Pass arguments as `name:=value` after the launch file. Booleans must be lowercase `true` / `false`.

```bash
ros2 launch lunabotics_sim Mapping.launch.py --show-args    # list every argument
```

### `Mapping.launch.py`

| Argument | Default | Description |
|---|---|---|
| `use_sim` | `true` | `true` launches Gazebo and the simulated robot. `false` skips Gazebo, the bridge, and `robot_state_publisher` (for real hardware). |
| `use_sim_time` | `true` | Use the `/clock` topic instead of wall time. Keep `true` in simulation. |
| `headless` | `false` | `true` runs the Gazebo server only, with no GUI. Good for slow machines or remote runs. |
| `use_rviz` | `true` | Open RViz2 with the Nav2 default view. |
| `use_rtabmap_viz` | `false` | Open the RTAB-Map visualizer (extra window, extra CPU). |
| `run_startup` | `true` | Run `startup.py` (the startup spin node) at t = 15 s. Set `false` for manual driving. |

### `lunabotics_arena.launch.py`

Same as above for `use_sim`, `use_sim_time`, and `headless`, plus:

| Argument | Default | Description |
|---|---|---|
| `use_realsense` | `false` | Launch the RealSense hardware node (640x480 at 30 Hz, color + depth). Only applies when `use_sim:=false`. |
| `use_astra` | `false` | Launch the Orbbec Astra hardware node. Only applies when `use_sim:=false`. |

> **Heads up (current limitations):**
>
> - `Mapping.launch.py` does not forward `use_realsense` / `use_astra` to the arena launch. On real hardware, start the cameras separately or add the pass-through.
> - Several nodes in `Mapping.launch.py` (RTAB-Map, the sync nodes, Nav2, RViz) have `use_sim_time` hard-coded to `true`. `use_sim_time:=false` does not yet change them, so a real-hardware run needs those edited.

### Where to change things that are not launch arguments

| What | Where |
|---|---|
| RTAB-Map parameters (loop closure, grid, detection rate) | `config/rtab_params.yaml` |
| Nav2 (controller, costmaps, behavior server, collision monitor) | `config/nav2_params.yaml` |
| Obstacle detection thresholds, range, and ground height | `obstacles` node in `Mapping.launch.py` (`GROUND_Z` at the top) |
| Point cloud decimation, voxel size, max depth | `depth_to_cloud` node in `Mapping.launch.py` |
| Robot spawn pose | `spawn_entity` in `lunabotics_arena.launch.py` (`-x -y -z`) |
| Gazebo physics (step size, real-time factor) | `worlds/artemis_arena.sdf` |

---

## Common recipes

```bash
# Full stack with GUI (default)
ros2 launch lunabotics_sim Mapping.launch.py

# Lighter on the CPU: no Gazebo window
ros2 launch lunabotics_sim Mapping.launch.py headless:=true

# Debug mapping: open the RTAB-Map visualizer
ros2 launch lunabotics_sim Mapping.launch.py use_rtabmap_viz:=true

# Manual driving only: no startup node, no RViz
ros2 launch lunabotics_sim Mapping.launch.py run_startup:=false use_rviz:=false

# Remote or CI run: no windows at all
ros2 launch lunabotics_sim Mapping.launch.py headless:=true use_rviz:=false

# Just the arena and robot (teleop, sensor checks)
ros2 launch lunabotics_sim lunabotics_arena.launch.py
```

Arguments combine freely.

---

## Driving and sending goals

### Keyboard teleop

With the simulation running, in a second terminal (run `lunabot` first):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

If it's missing: `sudo apt install ros-jazzy-teleop-twist-keyboard`.

```
   u    i    o
   j    k    l
   m    ,    .
```

- `i` / `,`: forward / backward
- `j` / `l`: turn left / right
- `u` / `o` / `m` / `.`: diagonal movement
- `k`: stop
- `q` / `z`: increase / decrease overall speed
- `w` / `x`: increase / decrease linear speed only
- `e` / `c`: increase / decrease angular speed only

This publishes `geometry_msgs/msg/Twist` on `/cmd_vel`. Confirm messages are flowing with:

```bash
ros2 topic echo /cmd_vel
```

> Autonomous goals and teleop both write to `/cmd_vel`. Don't use both at once.

### Send a Nav2 goal

1. Wait about 20 seconds after launch (see the [timeline](#startup-timeline)).
2. In RViz, click **Nav2 Goal** in the toolbar.
3. Click and drag on the map: click for position, drag for heading.

### Quick health checks

```bash
ros2 topic hz /scan                    # LiDAR is publishing
ros2 topic hz /rgbd_images             # camera sync is working
ros2 topic echo /map --once            # RTAB-Map is producing a map
ros2 run tf2_tools view_frames         # map -> odom -> base_link chain exists
```

---

## Optional nodes

These are defined in the launch files but **not** started by default. Run them on their own, or add them to the `LaunchDescription` at the bottom of the launch file:

| Node | Run it with |
|---|---|
| Fiducial (ArUco) tracker | `ros2 run lunabotics_sim fiducial.py` |
| Canny edge detector | `ros2 run lunabotics_sim CannyEdgeDetector.py` |
| ORB detector | `ros2 run lunabotics_sim OrbDetector.py` |
| Depth node | `ros2 run lunabotics_sim Depth.py` |
| EKF (`robot_localization`, `config/ekf.yaml`) | defined in `Mapping.launch.py`, not yet added to the launch list |

### Viewing the ArUco detection

With the fiducial node running, open a separate sourced terminal:

```bash
ros2 run rqt_image_view rqt_image_view
```

When the GUI loads, change the topic (top left) to `/fiducial_tracker/debug_image`. You should see the ArUco tag being recognized without moving the robot.

---

## Troubleshooting

**Robot doesn't move on a Nav2 goal**
Check each stage in order: `ros2 topic echo /plan`, then `/cmd_vel_nav`, then `/cmd_vel`. The first silent topic is where the chain breaks. A common cause is the collision monitor stopping the robot because a sensor source is invalid or silent. Check its `source_timeout` and topic names in `nav2_params.yaml`.

**`robot_state_publisher` crashes on launch**
Run `xacro urdf/lunabot.urdf.xacro > /tmp/lunabot.urdf && check_urdf /tmp/lunabot.urdf` to find the URDF error.

**Gazebo or ROS processes left over from a previous run**
Run `killros2` (alias in the recommended bashrc), or `pkill -9 -f "gz sim"`, then relaunch.

**`ModuleNotFoundError: open3d` at runtime**
The workspace was built without the venv active. Run `lunabot`, then rebuild.

**`rclpy` import errors**
Check that `which python3` shows the venv (inside `lunabot`) and that `pyvenv.cfg` has `include-system-site-packages = true`.

**Strange `libstdc++` or `GLIBCXX` errors**
Conda is probably active. Run `echo $CONDA_PREFIX`.

**`pip install` is refused**
You're not inside a venv. That is intentional. Run `lunabot` first, and add any new package to `requirements.txt`.

**Map looks wrong after changing something**
RTAB-Map deletes its database on every start, so a relaunch gives you a clean map. If the map still drifts, check odometry first (`/odom`) before touching RTAB-Map parameters.
