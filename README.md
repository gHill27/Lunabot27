# Lunabotics Sim 2027

This repository contains the simulation environment for our robot for the 2027 NASA lunabotics challenge. The simulation is built for **ROS 2 Jazzy** and **Gazebo Harmonic**.
## Setup (Ubuntu 24.04, ROS 2 Jazzy)

### 1. Install ROS 2 Jazzy
Follow the official guide, then:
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
ROS packages (nav2, rtabmap, ros_gz, etc.) come from here, not from pip.

### 4. Create the Python venv
Use the system Python explicitly (not conda) and keep `--system-site-packages` so the venv can see ROS's Python packages:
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
- The venv is **not** activated automatically. Run `lunabot` in each terminal where you work on this project.
- If you use conda, disable auto-activation so it doesn't shadow the system Python: `conda config --set auto_activate_base false` (use `auto_activate` if that key is rejected).
- Pick a different `ROS_DOMAIN_ID` from your teammates if you share a network, or you'll see each other's topics.

### 6. Build
Always build with the venv active, so node scripts use the venv's Python:
```bash
lunabot
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 7. Verify
```bash
lunabot
python -c "import rclpy, open3d; print('ok')"
ros2 launch <package_name> <launch_file>.py
```

### Troubleshooting
- **`ModuleNotFoundError: open3d` at runtime:** the workspace was built without the venv active. Run `lunabot`, then rebuild.
- **`rclpy` import errors:** check that `which python3` shows the venv (inside `lunabot`) and that `pyvenv.cfg` has `include-system-site-packages = true`.
- **Strange `libstdc++` or `GLIBCXX` errors:** conda is probably active. Run `echo $CONDA_PREFIX`.
- **`pip install` is refused:** you're not inside a venv, which is intentional. Run `lunabot` first, and add any new package to `requirements.txt`.



## Building the Workspace
Clone this repository into your ROS 2 workspace (e.g., `~/ros_ws/src`), then build the package using `colcon`:

```bash
cd ~/ros_ws
colcon build --symlink-install --packages-select lunabotics_sim
source install/setup.bash
```

## Running the Simulation
Launch the full arena with the robot spawned in it:

```bash
ros2 launch lunabotics_sim lunabotics_arena.launch.py
```

This brings up the Artemis arena in Gazebo, spawns the robot, starts `robot_state_publisher`, and starts the ROS↔Gazebo bridge (`/cmd_vel`, `/odom`).

## Teleoperating the Robot
Once the simulation is running, drive the robot around with the keyboard using ROS 2's built-in teleop package:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

If it's not installed:
```bash
sudo apt install ros-jazzy-teleop-twist-keyboard
```

Controls (shown on-screen when the node starts):
```
   u    i    o
   j    k    l
   m    ,    .
```
* `i` / `,` — forward / backward
* `j` / `l` — turn left / right
* `u` / `o` / `m` / `.` — diagonal movement
* `k` — stop
* `q` / `z` — increase / decrease overall speed
* `w` / `x` — increase / decrease linear speed only
* `e` / `c` — increase / decrease angular speed only

This publishes `geometry_msgs/msg/Twist` messages on `/cmd_vel`, which the bridge relays into Gazebo to drive the robot's differential drive plugin. Confirm messages are getting through with:

```bash
ros2 topic echo /cmd_vel
```

## Then in a seperate sourced terminal, run

```bash
ros2 run rqt_image_view rqt_image_view
```
once the gui loads, change the topic in the top left to /fiducial_tracker/debug_image topic
you should then see the aruco tag being recognized without moving the robot.
