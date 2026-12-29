# Installation and Build

## Baseline and external dependencies
Use Ubuntu 20.04 LTS, ROS 1 Noetic, Gazebo Classic 11 and Catkin. The commands below assume a Bash terminal and are run from the indicated directory.

- ADEV noetic: bf0cba71365271ebff09831a05afd78578150300
- TARE Planner melodic-noetic: 44500592b86138257273e0cab264e6a847ccefc7
- RotorS: `cd813b7a8c375d677352aa20ad20047feb661126`
- FAST-LIO and Livox ROS Driver 2 are additional physical-robot dependencies prepared separately on the target robot.
- Verified Python packages: Python 3.8.10, NumPy 1.24.4, SciPy 1.10.1, OpenCV 4.x and `websockets` 8.1 from Ubuntu 20.04 packages.

This submission contains project-owned code. Keep upstream repositories in separate workspaces.

## Workspace layout
Place the submission beside ADEV and TARE. Build RotorS in a separate dependency workspace.

    ~/projects/robot-exploration/
    ├── autonomous_exploration_development_environment/
    ├── tare_planner/
    └── CV_Robot_Autonomous_Exploration/source/
    ~/dependencies/rotors_ws/

Install ROS and build tools. `python3-pil` is used by the optional Garage demo renderer. Configure rosdep once per Ubuntu installation.

~~~bash
sudo apt update
sudo apt install ros-noetic-desktop-full python3-catkin-tools python3-rosdep python3-numpy python3-scipy python3-opencv python3-websockets python3-tk python3-pil xvfb xauth build-essential git
sudo rosdep init
rosdep update
mkdir -p ~/projects/robot-exploration ~/dependencies
cd ~/projects/robot-exploration
git clone --branch noetic https://github.com/HongbiaoZ/autonomous_exploration_development_environment.git
git -C autonomous_exploration_development_environment checkout --detach bf0cba71365271ebff09831a05afd78578150300
git clone --branch melodic-noetic https://github.com/caochao39/tare_planner.git
git -C tare_planner checkout --detach 44500592b86138257273e0cab264e6a847ccefc7
~~~

### RotorS workspace

The project scripts use `~/dependencies/rotors_ws/` as the RotorS Catkin workspace. The tested upstream source and commit are:

```text
https://github.com/ethz-asl/rotors_simulator.git
cd813b7a8c375d677352aa20ad20047feb661126
```

Prepare the source checkout and workspace before building the project:

~~~bash
mkdir -p ~/dependencies/rotors_ws/src
git clone https://github.com/ethz-asl/rotors_simulator.git ~/dependencies/rotors_simulator-src
git -C ~/dependencies/rotors_simulator-src checkout --detach cd813b7a8c375d677352aa20ad20047feb661126
cd ~/dependencies/rotors_ws/src
for package in rotors_comm rotors_control rotors_description rotors_evaluation rotors_gazebo rotors_gazebo_plugins rotors_hil_interface rotors_joy_interface rotors_simulator rqt_rotors; do
  ln -s ~/dependencies/rotors_simulator-src/$package $package
done
~~~

The RotorS build must provide `~/dependencies/rotors_ws/devel/setup.bash` and libraries under `~/dependencies/rotors_ws/devel/lib/`. The scripts load this workspace automatically; keep it at that path unless the script environment is changed.

## Build
Build the workspaces in this order. Start from a fresh shell, load ROS Noetic first, and load each upstream workspace after it has been built:

~~~bash
source /opt/ros/noetic/setup.bash
cd ~/projects/robot-exploration/autonomous_exploration_development_environment
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
cd ~/projects/robot-exploration/tare_planner
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
cd ~/dependencies/rotors_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make --only-pkg-with-deps rotors_gazebo_plugins
source devel/setup.bash
cd ~/projects/robot-exploration/CV_Robot_Autonomous_Exploration
find source -type f -name '*.sh' -exec chmod +x {} +
find source -type f -path '*/scripts/*.py' -exec chmod +x {} +
cd source
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
bash scripts/build_garage_lidar.sh
~~~

The Garage plugin script needs the separate ADEV checkout. RotorS Gazebo libraries must be built in the dependency workspace.

## Tests and simulation
Run offline and ROS unit tests from the project `source/` directory:

~~~bash
cd ~/projects/robot-exploration/CV_Robot_Autonomous_Exploration/source
bash scripts/check_trial.sh unit
bash scripts/team_garage.sh headless
~~~

Set ROBOT_WS before running scripts when ADEV/TARE live outside the default home-directory workspace.

Supported WebSocket version: `websockets 8.1`.

### Simulation entry points

From `CV_Robot_Autonomous_Exploration/source/`:

~~~bash
# Single robot, headless or GUI
bash scripts/sim.sh start explore headless garage
bash scripts/sim.sh start explore gui garage

# Two robots, headless or GUI
bash scripts/team_garage.sh headless
bash scripts/team_garage.sh gui
~~~

Stop a managed single-robot simulation with `bash scripts/sim.sh stop`. Stop the two-robot launch with the terminal interrupt. The acceptance suite below starts and stops its own isolated worlds.

## WebSocket operation

The project control endpoint listens on port 8765. The chassis bridge uses port 8870 in the Garage simulator and port 5480 on the physical Woosh chassis.

```bash
cd /path/to/CV_Robot_Autonomous_Exploration/source
python3 src/websocket_control/scripts/teleop_client.py --url ws://127.0.0.1:8765 --seconds 3
python3 src/websocket_control/scripts/teleop_client.py --url ws://127.0.0.1:8765 --x 4.4 --y 0.0
```

The control service supports status queries, manual takeover and release, timed drive/stop commands and navigation. The client must acquire manual control before sending manual drive commands. The physical chassis URL is supplied to `real_robot.launch`; it is never stored in the tracked sample configuration.

## Reproduction commands

Single Garage navigation and fault acceptance:

```bash
bash scripts/run_garage_acceptance.sh ~/.ros/exploration_evaluation/acceptance dynamic_nav single_nav dual_nav single_fault team_fault
```

Long two-robot cooperative exploration:

```bash
bash scripts/team_garage.sh headless
```

The saved quantitative run is under `results/multi_robot/`. The dynamic-obstacle JSON files and the eight fault-injection records are under `results/dynamic_obstacle/` and `results/fault_injection/`.

## Physical deployment
A physical run additionally requires a prepared onboard ROS Noetic installation, built FAST-LIO, a Livox ROS Driver 2 executable and the Woosh chassis WebSocket service. Prepare an untracked local trial configuration from hardware/scripts/trial.example.json. Enter measured robot dimensions, calibrated sensor extrinsics, chassis address and FAST-LIO workspace. The tracked hardware/scripts/MID360_static.json contains documentation-only reserved addresses.

The Livox ROS Driver 2 workspace must be prepared and built at:

```text
~/caktin_livox_ros_driver2/
```

The field scripts use the executable at `~/caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node`. Build this workspace before running the physical deployment entry point.

The recorded deployment used an already built Driver 2 workspace. Its exact clone command and commit were not captured in the submission records. Keep the prepared ROS 1 Driver 2 build at the path above and verify its runtime entry point with:

~~~bash
test -x ~/caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node
~~~

FAST-LIO is a field-adapted copy whose exact source snapshot is not included in this submission. The local trial workspace supplied in `trial.local.json` must contain:

```text
<fastlio_workspace>/trial01/parameters.json
<fastlio_workspace>/build/devel/lib/fast_lio/fastlio_mapping
```

The first file is loaded as the runtime FAST-LIO parameter source. The second is the executable launched by `trial.py`. The tracked `hardware/fastlio/parameters.json` is a sanitized reference summary only. The field deployment used an adapted copy prepared from the robot's existing FAST-LIO source and built against the prepared Livox Driver 2 environment; its exact source snapshot is not included here.

Build that adapted workspace in Release mode with the validated local toolchain and preserve the `build/devel` output layout. Before deployment, verify both runtime files:

~~~bash
FASTLIO_WS="$HOME/fastlio_ws"
test -f "$FASTLIO_WS/trial01/parameters.json"
test -x "$FASTLIO_WS/build/devel/lib/fast_lio/fastlio_mapping"
~~~

Adjust `FASTLIO_WS` to the actual installation path before running these checks.

The deployment helper transfers selected files to an existing prepared robot. It does not install drivers or external workspaces. Field operation requires an operator beside the physical emergency stop.

### Physical configuration

Run these commands from `CV_Robot_Autonomous_Exploration/source/`:

~~~bash
cp hardware/scripts/trial.example.json hardware/scripts/trial.local.json
~~~

Edit `hardware/scripts/trial.local.json` with site-specific values. Use an example or reserved address in documentation; do not commit the real chassis address.

On the first deployment, replace the documentation-only network values in `hardware/scripts/MID360_static.json` with the field MID-360 address, receiving host address and UDP ports assigned at the site. The driver loads this file through FAST-LIO's `user_config_path`. Keep the real network values only on the robot and out of the submitted package.

| Field | Meaning |
|---|---|
| `chassis_ip` | Current Woosh chassis IPv4 address. |
| `vehicle_length`, `vehicle_width`, `vehicle_height` | Measured outer dimensions of the robot in metres. |
| `sensor_height` | LiDAR reference height above the ground in metres. |
| `sensor_offset_x`, `sensor_offset_y` | Fixed LiDAR position relative to the chassis frame when the head is nominally straight, in metres. |
| `sensor_yaw` | Fixed LiDAR yaw relative to the chassis frame when the head is nominally straight, in radians. |
| `initial_head_yaw` | Head yaw at the first scan, in radians. |
| `head_offset_x`, `head_offset_y` | Horizontal pivot-to-LiDAR offset used for rotating-head compensation, in metres. |
| `camera_offset_z` | Vertical offset of the ADEV camera reference frame, in metres. The value must be numeric; use `0.0` when no separate camera offset is available. |
| `fastlio` | Path to the prepared FAST-LIO workspace containing the two runtime files listed above. |
| `linear_limit`, `angular_limit` | Linear and angular command limits. The template uses `0.05` m/s and `0.5` rad/s. |
| `duration` | Autonomous-mode time limit in seconds. |

### Physical operation

The following commands also run from `CV_Robot_Autonomous_Exploration/source/`:

~~~bash
# Read-only chassis and standstill preflight
bash hardware/scripts/trial.sh preflight 192.0.2.1

# Check local configuration and onboard runtime files
bash hardware/scripts/trial.sh check hardware/scripts/trial.local.json

# Start only after the preflight, field clearance and emergency-stop check
bash hardware/scripts/trial.sh start hardware/scripts/trial.local.json --confirm AUTONOMOUS_TRIAL

# Monitor or stop the background user service
bash hardware/scripts/trial.sh status
bash hardware/scripts/trial.sh log
bash hardware/scripts/trial.sh stop
~~~

The preflight address above is a documentation example. Replace it with the reported chassis address at the site. The start command requires systemd user lingering and the physical emergency stop must remain attended. The service continues after SSH disconnects; the operator still needs the local stop and emergency-stop procedures.

The physical sequence is: prepare the local configuration, run the read-only preflight, run `trial.sh check`, inspect the reported static state, and only then invoke the explicitly confirmed `trial.sh start` command. A field run has not been repeated for this submission-package patch.

### Deployment synchronisation

`scripts/deploy_real_trial.sh` transfers the selected project-owned runtime files to an already prepared onboard checkout. The target must already have the required ROS Noetic, ADEV, TARE, RotorS/Livox and FAST-LIO workspaces. It does not install drivers or copy private trial settings.

From the project `source/` directory, the target argument uses normal SSH `user@host` syntax and the remote checkout must be at `$HOME/projects/robot-exploration/CV_Robot_Autonomous_Exploration/source`:

~~~bash
bash scripts/deploy_real_trial.sh --list
bash scripts/deploy_real_trial.sh robot-user@robot-host
~~~

Review the file list first. The script preserves the remote site-specific `MID360_static.json` when it already exists and creates `hardware/scripts/trial.local.json` from the template only when the local file is absent.
