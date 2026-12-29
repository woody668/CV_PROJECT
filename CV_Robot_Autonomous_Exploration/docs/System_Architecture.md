# System Architecture

## Shared motion interface
A project-owned WebSocket server exposes navigation and teleoperation requests. A state machine arbitrates standby, manual, autonomous and navigation modes. The simulated client targets a virtual chassis. The physical client sends Woosh chassis protocol requests and reads pose and velocity feedback.

`teleop.launch` remaps the controller's relative `joy` topic to its `joy_output` argument. The physical launch sets this to `/robot_control/joy`; local joystick input is subscribed only when `local_inputs` is enabled. WebSocket commands use the ROS control service and do not depend on the joystick topic.

## Single-robot exploration
    Livox MID-360 point cloud and IMU
                    ↓
             FAST-LIO pose and cloud
                    ↓
             TARE target selection
                    ↓
             ADEV local planning
                    ↓
     project control and WebSocket client
                    ↓
                 Woosh chassis

For the moving head, the field adapter aligns chassis feedback with scan timestamps, estimates body heading and keeps LiDAR pose separate from the fixed sensor transform expected by the upstream planner. The recorder saves paired pose, point-cloud and feedback data onboard.

## Two-robot simulation
Each robot retains separate planner and chassis namespaces. The coordination node reads shared map observations and both robot poses. It tracks frontier identities, assigns distinct reachable tasks, penalizes duplicate viewpoints, supports task handoff and reserves narrow passages. Simulation collectors observe maps and team state without steering robots.

## Project-owned modules
- source/src/websocket_control/: server, Woosh protocol, simulator and clients.
- source/src/robot_control/: mode arbitration and path following.
- source/src/multi_robot/: coordination, launch files and tests.
- source/src/exploration_evaluation/: simulation collectors.
- source/hardware/: field adapter, sensor alignment and offline verification.
- source/scripts/: build, simulation and deployment helpers.
- source/patches/: patches for separate upstream trees.
