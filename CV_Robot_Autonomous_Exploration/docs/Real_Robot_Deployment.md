# Real-Robot Deployment

## Hardware and software chain

The field platform used a NUC12WSKi7 upper computer, Livox MID-360, FAST-LIO, a Kuavo upper body and a Woosh wheeled chassis. FAST-LIO registered sensor data and estimated pose. TARE selected exploration targets. ADEV planned local motion. The project-owned adapter sent chassis commands through the Woosh WebSocket service.

The robot ran in an indoor corridor on 2026-12-25. The archived main trial entered autonomous mode for 120.020 seconds, moved for 98.258 seconds and integrated 22.438 m of chassis-feedback distance. The first-to-last horizontal pose displacement was 21.199 m. It recorded 1,220 time-aligned localization and terrain-cloud pairs.

## Field evidence and scope

`results/real_robot/` contains the selected downsampled point cloud, pose and message timeline, feedback history, per-run summaries, and the recorded collision fixture used by offline regression. The selected files support corridor trajectory and point-cloud reconstruction.

The selected corridor run demonstrates deployment and sustained autonomous movement in the recorded corridor. The saved Garage experiments provide quantitative evaluation of dynamic obstacle response, fault stopping and two-robot coordination.

## Field configuration

Start from `source/hardware/scripts/trial.example.json`; create an untracked local configuration and supply site measurements for the robot and sensor. Set the chassis address and local FAST-LIO workspace. `source/hardware/scripts/MID360_static.json` contains reserved documentation-only network addresses.

The `trial.sh` entry supports read-only preflight, configuration check, confirmed autonomous start, status, logs and stop. A trained operator must remain by the physical emergency stop. Keep private addresses, credentials and machine paths out of submitted files.

After a chassis-session loss, the supervisor keeps the robot stopped until a new session, autonomous handshake and fresh planner paths are available.
