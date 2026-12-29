# Simulation and Regression

## Cooperative Garage
From `CV_Robot_Autonomous_Exploration/source/`, after building ADEV, TARE, RotorS and this package, run the cooperative team script. It launches two robots with independent namespaces, a shared occupancy grid, frontier task allocation, passage reservations and task handoffs.

The archived run lasted 370.004 simulation seconds and integrated 977.203 m of combined travel. Observed voxel union was 3,491.154 m³; overlap was 18.35%. The coordinator recorded 739 decisions, including 709 assignments of different tasks to both robots and seven handoffs. The run ended when the saved single-layer Garage map had no reachable task for five seconds.

## Dynamic obstacle
Two single-robot Garage runs moved a 0.55 m x 0.55 m x 1.30 m box into a planned route, held it there, then moved it aside. Both runs detected it, reached zero odometry speed, detoured and reached the goal. Clearance is estimated from Gazebo model state and odometry. The experiment tests appearance and removal, not a pedestrian continuously crossing the route.

## WebSocket faults
Eight injected communication/control faults stopped under the 0.5 s threshold in Garage odometry. The dual-robot test also exercises task handoff following a chassis disconnect. These timings are simulation results.

## Reproduce acceptance cases
Run from `CV_Robot_Autonomous_Exploration/source/` and use a fresh output directory:

~~~bash
bash scripts/build_garage_lidar.sh
bash scripts/run_garage_acceptance.sh ~/.ros/exploration_evaluation/submission dynamic_nav single_nav dual_nav single_fault team_fault
~~~

Saved output and plots are in results/. See Installation.md for external workspace requirements.

The wall-injection regression inserts the wall at 30 s, requires the vehicle to be moving at injection, and checks that the first stationary feedback observed during the timed run arrives within 0.5 s. The test budget must be at least 30.5 s so the injected wall and braking response are observed before final shutdown; the final shutdown command is excluded from this measurement. The archived run recorded a 0.059 s stop response and remains unchanged.
