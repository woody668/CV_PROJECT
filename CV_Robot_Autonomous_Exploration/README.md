# CV Robot Autonomous Exploration
**Computer Vision (Fall 2026)** · Final project  
**Team:** Yuzhe Xue (2453619) and Zelin Yan (2451389)

**Project repository:** https://github.com/woody668/CV_PROJECT  
**Base source commit:** `95ebc61fef39553f728efd5bf36bbd565ba98c5b`  
The submitted package also contains the subsequent packaging, documentation and regression-test updates made after this base source snapshot.

A wheeled robot uses a Livox MID-360, FAST-LIO, TARE, ADEV and the Woosh chassis WebSocket interface to explore a real corridor. The project adds a network motion-control service and a shared-map frontier-allocation system for two-robot Garage simulation.

## Course requirements
| Requirement | Implementation |
|---|---|
| WebSocket motion interface | Project-owned server and Woosh chassis client |
| 3D LiDAR local planning and obstacle avoidance | MID-360, FAST-LIO and ADEV local planning |
| Real wheeled-robot deployment | Kuavo upper body on a Woosh wheeled chassis |
| Collaborative exploration, advanced | Two-robot Garage simulation with shared mapping, exclusive frontier assignment and handoff |

## Results
- **Physical corridor:** 120.020 s autonomous mode; 98.258 s translation; 22.438 m chassis-feedback travel; 21.199 m horizontal endpoint displacement; 1,220 paired localization and terrain-cloud records.
- **Two-robot Garage simulation:** 370.004 s; 977.203 m combined travel; 3,491.154 m³ observed voxel union; 18.35% overlap; seven handoffs. The run ended after no reachable frontier remained for five seconds.
- **Dynamic obstacle simulation:** two Garage runs detected a box entering the route, stopped, replanned, detoured and reached the goal.
- **Communication and control simulation:** eight injected fault cases stopped within 0.5 s by Garage odometry.

The records cover one physical corridor deployment and Garage simulation experiments for dynamic obstacles, fault handling and two-robot coordination.

## Quick start
Install dependencies using docs/Installation.md. The package-local Catkin workspace is source/.

~~~bash
cd /path/to/CV_Robot_Autonomous_Exploration/source
catkin_make
source devel/setup.bash
bash scripts/check_trial.sh unit
~~~

Start cooperative Garage exploration after installing external dependencies:

~~~bash
bash scripts/team_garage.sh headless
~~~

Scripts default to an external ADEV/TARE workspace at the standard home-directory location. Set ROBOT_WS when your path differs. RotorS defaults to a separate dependencies workspace.

## Contents
- source/: project-owned Catkin packages, scripts, hardware adapter and patches.
- docs/: English installation and results guides.
- results/: selected simulation and anonymized physical records.
- demos/: corridor and two-robot videos.
- CV_Project_Robot_Autonomous_Exploration_2453619_2451389.pptx: final course presentation.

A physical setup requires prepared FAST-LIO, Livox ROS Driver 2, ROS Noetic and the vendor chassis service. Prepare a local trial configuration with measured robot geometry and site networking. The included sample LiDAR addresses use the documentation-only reserved range and cannot connect to hardware.

ADEV, TARE, RotorS, FAST-LIO and Livox drivers are separate upstream dependencies. Their versions and setup instructions are in docs/Installation.md. No upstream project source is copied into this package.

The field supervisor requires a fresh chassis session, autonomous handshake and valid planner paths before motion resumes.
