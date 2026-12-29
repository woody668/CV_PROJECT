# Experimental Results

## Physical corridor
The main sample was collected on 2026-12-25 at 22:00:35. Autonomous mode lasted 120.020 s. Translation lasted 98.258 s. Integrating chassis-feedback linear speed gives 22.438 m of traveled distance. The horizontal Euclidean distance between the first and last localization positions is 21.199 m. The distance measures answer different questions. The downsampled 4 cm cloud contains 569,355 XYZ points, and the synchronized localization/terrain scan record contains 1,220 pairs.

The plotted crop contains 222,703 points. This run demonstrates deployment and sustained autonomous movement in the recorded corridor.

## Cooperative Garage
Two simulated robots explored for 370.004 s. Combined travel was 977.203 m. The union of observed voxel cells was 3,491.154 m³, with 18.35% shared observation. Of 739 assignment decisions, 709 gave both robots distinct tasks. The run ended after the six remaining candidate frontiers had no reachable route for five seconds.

## Dynamic obstacle and control faults
Two Garage obstacle runs stopped, detoured and reached the goal after a box entered the route. In the first run, the first zero-speed odometry sample occurred 1.137 s after blockage began. Eight communication/control fault cases stopped under 0.5 s in simulation.

Together, these experiments evaluate local planning, replanning, control stopping and cooperative task allocation across the recorded physical and simulated scenarios.
