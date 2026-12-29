#!/usr/bin/env bash
# Build the patched plugin in the build directory and leave the upstream checkout intact.
set -eo pipefail
course=$(cd "$(dirname "$0")/.." && pwd)
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/noetic/setup.bash
upstream="${ROBOT_WS:-$HOME/projects/robot-exploration}/autonomous_exploration_development_environment/src/velodyne_simulator/velodyne_gazebo_plugins"
work="$course/build/garage_lidar"
mkdir -p "$work/source/src"
cp "$upstream/CMakeLists.txt" "$upstream/package.xml" "$work/source/"
cp -R "$upstream/include" "$work/source/"
patch --quiet -o "$work/source/src/GazeboRosVelodyneLaser.cpp" "$upstream/src/GazeboRosVelodyneLaser.cpp" "$course/patches/velodyne-shutdown.patch"
cmake -UProtobuf_DIR -Uprotobuf_DIR -S "$work/source" -B "$work/cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/cmake" --target gazebo_ros_velodyne_laser --parallel 1
