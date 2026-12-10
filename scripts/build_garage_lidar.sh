#!/usr/bin/env bash
# 仅在课程工作区的 build 目录编译退出顺序修复，保留上游检出。
set -eo pipefail
course=$(cd "$(dirname "$0")/.." && pwd)
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/noetic/setup.bash
upstream="$(dirname "$course")/autonomous_exploration_development_environment/src/velodyne_simulator/velodyne_gazebo_plugins"
work="$course/build/garage_lidar"
mkdir -p "$work/source/src"
cp "$upstream/CMakeLists.txt" "$upstream/package.xml" "$work/source/"
cp -R "$upstream/include" "$work/source/"
patch --quiet -o "$work/source/src/GazeboRosVelodyneLaser.cpp" "$upstream/src/GazeboRosVelodyneLaser.cpp" "$course/scripts/patches/velodyne-shutdown.patch"
cmake -UProtobuf_DIR -Uprotobuf_DIR -S "$work/source" -B "$work/cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/cmake" --target gazebo_ros_velodyne_laser --parallel 1
