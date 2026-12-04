#!/bin/bash
# RViz for the sensor horn: lidar points, front and back fisheye images, /tf.
# Uses the same ROS_DOMAIN_ID as start.sh (project.cfg), and the simulation time (/clock).
# Start Isaac Sim with start.sh, press SENSORS ON and Play, then run:  scripts/rviz.sh
source "$(dirname "$(readlink -f "$0")")/config.sh"
ros2_setup
echo "RViz: ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
exec rviz2 -d "$PROJECT_ROOT/rviz/vtol_horn.rviz" --ros-args -p use_sim_time:=true "$@"
