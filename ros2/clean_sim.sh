#!/usr/bin/env bash
# clean_sim.sh - stop every leftover GestureArm simulation process.
# Run before each launch. Closing Gazebo or killing gzserver does NOT stop
# the ROS nodes from an earlier launch; a stale robot_state_publisher then
# serves an old robot_description to the new simulation.
#
#   bash "$HOME/CV Project/gesture_arm/ros2/clean_sim.sh"

pkill -f "ros2 launch gesture_arm_" 2>/dev/null
pkill -f "gesture_arm_bridge/udp_bridge" 2>/dev/null
pkill -f "gesture_arm_control/hand_to_arm" 2>/dev/null
pkill -f "robot_state_publisher" 2>/dev/null
pkill -f "controller_manager/spawner" 2>/dev/null
pkill -f "spawn_entity.py" 2>/dev/null
pkill -f "demo_motion" 2>/dev/null
killall -9 gzserver gzclient 2>/dev/null
sleep 2
ros2 daemon stop >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1

left=$(ros2 node list 2>/dev/null)
if [ -z "$left" ]; then
  echo "Clean: no ROS nodes running."
else
  echo "Still running (close these terminals, then run this script again):"
  echo "$left"
fi
