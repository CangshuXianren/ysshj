#!/bin/bash

export ROS_MASTER_URI=http://localhost:11312
roscore --port 11312 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1

export ROS_MASTER_URI=http://localhost:11313
roscore --port 11313 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1

export ROS_MASTER_URI=http://localhost:11314
roscore --port 11314 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11315
roscore --port 11315 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11316
roscore --port 11316 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11317
roscore --port 11317 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11318
roscore --port 11318 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11319
roscore --port 11319 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11320
roscore --port 11320 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11321
roscore --port 11321 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11322
roscore --port 11322 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11323
roscore --port 11323 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11324
roscore --port 11324 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1


export ROS_MASTER_URI=http://localhost:11325
roscore --port 11325 >/dev/null &
rosrun fkie_master_discovery master_discovery &
sleep 1

