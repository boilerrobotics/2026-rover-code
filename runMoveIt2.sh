#!/bin/bash

cd ./ws_moveit
colcon build --mixin debug --parallel-workers 1
source install/setup.bash

ros2 launch brc_moveit_config demo.launch.py
