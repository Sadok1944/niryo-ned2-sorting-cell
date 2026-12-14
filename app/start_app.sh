#!/bin/bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws_niryo/install/setup.bash
exec python3 ~/niryo_vision_project/app/sorting_gui.py >> ~/niryo_diag/app_gui_log.txt 2>&1
