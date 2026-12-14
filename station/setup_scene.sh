#!/bin/bash
# Rebuild our scene after every simulation restart (changes simulation state only).
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
H=~/niryo_vision_project
echo "robot_description has fixed gripper: $(rosparam get /robot_description | grep -c '0.0054 0.0008 0.0146')"
echo "soft jaw pads loaded: $(rosparam get /robot_description | grep -c '<minDepth>0.0005</minDepth>')"
python3 - <<'PY'
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
rospy.init_node("setup_scene", anonymous=True)
rospy.wait_for_service("/gazebo/set_model_state", timeout=30)
setm = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
for c, y in (("red", -0.30), ("green", -0.25), ("blue", -0.20)):
    s = ModelState()
    s.model_name, s.reference_frame = "cube_" + c, "world"
    s.pose.position.x, s.pose.position.y, s.pose.position.z = 0.45, y, 0.0115
    s.pose.orientation.w = 1.0
    print("cube_%s to operator bin:" % c, setm(s).success, flush=True)
PY
rosservice call /gazebo/delete_model "model_name: 'workspace_1'" | grep success
# (overhead camera not used any more, wrist camera is used like in the lab) rosrun gazebo_ros spawn_model -file $H/models/fixed_camera/model.sdf -sdf -model fixed_camera 2>&1 | tail -n 1
rosrun gazebo_ros spawn_model -file $H/models/niryo_conveyor/model.sdf -sdf -model niryo_conveyor -x 0.25 -y 0 -z 0 2>&1 | tail -n 1
rosservice call /niryo_robot_tools_commander/reset_tcp | grep status
rostopic echo -n 1 /gazebo/model_states/name | tr -d '\n' | sed 's/- /\n/g' | grep -E "cube|camera|conveyor|workspace"
