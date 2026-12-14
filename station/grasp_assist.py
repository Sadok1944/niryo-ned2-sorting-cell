# SIMULATION ONLY. Gazebo cannot hold the light cubes reliably (zero torsional friction in the cube model),
# so while the gripper is closed on a cube this node makes the cube follow the jaw (like gazebo_grasp_plugin).
# Never run this with the real robot.
print("START grasp_assist", flush=True)
import math, time
import numpy as np, rospy
from tf import transformations as T
from gazebo_msgs.msg import LinkStates, ModelState
from sensor_msgs.msg import JointState
rospy.init_node("grasp_assist", anonymous=True)
st = {"ls": None, "g": None}
rospy.Subscriber("/gazebo/link_states", LinkStates, lambda m: st.__setitem__("ls", m), queue_size=1)
def on_js(m):
    try:
        st["g"] = (m.position[m.name.index("joint_base_to_mors_1")], m.position[m.name.index("joint_base_to_mors_2")])
    except ValueError:
        pass
rospy.Subscriber("/joint_states", JointState, on_js, queue_size=1)
pub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=10)
def mat(p):
    q = p.orientation
    M = T.quaternion_matrix([q.x, q.y, q.z, q.w])
    M[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return M
held, closed_since, rate, warned = None, None, rospy.Rate(200), False
while not rospy.is_shutdown():
    try:
        rate.sleep()
    except rospy.ROSInterruptException:
        break
    m, g = st["ls"], st["g"]
    if m is None or g is None:
        continue
    try:
        a, b = m.name.index("niryo_robot::mors_1"), m.name.index("niryo_robot::mors_2")
    except ValueError:
        continue
    Ma, pa, pb = mat(m.pose[a]), m.pose[a].position, m.pose[b].position
    mid = ((pa.x + pb.x) / 2, (pa.y + pb.y) / 2, (pa.z + pb.z) / 2)
    Ma[:3, 3] = mid  # anchor at the jaw midpoint: it does not move when the jaws open/close symmetrically
    on_obj = all(-0.003 < v < 0.0015 for v in g)
    now = rospy.get_time()
    if held is None:
        closed_since = (closed_since or now) if on_obj else None
        if closed_since is not None and now - closed_since > 0.15:
            for i, n in enumerate(m.name):
                if n.startswith("cube_"):
                    p = m.pose[i].position
                    if math.dist((p.x, p.y, p.z), mid) < 0.015:
                        held = (n.split("::")[0], np.linalg.inv(Ma).dot(mat(m.pose[i])))
                        print("ATTACH %s at %.2f (gripper %.4f %.4f)" % (held[0], now, g[0], g[1]), flush=True)
                        break
    else:
        if any(v > 0.0015 for v in g):
            print("DETACH %s at %.2f (gripper %.4f %.4f)" % (held[0], now, g[0], g[1]), flush=True)
            held, closed_since, warned = None, None, False
            continue
        if any(v < -0.006 for v in g) and not warned:
            print("SLIP-WARN %s at %.2f (gripper %.4f %.4f), still holding" % (held[0], now, g[0], g[1]), flush=True)
            warned = True
        W = Ma.dot(held[1])
        s = ModelState()
        s.model_name, s.reference_frame = held[0], "world"
        s.pose.position.x, s.pose.position.y, s.pose.position.z = W[:3, 3]
        q = T.quaternion_from_matrix(W)
        s.pose.orientation.x, s.pose.orientation.y, s.pose.orientation.z, s.pose.orientation.w = q
        pub.publish(s)
