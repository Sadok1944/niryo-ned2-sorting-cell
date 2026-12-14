print("START conveyor_sim", flush=True)
import rospy
from std_msgs.msg import Bool, Int16MultiArray
from gazebo_msgs.msg import ModelStates, ModelState
rospy.init_node("conveyor_sim", anonymous=True)
VMAX = rospy.get_param("~vmax", 0.070)
IR_Y = rospy.get_param("~ir_y", -0.05)
ACTIVE_LOW = rospy.get_param("~active_low", True)
X0, X1, Y_IN, Y_STOP, Z_TOP, IR_W, RESYNC = 0.1525, 0.3475, 0.340, -0.318, 0.060, 0.012, 0.010
cmd = {"on": 0, "speed": 0, "dir": 1}
def on_cmd(m):
    d = list(m.data) + [0, 0, 1]
    cmd["on"], cmd["speed"], cmd["dir"] = int(d[0]), max(0, min(100, int(d[1]))), (1 if int(d[2]) >= 0 else -1)
st, track = {}, {}
rospy.Subscriber("/sim_conveyor/control", Int16MultiArray, on_cmd, queue_size=1)
rospy.Subscriber("/gazebo/model_states", ModelStates, lambda m: st.__setitem__("m", m), queue_size=1)
pub = rospy.Publisher("/sim_conveyor/ir_pin", Bool, queue_size=1, latch=True)
setpub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=20)
rate, last = rospy.Rate(20), rospy.get_time()
while not rospy.is_shutdown():
    try:
        rate.sleep()
    except rospy.ROSInterruptException:
        break
    now = rospy.get_time()
    dt, last = now - last, now
    m = st.get("m")
    if m is None or dt <= 0:
        continue
    dt = min(dt, 0.2)
    v = VMAX * cmd["speed"] / 100.0 if cmd["on"] else 0.0
    seen, det = set(), False
    for n, p in zip(m.name, m.pose):
        if not n.startswith("cube"):
            continue
        x, y, z = p.position.x, p.position.y, p.position.z
        if not (X0 <= x <= X1 and Y_STOP - 0.02 <= y <= Y_IN + 0.01 and Z_TOP + 0.005 <= z <= Z_TOP + 0.02):
            continue
        seen.add(n)
        t = track.get(n)
        if t is None or v == 0.0 or abs(t[0] - x) > RESYNC or abs(t[1] - y) > RESYNC:
            t = [x, y, z, p.orientation]
            track[n] = t
        if v > 0:
            t[1] = max(Y_STOP, min(Y_IN, t[1] - cmd["dir"] * v * dt))
            s = ModelState()
            s.model_name, s.reference_frame = n, "world"
            s.pose.position.x, s.pose.position.y, s.pose.position.z = t[0], t[1], t[2]
            s.pose.orientation = t[3]
            setpub.publish(s)
        if abs(t[1] - IR_Y) < IR_W:
            det = True
    for n in list(track):
        if n not in seen:
            track.pop(n)
    pub.publish(Bool((not det) if ACTIVE_LOW else det))
