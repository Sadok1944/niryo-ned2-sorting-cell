import math, os, subprocess, sys, time
print("START stack_test", flush=True)
import rospy
from rosgraph_msgs.msg import Clock
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
H = os.path.expanduser("~/niryo_vision_project")
sys.path.insert(0, H + "/station")
import conveyor_api
CELL, LEVEL_Z = (0.0, 0.25), [0.010, 0.030, 0.050]
STORE = {"red": (0.45, -0.30), "green": (0.45, -0.25), "blue": (0.45, -0.20)}
helpers = [subprocess.Popen(["python3", H + "/station/conveyor_sim.py"], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT),
           subprocess.Popen(["python3", H + "/station/grasp_assist.py"], stdout=open(os.path.expanduser("~/niryo_diag/stack_assist.txt"), "w"), stderr=subprocess.STDOUT)]
def run(args):
    return subprocess.run(["python3", H + "/station/belt_pick_real.py"] + args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=900).stdout
try:
    rospy.init_node("stack_test", anonymous=True)
    rospy.wait_for_message("/clock", Clock, timeout=30)
    setm = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    def put(c, x, y, z):
        s = ModelState()
        s.model_name, s.reference_frame = "cube_" + c, "world"
        s.pose.position.x, s.pose.position.y, s.pose.position.z = x, y, z
        s.pose.orientation.w = 1.0
        return setm(s).success
    for c, (x, y) in STORE.items():
        put(c, x, y, 0.0115)
    time.sleep(2)
    conv = conveyor_api.SimConveyor()
    cid = conv.set_conveyor()
    for k, c in enumerate(("red", "green", "blue")):
        out = run(["go", "observe"])
        print("--- level %d: %s | observe %s" % (k + 1, c, "OK" if "STATE: IDLE" in out else "FAILED"), flush=True)
        put(c, 0.25, 0.30, 0.0715)
        time.sleep(2)
        t0 = time.time()
        conv.control_conveyor(cid, True, 50, conveyor_api.FORWARD)
        while conv.read_ir_high() is not False and time.time() - t0 < 90:
            time.sleep(0.05)
        conv.control_conveyor(cid, True, 0, conveyor_api.FORWARD)
        time.sleep(1.5)
        out = run(["go", "place=%.4f,%.4f,%.3f" % (CELL[0], CELL[1], LEVEL_Z[k]), "carrygrid=0.13"])
        for line in out.splitlines():
            if line.startswith(("STATE: PLANNING", "STATE: COMPLETED", "STATE: ERROR", "  pick yaw", "  [SIM] final", "  [SIM] cube minus TCP before")):
                print("   " + line.strip()[:150], flush=True)
        if "STATE: COMPLETED" not in out:
            print("STOPPING stack test", flush=True)
            break
    conv.unset_conveyor(cid)
    time.sleep(3)
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
    print("=== stack check (cell %s)" % (CELL,), flush=True)
    for c in ("red", "green", "blue"):
        p = ms.pose[ms.name.index("cube_" + c)]
        q = p.orientation
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        print("  %-5s (%.4f, %.4f, z %.4f)  offset from cell mm (%.1f, %.1f)  tilt %.1f deg" % (c, p.position.x, p.position.y, p.position.z, (p.position.x - CELL[0]) * 1000, (p.position.y - CELL[1]) * 1000, tilt), flush=True)
finally:
    for h in helpers:
        h.terminate()
    print("STACK TEST DONE", flush=True)
