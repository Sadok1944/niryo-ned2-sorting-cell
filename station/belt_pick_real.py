import math, os, sys, time
print("START belt_pick_real", flush=True)
import cv2, numpy as np, rospy, rosservice, tf
from tf import transformations as T
from sensor_msgs.msg import Image
from rosgraph_msgs.msg import Clock
from gazebo_msgs.msg import ModelStates, LinkStates
from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper
from niryo_robot_utils.dataclasses.Pose import Pose
from niryo_robot_utils.dataclasses.JointsPosition import JointsPosition
sys.path.insert(0, os.path.expanduser("~/niryo_vision_project/vision"))
import detector
# ---- values meant for the real Ned2: default TCP, Niryo pose convention (roll 0, pitch 1.57, yaw) ----
OBS = (0.188, -0.030, 0.147, 0.0, 1.57, 0.0)
PICK_Z, CARRY_BELT, CARRY_GRID, PLACE_Z, SPEED = 0.0655, 0.130, 0.070, 0.010, 30
TARGETS = {"red": (0.0315, 0.2185), "green": (0.0, 0.25), "blue": (-0.0315, 0.2815)}
ROI = (0.16, 0.34, -0.33, 0.33)
F, CX, CY, ZTOP, CUBE = 462.76, 320.5, 240.5, 0.080, 0.02
LIM = [(-3.0, 3.0), (-1.833, 0.610), (-1.340, 1.492), (-2.090, 2.090), (-1.920, 1.923), (-2.530, 2.530)]
SIM = True  # simulation-only checks read Gazebo ground truth; set False on the real robot
GO = "go" in sys.argv[1:]
TSPEED = next((int(a.split("=")[1]) for a in sys.argv[1:] if a.startswith("tspeed=")), SPEED)
ARGS = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
if "speed" in ARGS:
    SPEED = int(ARGS["speed"])
    TSPEED = int(ARGS.get("tspeed", SPEED))
if "carrygrid" in ARGS:
    CARRY_GRID = float(ARGS["carrygrid"])
ONLY = ARGS["only"].split(",") if "only" in ARGS else None
PLACE = [float(v) for v in ARGS["place"].split(",")] if "place" in ARGS else None
DRY = [float(v) for v in ARGS["dry"].split(",")] if "dry" in ARGS else None  # dry run: fixed pick pose, no camera, no cube
if DRY:
    SIM = False
if "real" in sys.argv[1:]:
    SIM = False  # real robot: no Gazebo checks
CAMSRC = ARGS.get("cam", "raw")
CAMTOPIC = ARGS.get("camtopic", "/gazebo_camera/image_raw" if CAMSRC == "raw" else "/gazebo_camera/image_raw/compressed")
INFOTOPIC = ARGS.get("infotopic", "")
CAMPOSE = ARGS.get("campose", "tf")
T_WRIST_CAM = T.euler_matrix(0.0, 0.0, -math.pi / 2 + math.radians(10), "sxyz")  # camera mount from the Niryo camera xacro
T_WRIST_CAM[:3, 3] = [0.0385, 0.0, 0.0]
robot = NiryoRosWrapper.init_with_node()
TRK, TRK_ON, JS = [], {"c": None, "t": 0.0}, {"g": (float("nan"), float("nan"))}
def _trk(m):
    c = TRK_ON["c"]
    if c is None or time.time() - TRK_ON["t"] < 0.1:
        return
    try:
        i = next(k for k, nm in enumerate(m.name) if nm.startswith((MODEL["name"] or "cube_" + c) + "::"))
        a, b = m.name.index("niryo_robot::mors_1"), m.name.index("niryo_robot::mors_2")
    except (StopIteration, ValueError):
        return
    TRK_ON["t"] = time.time()
    p, pa, pb = m.pose[i].position, m.pose[a].position, m.pose[b].position
    mid = ((pa.x + pb.x) / 2, (pa.y + pb.y) / 2, (pa.z + pb.z) / 2)
    q = m.pose[i].orientation
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
    TRK.append((time.time(), p.z, math.dist((p.x, p.y, p.z), mid)) + mid + (tilt,) + JS["g"])
if SIM:
    rospy.Subscriber("/gazebo/link_states", LinkStates, _trk, queue_size=1)
    from sensor_msgs.msg import JointState
    def _js(m):
        try:
            JS["g"] = (m.position[m.name.index("joint_base_to_mors_1")], m.position[m.name.index("joint_base_to_mors_2")])
        except ValueError:
            pass
    rospy.Subscriber("/joint_states", JointState, _js, queue_size=1)
lis = tf.TransformListener()
class Abort(Exception):
    pass
def L(x):
    return list(x.to_list()) if hasattr(x, "to_list") else list(x)
def rd(v):
    return [round(float(a), 4) for a in v]
def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
def settle(xyz, tag, tol=0.012):
    t0, last, d = time.time(), None, 9.0
    while time.time() - t0 < 40:
        d = math.dist(L(robot.get_pose_as_list())[:3], xyz)
        if d < 0.006 and last is not None and abs(d - last) < 0.0005:
            break
        last = d
        time.sleep(0.4)
    print("  %-9s reached, distance mm %.1f, %.0f s" % (tag, d * 1000, time.time() - t0), flush=True)
    if d > tol:
        raise Abort(tag + " not reached")
def move_pose(p, tag):
    try:
        robot.move(Pose(*p), 5)
    except Exception as e:
        print("  move exception (%s): %s" % (tag, str(e).replace("\n", " ")[:70]), flush=True)
    time.sleep(0.3)
    settle(p[:3], tag)
def move_joints(j, p, tag):
    try:
        robot.move(JointsPosition(*j))
    except Exception as e:
        print("  move exception (%s): %s" % (tag, str(e).replace("\n", " ")[:70]), flush=True)
    time.sleep(0.3)
    settle(p[:3], tag)
def margin(j):
    return min(min(a - lo, hi - a) for a, (lo, hi) in zip(j, LIM))
def ik(p):
    try:
        return L(robot.inverse_kinematics(Pose(*p)))[:6]
    except Exception:
        return None
def best_pair(x, y, zhi, zlo, yaws):
    best = None
    for yw in yaws:
        for _ in range(4):
            a, b = ik((x, y, zhi, 0.0, 1.57, yw)), ik((x, y, zlo, 0.0, 1.57, yw))
            if a is None or b is None or max(abs(u - v) for u, v in zip(a, b)) > 0.6:
                continue
            m = min(margin(a), margin(b))
            if best is None or m > best[0]:
                best = (m, yw, a)
    return best
def frame():
    if rospy.get_param("/use_sim_time", False):
        rospy.wait_for_message("/clock", Clock, timeout=30)
    t0, latest = rospy.get_time(), {}
    def cb(m):
        latest["m"], latest["t"] = m, rospy.get_time()
    if CAMSRC == "compressed":
        from sensor_msgs.msg import CompressedImage
        sub = rospy.Subscriber(CAMTOPIC, CompressedImage, cb, queue_size=1, buff_size=2 ** 24)
    else:
        sub = rospy.Subscriber(CAMTOPIC, Image, cb, queue_size=1, buff_size=2 ** 24)
    def fresh():
        m = latest.get("m")
        if m is None:
            return False
        st = m.header.stamp.to_sec()
        return st > t0 if st > 0 else latest["t"] > t0 + 0.3
    end = time.time() + 30
    while time.time() < end and not fresh():
        time.sleep(0.05)
    sub.unregister()
    if not fresh():
        raise Abort("no fresh camera image on " + CAMTOPIC)
    m = latest["m"]
    if CAMSRC == "compressed":
        return cv2.imdecode(np.frombuffer(m.data, dtype=np.uint8), cv2.IMREAD_COLOR)
    raw = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
    return cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
def cam_pose():
    if CAMPOSE == "wrist":
        lis.waitForTransform("base_link", "wrist_link", rospy.Time(0), rospy.Duration(5))
        tw, qw = lis.lookupTransform("base_link", "wrist_link", rospy.Time(0))
        M = T.quaternion_matrix(qw)
        M[:3, 3] = tw
        M = M.dot(T_WRIST_CAM)
        return M[:3, 3], M[:3, :3]
    lis.waitForTransform("base_link", "camera_link", rospy.Time(0), rospy.Duration(5))
    t, q = lis.lookupTransform("base_link", "camera_link", rospy.Time(0))
    return np.array(t), T.quaternion_matrix(q)[:3, :3]
def cam_model():
    if INFOTOPIC:
        from sensor_msgs.msg import CameraInfo
        ci = rospy.wait_for_message(INFOTOPIC, CameraInfo, timeout=10)
        return np.array(ci.K, dtype=np.float64).reshape(3, 3), np.array(ci.D, dtype=np.float64)
    return np.array([[F, 0, CX], [0, F, CY], [0, 0, 1.0]]), np.zeros(5)
def detect():
    bgr = frame()
    cv2.imwrite(os.path.expanduser("~/niryo_vision_project/data/frames/wrist_pick.png"), bgr)
    t, R = cam_pose()
    K, Dd = cam_model()
    def to_plane(u, v):
        if Dd.size and np.any(Dd):
            xn, yn = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, Dd)[0, 0]
        else:
            xn, yn = (u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1]
        d = R.dot(np.array([1.0, -xn, -yn]))
        return None if d[2] > -1e-6 else t + (ZTOP - t[2]) / d[2] * d
    exp, out = (CUBE * K[0, 0] / (t[2] - ZTOP)) ** 2, []
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    for color in TARGETS:
        nlab, lab, stats, cent = cv2.connectedComponentsWithStats(detector.color_mask(hsv, color), connectivity=8)
        for i in range(1, nlab):
            area = int(stats[i, cv2.CC_STAT_AREA])
            p = to_plane(*cent[i])
            if not 0.5 * exp <= area <= 2.0 * exp or p is None or not (ROI[0] <= p[0] <= ROI[1] and ROI[2] <= p[1] <= ROI[3]):
                continue
            pts = np.column_stack(np.where(lab == i))[:, ::-1].astype(np.float32)
            w = [to_plane(bx, by) for bx, by in cv2.boxPoints(cv2.minAreaRect(pts))]
            if any(v is None for v in w):
                continue
            e = w[1] - w[0]
            out.append((color, float(p[0]), float(p[1]), (math.atan2(e[1], e[0]) + math.pi / 4) % (math.pi / 2) - math.pi / 4, area))
    return out
MODEL = {"name": None}
def gz(color):
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
    if MODEL["name"] is None or MODEL["name"] not in ms.name:
        MODEL["name"] = "cube_" + color
    return ms.pose[ms.name.index(MODEL["name"])]
def bind_model(x, y):
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
    c = [(math.hypot(p.position.x - x, p.position.y - y), n) for n, p in zip(ms.name, ms.pose) if n.startswith("cube")]
    if c:
        MODEL["name"] = min(c)[1]
        print("  [SIM] model:", MODEL["name"], flush=True)
try:
    n = "/niryo_robot_tools_commander/reset_tcp"
    rospy.wait_for_service(n, timeout=5)
    print("reset_tcp:", rospy.ServiceProxy(n, rosservice.get_service_class_by_name(n))().status, flush=True)
    robot.set_arm_max_velocity(SPEED)
    bo = max(((margin(j), j) for j in (ik(OBS) for _ in range(5)) if j is not None), default=None)
    if bo is None or bo[0] < 0.15:
        raise Abort("no safe IK for observation pose")
    if not GO:
        print("DRY RUN: observation IK margin %.2f, no motion" % bo[0], flush=True)
        raise SystemExit
    print("STATE: MOVE_TO_OBSERVATION", flush=True)
    move_joints(bo[1], OBS, "observe")
    if "observe" in sys.argv[1:]:
        for f in detect():
            print("  seen %-5s at (%.4f, %.4f) yaw %.1f deg area %d" % (f[0], f[1], f[2], math.degrees(f[3]), f[4]), flush=True)
        print("STATE: IDLE at observation pose", flush=True)
        raise SystemExit
    print("STATE: PERCEPTION", flush=True)
    found = [("red", DRY[0], DRY[1], DRY[2], 0)] if DRY else detect()
    for f in found:
        print("  seen %-5s at (%.4f, %.4f) yaw %.1f deg area %d" % (f[0], f[1], f[2], math.degrees(f[3]), f[4]), flush=True)
    if not found:
        raise Abort("no piece seen on the belt")
    color, x, y, yaw, _ = min(found, key=lambda f: f[2])
    if ONLY is not None and color not in ONLY:
        print("STATE: SKIP %s (not requested)" % color, flush=True)
        raise SystemExit
    if SIM:
        bind_model(x, y)
    print("STATE: PLANNING", color, flush=True)
    if SIM:
        _g = gz(color).position
        print("  [SIM] vision minus gazebo mm (%.1f, %.1f)" % ((x - _g.x) * 1000, (y - _g.y) * 1000), flush=True)
    tx, ty = TARGETS[color]
    PZ = PLACE_Z
    if PLACE is not None:
        tx, ty, PZ = PLACE
    pk = best_pair(x, y, CARRY_BELT, PICK_Z, [wrap(yaw + k * math.pi / 2) for k in (0, 1, -1, 2)])
    pl, cands = None, []
    for yw in [wrap(k * math.pi / 2) for k in (0, 1, -1, 2)]:
        r = best_pair(tx, ty, CARRY_GRID, PZ, [yw])
        if r is not None:
            cost = sum(abs(u - v) for u, v in zip(r[2], pk[2])) if pk else 0.0
            cands.append((cost, r))
            print("  place candidate yaw %6.3f margin %.2f joint travel %.2f rad" % (yw, r[0], cost), flush=True)
    good = [c for c in cands if c[1][0] >= 0.3] or cands
    if good:
        pl = min(good, key=lambda c: c[0])[1]
    if pk is not None and pl is not None:
        print("  wrist rotation pick -> place: %.1f deg | joint delta %s" % (math.degrees(wrap(pl[1] - pk[1])), rd([v - u for u, v in zip(pk[2], pl[2])])), flush=True)
    print("  pick yaw %s margin %s | place yaw %s margin %s" % (pk and round(pk[1], 3), pk and round(pk[0], 2), pl and round(pl[1], 3), pl and round(pl[0], 2)), flush=True)
    if pk is None or pl is None or min(pk[0], pl[0]) < 0.15:
        raise Abort("IK margins too small, refusing to move")
    A, B = (x, y, CARRY_BELT, 0.0, 1.57, pk[1]), (x, y, PICK_Z, 0.0, 1.57, pk[1])
    C, D = (tx, ty, CARRY_GRID, 0.0, 1.57, pl[1]), (tx, ty, PZ, 0.0, 1.57, pl[1])
    print("STATE: MOVING_TO_PREGRASP", flush=True)
    robot.open_gripper(speed=200)
    time.sleep(1.5)
    move_joints(pk[2], A, "approach")
    if SIM:
        ls = rospy.wait_for_message("/gazebo/link_states", LinkStates, timeout=10)
        P = {k: v.position for k, v in zip(ls.name, ls.pose)}
        a, b = P["niryo_robot::mors_1"], P["niryo_robot::mors_2"]
        diff = (math.atan2(a.y - b.y, a.x - b.x) - yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
        print("  [SIM] jaw closing axis vs cube faces: %.1f deg" % math.degrees(diff), flush=True)
        if abs(diff) > math.radians(8):
            raise Abort("jaws not aligned with cube faces")
    print("STATE: GRASPING", flush=True)
    move_pose(B, "descend")
    z0 = gz(color).position.z if SIM else 0.0
    robot.close_gripper(speed=200)
    time.sleep(2)
    g = L(robot.get_joints())[6:8]
    print("  gripper joints after close:", rd(g), flush=True)
    if SIM:
        _g, _p = gz(color).position, L(robot.get_pose_as_list())
        print("  [SIM] cube minus TCP after close mm (%.1f, %.1f, %.1f)" % ((_g.x - _p[0]) * 1000, (_g.y - _p[1]) * 1000, (_g.z - _p[2]) * 1000), flush=True)
    if g[0] < -0.008 and not DRY:
        raise Abort("gripper closed on nothing")
    print("STATE: LIFTING", flush=True)
    move_pose(A, "lift")
    if SIM:
        dz = gz(color).position.z - z0
        print("  [SIM] cube lifted mm %.1f" % (dz * 1000), flush=True)
        if dz < 0.03:
            raise Abort("cube not lifted")
    print("STATE: MOVING_TO_DESTINATION", flush=True)
    TRK.clear()
    robot.set_arm_max_velocity(TSPEED)
    print("  transport speed %d %%" % TSPEED, flush=True)
    TRK_ON["c"], t_tr = color, time.time()
    try:
        move_joints(pl[2], C, "transport")
    finally:
        TRK_ON["c"] = None
        robot.set_arm_max_velocity(SPEED)
    if SIM and TRK:
        print("  [SIM] cube-jaw dist mm every 0.1 s:", " ".join("%.0f" % (q[2] * 1000) for q in TRK[:40]), flush=True)
    if SIM and TRK:
        lost = next((q for q in TRK if q[2] > 0.02), None)
        print("  [SIM] transport samples %d, max cube-jaw dist mm %.1f%s" % (len(TRK), max(q[2] for q in TRK) * 1000, "" if lost is None else ", LOST at t=%.1f s, jaws at (%.3f, %.3f, %.3f), cube z %.3f" % (lost[0] - t_tr, lost[3], lost[4], lost[5], lost[1])), flush=True)
    if SIM and TRK:
        lost = next((q for q in TRK if q[2] > 0.02), None)
        if lost is not None:
            k = TRK.index(lost)
            print("  [SIM] samples before loss (t from transport start):", flush=True)
            for q in TRK[max(0, k - 15): k + 3]:
                print("    t %5.1f dist %4.0f mm tilt %5.1f deg cube z %.3f grip %.4f %.4f" % (q[0] - t_tr, q[2] * 1000, q[6], q[1], q[7], q[8]), flush=True)
    g = L(robot.get_joints())[6:8]
    print("  gripper joints after transport:", rd(g), flush=True)
    if g[0] < -0.008 and not DRY:
        raise Abort("piece lost during transport (gripper closed on nothing)")
    if SIM:
        cz = gz(color).position.z
        print("  [SIM] cube z after transport %.4f" % cz, flush=True)
        if cz < CARRY_GRID - 0.03:
            raise Abort("piece lost during transport")
    move_pose(D, "lower")
    if SIM:
        _g, _p = gz(color).position, L(robot.get_pose_as_list())
        print("  [SIM] cube minus TCP before release mm (%.1f, %.1f, %.1f)" % ((_g.x - _p[0]) * 1000, (_g.y - _p[1]) * 1000, (_g.z - _p[2]) * 1000), flush=True)
    print("STATE: RELEASING", flush=True)
    robot.open_gripper(speed=200)
    time.sleep(1.5)
    move_pose(C, "retreat")
    print("STATE: VERIFYING", flush=True)
    if SIM:
        c = gz(color)
        q = c.orientation
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        print("  [SIM] final %s (%.4f, %.4f, %.4f) error mm (%.1f, %.1f) tilt %.1f deg" % (color, c.position.x, c.position.y, c.position.z, (c.position.x - tx) * 1000, (c.position.y - ty) * 1000, tilt), flush=True)
    print("STATE: COMPLETED", color, flush=True)
except Abort as e:
    print("STATE: ERROR -", e, "(no further motion)", flush=True)
print("RUN DONE", flush=True)
