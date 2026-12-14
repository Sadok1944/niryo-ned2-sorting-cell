# Sorting-cell engine for the desktop app. Commands: JSON on /app/command. State: JSON on /app/state.
import json, math, os, random, re, subprocess, sys, threading, time
print("START app_station", flush=True)
import rospy, rosservice
from std_msgs.msg import String
from sensor_msgs.msg import Image
import numpy as np
from geometry_msgs.msg import Pose as GPose
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SpawnModel, DeleteModel, SetModelState
from gazebo_msgs.msg import ModelState
from actionlib_msgs.msg import GoalID
H = os.path.expanduser("~/niryo_vision_project")
sys.path.insert(0, H + "/station")
import conveyor_api
COLORS = ["red", "green", "blue"]
GRID = {"r%dc%d" % (r, c): (x, y) for r, y in ((1, 0.2815), (2, 0.25), (3, 0.2185)) for c, x in ((1, -0.0315), (2, 0.0), (3, 0.0315))}
SAFE = ["r1c1", "r1c3", "r2c2", "r3c1", "r3c3"]  # no two cells side by side: open jaws never hit a neighbour stack
LEVEL_Z, MAX_LEVEL, CARRY_GRID = [0.010, 0.030, 0.050, 0.070], 4, 0.13
DEFAULT_CELLS = {"red": "r3c3", "green": "r2c2", "blue": "r1c1"}
BIN = {"cube_red": (0.45, -0.30), "cube_green": (0.45, -0.25), "cube_blue": (0.45, -0.20)}
SDF = {c: open(os.path.expanduser("~/catkin_ws_niryo/src/ned_ros/niryo_robot_gazebo/models/cube_%s/model.sdf" % c)).read() for c in COLORS}
rospy.init_node("app_station")
SIM = rospy.get_param("~sim", True)
CAMP = {"cam": rospy.get_param("~cam", "raw" if SIM else "compressed"),
        "camtopic": rospy.get_param("~camtopic", "" if SIM else "/niryo_robot_vision/compressed_video_stream"),
        "infotopic": rospy.get_param("~infotopic", "" if SIM else "/niryo_robot_vision/camera_intrinsics"),
        "campose": rospy.get_param("~campose", "tf" if SIM else "wrist")}
EXTRA = ["%s=%s" % (k, v) for k, v in CAMP.items() if v] + ([] if SIM else ["real"])
ACTIVE_LOW = rospy.get_param("~ir_active_low", True)
print("mode:", "SIMULATION" if SIM else "REAL ROBOT", "| pick args:", " ".join(EXTRA), flush=True)
LOG = open(os.path.expanduser("~/niryo_diag/app_%s.txt" % time.strftime("%Y%m%d_%H%M%S")), "w")
pub = rospy.Publisher("/app/state", String, queue_size=10, latch=True)
cancel_pub = rospy.Publisher("/niryo_robot_arm_commander/robot_action/cancel", GoalID, queue_size=1)
S = {"state": "IDLE", "detail": "", "error": "", "running": False, "wanted": list(COLORS), "speed": 30,
     "cells": {"red": "r3c3", "green": "r2c2", "blue": "r1c1"}, "stacks": {k: [] for k in GRID},
     "counts": {c: 0 for c in COLORS}, "spawned": 0, "removed": 0, "safe": SAFE, "mixed": False}
lock, stop_ev, W = threading.Lock(), threading.Event(), {"t": None, "proc": None}
S["mode"] = "simulation" if SIM else "real robot"
def publish(state=None, detail=None, error=None, force=False):
    if stop_ev.is_set() and not force:
        return
    with lock:
        if state:
            S["state"] = state
        if detail is not None:
            S["detail"] = detail
        if error is not None:
            S["error"] = error
        msg = json.dumps(S)
    pub.publish(String(msg))
    LOG.write("%.1f %s\n" % (time.time(), msg))
    LOG.flush()
    print("%-20s %s %s" % (S["state"], S["detail"][:95], ("ERR: " + S["error"]) if S["error"] else ""), flush=True)
helpers = []
if SIM:
    helpers.append(subprocess.Popen(["python3", H + "/station/conveyor_sim.py"], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
    helpers.append(subprocess.Popen(["python3", H + "/station/grasp_assist.py"], stdout=open(os.path.expanduser("~/niryo_diag/app_assist.txt"), "w"), stderr=subprocess.STDOUT))
    time.sleep(2)
if SIM:
    conv = conveyor_api.SimConveyor()
else:
    from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper
    conv = conveyor_api.RealConveyor(NiryoRosWrapper())
    try:
        _n = "/niryo_robot_vision/start_stop_video_streaming"
        rospy.wait_for_service(_n, timeout=5)
        rospy.ServiceProxy(_n, rosservice.get_service_class_by_name(_n))(True)
    except Exception as e:
        print("video stream start:", repr(e)[:80], flush=True)
def ir_piece():
    v = conv.read_ir_high()
    return (v is False) if ACTIVE_LOW else (v is True)
cam_pub = rospy.Publisher("/app/camera", Image, queue_size=1)
_cam_t = [0.0]
def _cam_cb(m):
    if time.time() - _cam_t[0] < 0.2:
        return
    _cam_t[0] = time.time()
    try:
        if CAMP["cam"] == "compressed":
            import cv2
            rgb = cv2.imdecode(np.frombuffer(m.data, dtype=np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]
        else:
            rgb = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
        small = np.ascontiguousarray(rgb[::2, ::2])
        out = Image(height=small.shape[0], width=small.shape[1], encoding="rgb8", step=small.shape[1] * 3, data=small.tobytes())
        out.header.stamp = rospy.Time.now()
        cam_pub.publish(out)
    except Exception as e:
        print("camera relay:", repr(e)[:80], flush=True)
_ctopic = CAMP["camtopic"] or ("/gazebo_camera/image_raw" if CAMP["cam"] == "raw" else "/gazebo_camera/image_raw/compressed")
if CAMP["cam"] == "compressed":
    from sensor_msgs.msg import CompressedImage
    rospy.Subscriber(_ctopic, CompressedImage, _cam_cb, queue_size=1, buff_size=2 ** 24)
else:
    rospy.Subscriber(_ctopic, Image, _cam_cb, queue_size=1, buff_size=2 ** 24)
try:
    cid = conv.set_conveyor()
    print("conveyor id:", cid, flush=True)
except Exception as e:
    cid = None
    print("conveyor setup FAILED:", repr(e)[:120], flush=True)
F = conveyor_api.FORWARD
def belt_cubes():
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
    return [(n, p.position) for n, p in zip(ms.name, ms.pose) if n.startswith("cube") and 0.15 <= p.position.x <= 0.35 and -0.36 <= p.position.y <= 0.36 and 0.06 <= p.position.z <= 0.09]
def spawn(color):
    if any(abs(p.y - 0.30) < 0.05 for _, p in belt_cubes()):
        return "belt entry occupied: wait a few seconds"
    with lock:
        S["spawned"] += 1
        name = "cube_%s_%d" % (color, S["spawned"])
    yaw = random.uniform(-0.7, 0.7)
    p = GPose()
    p.position.x, p.position.y, p.position.z = random.uniform(0.24, 0.26), 0.30, 0.0715
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=10)
    r = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)(name, SDF[color], "", p, "world")
    return ("[SIM] %s placed on the belt" % name) if r.success else ("spawn failed: " + r.status_message)
def operator_removal():
    for n, p in belt_cubes():
        if p.y < -0.11:
            rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)(n)
            with lock:
                S["removed"] += 1
            publish(detail="[SIM] operator removed %s (not requested)" % n)
def clear_grid():
    n_del = n_bin = 0
    if SIM:
        ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
        for n, p in zip(ms.name, ms.pose):
            q = p.position
            if not n.startswith("cube") or not (-0.12 <= q.x <= 0.12 and 0.13 <= q.y <= 0.37 and q.z < 0.2):
                continue
            if n in BIN:
                m = ModelState()
                m.model_name, m.reference_frame = n, "world"
                m.pose.position.x, m.pose.position.y, m.pose.position.z = BIN[n][0], BIN[n][1], 0.0115
                m.pose.orientation.w = 1.0
                rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)(m)
                n_bin += 1
            else:
                rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)(n)
                n_del += 1
    with lock:
        S["stacks"] = {k: [] for k in GRID}
        S["cells"] = dict(DEFAULT_CELLS)
    return "grid cleared (%d cubes removed, %d returned to the bin)" % (n_del, n_bin) if SIM else "grid memory cleared (operator emptied the grid)"
def stop_robot():
    cancel_pub.publish(GoalID())
    n = "/niryo_robot_arm_commander/stop_command"
    try:
        rospy.wait_for_service(n, timeout=2)
        rospy.ServiceProxy(n, rosservice.get_service_class_by_name(n))()
    except Exception as e:
        print("stop_command:", repr(e)[:80], flush=True)
    try:
        conv.control_conveyor(cid, True, 0, F)
    except Exception as e:
        print("conveyor stop:", repr(e)[:80], flush=True)
def run_pick(args, state_timeout=120):
    p = subprocess.Popen(["python3", H + "/station/belt_pick_real.py"] + args + EXTRA, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, bufsize=1)
    W["proc"], out, last = p, [], [time.time()]
    def watchdog():
        while p.poll() is None:
            if stop_ev.is_set() or time.time() - last[0] > state_timeout:
                p.terminate()
                for _ in range(25):
                    if p.poll() is not None:
                        return
                    time.sleep(0.2)
                p.kill()
                return
            time.sleep(0.2)
    threading.Thread(target=watchdog, daemon=True).start()
    for line in p.stdout:
        line = line.rstrip()
        out.append(line)
        LOG.write("   | %s\n" % line)
        if line.startswith("STATE:") and not line.startswith(("STATE: ERROR", "STATE: IDLE", "STATE: SKIP")):
            last[0] = time.time()
            publish(line.split()[1], line[6:].strip()[:120])
    p.wait()
    W["proc"] = None
    return out, time.time() - last[0] > state_timeout
def target_for(color):
    with lock:
        cell = S["cells"][color]
        if len(S["stacks"][cell]) >= MAX_LEVEL or (not S["mixed"] and any(c != color for c in S["stacks"][cell])):
            free = [k for k in SAFE if not S["stacks"][k] and k not in S["cells"].values()]
            if not free:
                return None
            cell = S["cells"][color] = free[0]
        level = len(S["stacks"][cell])
    x, y = GRID[cell]
    return cell, level, x, y, LEVEL_Z[level]
def observe():
    out, to = run_pick(["go", "observe", "speed=%d" % S["speed"]])
    if to or not any("STATE: IDLE" in l for l in out):
        raise RuntimeError("observation pose not reached")
    return [(m.group(1), float(m.group(2)), float(m.group(3))) for m in (re.search(r"seen (\w+)\s+at \(([-\d.]+), ([-\d.]+)\)", l) for l in out) if m]
def auto_loop():
    try:
        while not stop_ev.is_set():
            observe()
            if stop_ev.is_set():
                return
            if not ir_piece():
                publish("WAITING_FOR_PIECE", "conveyor running, waiting for a piece")
                conv.control_conveyor(cid, True, 50, F)
                t_rm = time.time()
                while not ir_piece() and not stop_ev.is_set():
                    time.sleep(0.05)
                    if SIM and time.time() - t_rm > 1.0:
                        operator_removal()
                        t_rm = time.time()
                conv.control_conveyor(cid, True, 0, F)
                if stop_ev.is_set():
                    return
                time.sleep(1.5)
            seen = observe()
            if stop_ev.is_set():
                return
            if not seen:
                publish("WAITING_FOR_PIECE", "sensor active but camera sees nothing: moving the belt")
                conv.control_conveyor(cid, True, 50, F)
                time.sleep(3)
                conv.control_conveyor(cid, True, 0, F)
                continue
            color = min(seen, key=lambda f: f[2])[0]
            if color not in S["wanted"]:
                publish("SKIPPING", "%s is not requested: the belt lets it pass" % color)
                conv.control_conveyor(cid, True, 50, F)
                t0 = time.time()
                while ir_piece() and time.time() - t0 < 30 and not stop_ev.is_set():
                    time.sleep(0.05)
                time.sleep(1.0)
                conv.control_conveyor(cid, True, 0, F)
                continue
            tg = target_for(color)
            if tg is None:
                raise RuntimeError("no free cell left on the grid")
            cell, level, x, y, z = tg
            publish("PLANNING", "%s -> cell %s, level %d" % (color, cell, level + 1))
            out, to = run_pick(["go", "only=" + color, "place=%.4f,%.4f,%.3f" % (x, y, z), "carrygrid=%.3f" % CARRY_GRID, "speed=%d" % S["speed"]])
            if stop_ev.is_set():
                return
            if to:
                raise RuntimeError("timeout: no new state for 120 s")
            if not any(l.startswith("STATE: COMPLETED") for l in out):
                raise RuntimeError(next((l for l in out if l.startswith("STATE: ERROR")), "pick ended without completion").replace("STATE: ERROR -", "").strip())
            with lock:
                S["counts"][color] += 1
                S["stacks"][cell].append(color)
            fin = next((l.strip()[6:90] for l in out if "[SIM] final" in l), "")
            publish("COMPLETED", "%s placed in %s level %d %s" % (color, cell, level + 1, fin))
    except Exception as e:
        if not stop_ev.is_set():
            stop_robot()
            publish("ERROR", "check the cell, then Reset", str(e)[:150])
    finally:
        with lock:
            S["running"] = False
def dry_loop(cell, speed):
    try:
        x, y = GRID[cell]
        with lock:
            lvl = len(S["stacks"][cell])
        z = LEVEL_Z[lvl] if lvl < MAX_LEVEL else 0.09
        publish("PLANNING", "dry run (no cube): belt -> %s at %d %%" % (cell, speed))
        out, to = run_pick(["go", "dry=0.25,-0.04,0.0", "place=%.4f,%.4f,%.3f" % (x, y, z), "carrygrid=%.3f" % CARRY_GRID, "speed=%d" % speed])
        if stop_ev.is_set():
            return
        if to or not any(l.startswith("STATE: COMPLETED") for l in out):
            raise RuntimeError(next((l for l in out if l.startswith("STATE: ERROR")), "dry run ended without completion").replace("STATE: ERROR -", "").strip())
        publish("IDLE", "dry run finished: belt -> %s and back" % cell)
    except Exception as e:
        if not stop_ev.is_set():
            stop_robot()
            publish("ERROR", "check the cell, then Reset", str(e)[:150])
def on_cmd(msg):
    try:
        d = json.loads(msg.data)
    except ValueError:
        publish(detail="bad command (not JSON)", force=True)
        return
    c, busy = d.get("cmd"), W["t"] is not None and W["t"].is_alive()
    if c == "stop":
        stop_ev.set()
        p = W["proc"]
        if p is not None and p.poll() is None:
            p.kill()
        t_s = time.time()
        while time.time() - t_s < 3.0:
            stop_robot()
            time.sleep(0.25)
        publish("STOPPED", "stopped by operator: press Reset before Start", force=True)
    elif c == "reset":
        if busy:
            publish(detail="still stopping, press Reset again in a few seconds", force=True)
            return
        r = subprocess.run(["python3", "-c", "from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper as N; r = N.init_with_node(); r.clear_collision_detected(); r.set_learning_mode(False); print('CLEARED')"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=60).stdout
        if "CLEARED" not in r:
            publish(detail="reset FAILED (collision flag / learning mode)", force=True)
            return
        stop_ev.clear()
        publish("IDLE", "reset done, ready", "", force=True)
    elif c == "open":
        if busy or S["state"] not in ("STOPPED", "ERROR"):
            publish(detail="Open gripper is only allowed when STOPPED or in ERROR", force=True)
            return
        r = subprocess.run(["python3", "-c", "from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper as N; N.init_with_node().open_gripper(speed=200); print('OPENED')"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=60).stdout
        publish(detail="gripper opened" if "OPENED" in r else "gripper open FAILED", force=True)
    elif c == "start":
        if S["state"] in ("STOPPED", "ERROR"):
            publish(detail="press Reset first", force=True)
        elif busy:
            publish(detail="already running", force=True)
        else:
            with lock:
                S["running"], S["error"] = True, ""
            publish("IDLE", "automatic mode started", force=True)
            W["t"] = threading.Thread(target=auto_loop, daemon=True)
            W["t"].start()
    elif c == "dry_run":
        cell, speed = d.get("cell", "r2c2"), max(5, min(30, int(d.get("speed", 10))))
        if busy:
            publish(detail="busy: stop the automatic mode first", force=True)
        elif S["state"] in ("STOPPED", "ERROR"):
            publish(detail="press Reset first", force=True)
        elif cell not in SAFE:
            publish(detail="dry run: cell %s not allowed" % cell, force=True)
        else:
            W["t"] = threading.Thread(target=dry_loop, args=(cell, speed), daemon=True)
            W["t"].start()
    elif c == "spawn" and d.get("color") in COLORS:
        publish(detail=spawn(d["color"]) if SIM else "real robot: put the cube on the belt by hand", force=True)
    elif c == "set_wanted":
        with lock:
            S["wanted"] = [x for x in COLORS if x in d.get("colors", [])]
        publish(detail="wanted colours: %s" % (", ".join(S["wanted"]) or "none"), force=True)
    elif c == "set_cell" and d.get("color") in COLORS:
        cell = d.get("cell")
        with lock:
            ok = cell in SAFE and len(S["stacks"].get(cell, [])) < MAX_LEVEL and (S["mixed"] or (all(v != cell for k, v in S["cells"].items() if k != d["color"]) and all(x == d["color"] for x in S["stacks"].get(cell, []))))
            if ok:
                S["cells"][d["color"]] = cell
        publish(detail=("%s will go to %s" % (d["color"], cell)) if ok else "cell %s not allowed for %s" % (cell, d["color"]), force=True)
    elif c == "set_mixed":
        with lock:
            S["mixed"] = bool(d.get("value"))
        publish(detail="mixed colours in a stack: %s" % ("allowed" if S["mixed"] else "not allowed"), force=True)
    elif c == "set_speed":
        with lock:
            S["speed"] = max(5, min(80, int(d.get("value", 30))))
        publish(detail="robot speed %d %%" % S["speed"], force=True)
    elif c == "clear_grid":
        if busy or S["state"] not in ("IDLE", "STOPPED", "ERROR", "COMPLETED"):
            publish(detail="Clear grid is only allowed when the robot is not running", force=True)
        else:
            publish(detail=clear_grid(), force=True)
    elif c == "clear_counts":
        with lock:
            S["counts"] = {k: 0 for k in COLORS}
        publish(detail="counters cleared", force=True)
    else:
        publish(detail="unknown command: %s" % msg.data[:60], force=True)
def cleanup():
    p = W["proc"]
    if p is not None and p.poll() is None:
        p.kill()
    try:
        conv.control_conveyor(cid, True, 0, F)
    except Exception:
        pass
    for h in helpers:
        h.terminate()
    for h in helpers:
        try:
            h.wait(timeout=3)
        except subprocess.TimeoutExpired:
            h.kill()
rospy.on_shutdown(cleanup)
rospy.Subscriber("/app/command", String, on_cmd, queue_size=10)
if SIM:
    print(clear_grid(), flush=True)
publish("IDLE", "ready")
rospy.spin()
