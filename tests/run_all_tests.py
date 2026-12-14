#!/usr/bin/env python3
"""Run every automatic test of the sorting cell in simulation: files, scene, GUI, engine, motion, stop, real-robot code path.
Usage: python3 tests/run_all_tests.py [--quick]     (--quick skips the long 4-cube stacking test)
A report is written to ~/niryo_diag/test_report_<time>.txt. Press Ctrl+C once to stop and clean up."""
import collections, json, os, re, signal, subprocess, sys, time
H = os.path.expanduser("~/niryo_vision_project")
DIAG = os.path.expanduser("~/niryo_diag")
STAMP = time.strftime("%Y%m%d_%H%M%S")
QUICK = "--quick" in sys.argv
os.makedirs(DIAG, exist_ok=True)
REPORT = os.path.join(DIAG, "test_report_%s.txt" % STAMP)
rep = open(REPORT, "w")
T0 = time.time()
RES, PROCS = [], {}
def out(s):
    line = "%5.1f min  %s" % ((time.time() - T0) / 60, s)
    print(line, flush=True)
    rep.write(line + "\n")
    rep.flush()
def result(name, ok, info=""):
    RES.append((name, bool(ok), info))
    out("%s  %-44s %s" % ("PASS" if ok else "FAIL", name, info))
def start(name, cmd, log):
    PROCS[name] = subprocess.Popen(cmd, stdout=open(log, "w"), stderr=subprocess.STDOUT, start_new_session=True)
    return PROCS[name]
def kill(name, wait=10):
    p = PROCS.pop(name, None)
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=wait)
    except Exception:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except Exception:
            pass
launched = False
try:
    out("START all tests (%s)  report: %s" % ("quick" if QUICK else "full", REPORT))
    # ---------------- F1 files
    py = [os.path.join(d, f) for d, _, fs in os.walk(H) for f in fs if f.endswith(".py") and "__pycache__" not in d]
    c = subprocess.run(["python3", "-m", "py_compile"] + py, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    subprocess.run(["find", H, "-name", "__pycache__", "-type", "d", "-prune", "-exec", "rm", "-rf", "{}", "+"])
    result("F1 all python files compile", c.returncode == 0, "%d files %s" % (len(py), c.stdout.strip()[:80]))
    if subprocess.run(["pgrep", "-f", "app/app_station.py"], stdout=subprocess.DEVNULL).returncode == 0:
        result("F2 no engine already running", False, "close the app first, then run again")
        raise SystemExit
    # ---------------- S simulation and scene
    import rosgraph
    if not rosgraph.is_master_online():
        out("simulation is not running: launching it (about 2-3 minutes)")
        start("sim", ["roslaunch", H + "/launch/sim_real_gripper.launch"], os.path.join(DIAG, "test_sim_%s.txt" % STAMP))
        launched = True
        t = time.time()
        while not rosgraph.is_master_online() and time.time() - t < 120:
            time.sleep(1)
    import rospy, rosnode
    from std_msgs.msg import String
    from sensor_msgs.msg import Image, JointState
    from rosgraph_msgs.msg import Clock
    from gazebo_msgs.msg import ModelStates
    from gazebo_msgs.srv import DeleteModel
    rospy.init_node("run_all_tests", anonymous=True, disable_signals=True, log_level=rospy.ERROR)
    rospy.wait_for_message("/clock", Clock, timeout=240)
    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=120)
    if launched:
        time.sleep(20)
    names = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=20).name
    if launched or "niryo_conveyor" not in names:
        s = subprocess.run(["bash", H + "/station/setup_scene.sh"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=240).stdout
        result("S1 scene built (gripper fix, jaw pads)", "fixed gripper: 1" in s and "soft jaw pads loaded: 2" in s, "launched by the test" if launched else "conveyor was missing")
        names = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=20).name
    result("S2 conveyor present in Gazebo", "niryo_conveyor" in names)
    # ---------------- G1 GUI
    start("gui", ["python3", H + "/app/sorting_gui.py"], os.path.join(DIAG, "test_gui_%s.txt" % STAMP))
    time.sleep(15)
    gui_node = any(n.startswith("/sorting_gui") for n in rosnode.get_node_names())
    result("G1 GUI window starts and connects", PROCS["gui"].poll() is None and gui_node, "node found" if gui_node else "GUI node missing")
    # ---------------- engine helpers
    hist, last = [], {}
    js = collections.deque(maxlen=4000)
    def on_state(m):
        d = json.loads(m.data)
        last.clear()
        last.update(d)
        hist.append((time.time(), d["state"], d["detail"], d["error"]))
    def on_js(m):
        if "joint_1" in m.name:
            js.append((time.time(), [m.position[m.name.index("joint_%d" % i)] for i in range(1, 7)]))
    rospy.Subscriber("/app/state", String, on_state, queue_size=200)
    rospy.Subscriber("/joint_states", JointState, on_js, queue_size=200)
    pub = rospy.Publisher("/app/command", String, queue_size=10)
    def send(**k):
        pub.publish(String(json.dumps(k)))
    def cmd(subs, timeout=20, **k):
        i0 = len(hist)
        send(**k)
        t = time.time()
        while time.time() - t < timeout:
            for _, st, de, er in hist[i0:]:
                if any(x in de for x in subs):
                    return de
            time.sleep(0.3)
        return None
    def wait(pred, timeout):
        t = time.time()
        while time.time() - t < timeout:
            if last.get("state") == "ERROR":
                return False
            if last and pred(last):
                return True
            time.sleep(0.5)
        return False
    def stack(cell):
        return last.get("stacks", {}).get(cell, [])
    def spawn(color, timeout=420):
        t = time.time()
        while time.time() - t < timeout:
            r = cmd(["placed on the belt", "occupied", "spawn failed"], 20, cmd="spawn", color=color)
            if r and "placed on the belt" in r:
                return True
            time.sleep(5)
        return False
    def last_place():
        for _, st, de, er in reversed(hist):
            if "placed in" in de:
                m = re.search(r"error mm \(([-\d.]+), ([-\d.]+)\)", de)
                tl = re.search(r"tilt ([\d.]+)", de)
                if m:
                    return float(m.group(1)), float(m.group(2)), float(tl.group(1)) if tl else 0.0
        return None
    def place_ok():
        p = last_place()
        return (p is not None and max(abs(p[0]), abs(p[1])) <= 5.0 and p[2] <= 10.0), ("error mm (%.1f, %.1f) tilt %.1f" % p if p else "no measure")
    def recover():
        if last.get("state") == "ERROR":
            out("      engine error: %s -> stop, reset, start" % last.get("error"))
            send(cmd="stop")
            time.sleep(5)
            cmd(["reset done"], 60, cmd="reset")
            cmd(["automatic mode started"], 10, cmd="start")
    def delete_spawned(where=None):
        ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
        n = 0
        for nm, p in zip(ms.name, ms.pose):
            if re.match(r"cube_(red|green|blue)_\d+$", nm) and (where is None or where(p.position)):
                rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)(nm)
                n += 1
        return n
    def start_engine(extra, label):
        hist.clear()
        last.clear()
        start("engine", ["python3", "-u", H + "/app/app_station.py"] + extra, os.path.join(DIAG, "test_engine_%s_%s.txt" % (label, STAMP)))
        return wait(lambda d: d.get("detail") == "ready", 90)
    DEFAULT = {"red": "r3c3", "green": "r2c2", "blue": "r1c1"}
    # ---------------- E engine without motion
    ok = start_engine([], "sim")
    result("E1 engine ready, default cells", ok and last.get("cells") == DEFAULT and last.get("mode") == "simulation", "cells %s" % last.get("cells"))
    try:
        m = rospy.wait_for_message("/app/camera", Image, timeout=15)
        result("E2 camera image reaches the GUI topic", m.encoding == "rgb8" and m.width > 0, "%dx%d" % (m.width, m.height))
    except Exception as e:
        result("E2 camera image reaches the GUI topic", False, repr(e)[:60])
    r1 = cmd(["not allowed", "will go to"], 10, cmd="set_cell", color="red", cell="r2c2")
    r2 = cmd(["robot speed"], 10, cmd="set_speed", value=200)
    sp = last.get("speed")
    cmd(["robot speed"], 10, cmd="set_speed", value=30)
    r3 = cmd(["only allowed", "gripper opened"], 10, cmd="open")
    r4 = cmd(["not allowed", "busy", "Reset"], 10, cmd="dry_run", cell="r1c2")
    ok = bool(r1) and "not allowed" in r1 and sp == 80 and bool(r3) and "only allowed" in r3 and bool(r4) and "not allowed" in r4
    result("E3 wrong commands are refused", ok, "cell/speed/open/dry checks: %s %s %s %s" % (bool(r1 and "not allowed" in r1), sp == 80, bool(r3 and "only" in r3), bool(r4 and "not allowed" in r4)))
    # ---------------- M motion tests
    i0 = len(hist)
    send(cmd="dry_run", cell="r2c2", speed=10)
    ok = wait(lambda d: any("dry run finished" in de for _, _, de, _ in hist[i0:]), 400)
    result("M1 dry run (no cube)", ok, last.get("error", ""))
    recover()
    cmd(["automatic mode started"], 10, cmd="start")
    r = cmd(["only allowed", "grid cleared"], 10, cmd="clear_grid")
    result("M2 clear grid refused while running", bool(r) and "only allowed" in r, r or "no answer")
    s1 = spawn("red")
    r = cmd(["placed on the belt", "occupied"], 10, cmd="spawn", color="red")
    result("M3 new cube refused when belt entry is busy", bool(r) and "occupied" in r, r or "no answer")
    ok = s1 and wait(lambda d: d["counts"]["red"] >= 1, 400)
    pk, pi = place_ok()
    result("M4 red cube -> r3c3 level 1", ok and stack("r3c3") == ["red"] and pk, pi)
    recover()
    cmd(["wanted colours"], 10, cmd="set_wanted", colors=["red", "blue"])
    rem0, g0 = last.get("removed", 0), last["counts"]["green"]
    ok = spawn("green") and wait(lambda d: d.get("removed", 0) > rem0, 400)
    result("M5 unwanted green passes and is removed", ok and last["counts"]["green"] == g0, "removed %s" % last.get("removed"))
    recover()
    cmd(["wanted colours"], 10, cmd="set_wanted", colors=["red", "green", "blue"])
    ok = spawn("green") and wait(lambda d: d["counts"]["green"] >= g0 + 1, 400)
    pk, pi = place_ok()
    result("M6 green -> r2c2", ok and stack("r2c2") == ["green"] and pk, pi)
    recover()
    ok = spawn("blue") and wait(lambda d: d["counts"]["blue"] >= 1, 400)
    pk, pi = place_ok()
    result("M7 blue -> r1c1", ok and stack("r1c1") == ["blue"] and pk, pi)
    recover()
    r1 = cmd(["mixed colours"], 10, cmd="set_mixed", value=True)
    r2 = cmd(["will go to", "not allowed"], 10, cmd="set_cell", color="green", cell="r3c3")
    g1 = last["counts"]["green"]
    ok = bool(r2) and "will go to" in r2 and spawn("green") and wait(lambda d: d["counts"]["green"] >= g1 + 1, 400)
    pk, pi = place_ok()
    result("M8 mixed colours: green on top of red", ok and stack("r3c3") == ["red", "green"] and pk, "r3c3=%s %s" % (stack("r3c3"), pi))
    cmd(["mixed colours"], 10, cmd="set_mixed", value=False)
    recover()
    if QUICK:
        out("SKIP  M9 stack of 4 + next free cell (--quick)")
    else:
        ok = all(spawn("blue") for _ in range(3)) and wait(lambda d: len(d["stacks"]["r1c1"]) >= 4, 1200)
        result("M9a stack of 4 blue cubes in r1c1", ok and stack("r1c1") == ["blue"] * 4, "r1c1=%s" % stack("r1c1"))
        recover()
        ok = spawn("blue") and wait(lambda d: d["cells"]["blue"] != "r1c1" and "blue" in d["stacks"].get(d["cells"]["blue"], []), 450)
        result("M9b full stack -> next free cell", ok, "blue cell now %s" % last.get("cells", {}).get("blue"))
        recover()
    ok = spawn("red") and wait(lambda d: d["state"] == "LIFTING", 400)
    t_s = time.time()
    send(cmd="stop")
    st = wait(lambda d: d["state"] == "STOPPED", 10)
    time.sleep(3.5)
    mv = []
    for a, b in ((0.0, 0.5), (0.5, 1.0), (1.0, 2.0), (2.0, 3.0)):
        seg = [q for q in js if t_s + a <= q[0] <= t_s + b]
        mv.append("%.3f" % (max(abs(x - y) for x, y in zip(seg[0][1], seg[-1][1])) if len(seg) > 1 else -1))
    result("M10 stop while lifting a cube", ok and st, "arm motion after stop (rad) 0-0.5/0.5-1/1-2/2-3 s: %s" % " ".join(mv))
    r = cmd(["press Reset first", "already running", "automatic mode started"], 10, cmd="start")
    result("M11 start refused after stop", bool(r) and "press Reset first" in r, r or "no answer")
    time.sleep(3)
    r1 = cmd(["gripper opened", "FAILED", "only allowed"], 60, cmd="open")
    r2 = cmd(["reset done", "FAILED", "still stopping"], 60, cmd="reset")
    result("M12 open gripper, then reset", bool(r1) and "gripper opened" in r1 and bool(r2) and "reset done" in r2, "%s | %s" % (r1, r2))
    time.sleep(3)
    n = delete_spawned(lambda q: 0.12 <= q.x <= 0.40 or q.z < 0.0)
    r = cmd(["grid cleared", "only allowed"], 30, cmd="clear_grid")
    result("M13 clear grid", bool(r) and "grid cleared" in r and not any(last["stacks"].values()) and last["cells"] == DEFAULT, "%s (+%d dropped cube removed)" % (r, n))
    r = cmd(["counters cleared"], 10, cmd="clear_counts")
    result("E4 clear counters", bool(r) and all(v == 0 for v in last["counts"].values()), "counts %s" % last.get("counts"))
    kill("engine")
    # ---------------- R real-robot code path (still in simulation)
    ok = start_engine(["_cam:=compressed", "_infotopic:=/gazebo_camera/camera_info", "_campose:=wrist"], "realcam")
    cmd(["wanted colours"], 10, cmd="set_wanted", colors=["red"])
    cmd(["automatic mode started"], 10, cmd="start")
    ok = ok and spawn("red") and wait(lambda d: d["counts"]["red"] >= 1, 400)
    pk, pi = place_ok()
    result("R1 real-style camera path (compressed, wrist)", ok and pk, pi)
    send(cmd="stop")
    time.sleep(4)
    kill("engine")
    ok = start_engine(["_sim:=false"], "realmode")
    result("R2 engine starts in REAL ROBOT mode", ok and last.get("mode") == "real robot", "mode %s" % last.get("mode"))
    i0 = len(hist)
    send(cmd="dry_run", cell="r2c2", speed=10)
    ok = wait(lambda d: any("dry run finished" in de for _, _, de, _ in hist[i0:]), 400)
    result("R3 dry run in REAL ROBOT mode", ok, last.get("error", ""))
    kill("engine")
    # ---------------- G2 GUI still fine
    alive = PROCS.get("gui") is not None and PROCS["gui"].poll() is None
    glog = open(os.path.join(DIAG, "test_gui_%s.txt" % STAMP), errors="ignore").read()
    errs = [l for l in glog.splitlines() if l.startswith("tick:") or "Traceback" in l]
    result("G2 GUI ran the whole time without errors", alive and not errs, (errs[0][:80] if errs else "no error lines"))
except KeyboardInterrupt:
    out("*** stopped by Ctrl+C ***")
except SystemExit:
    pass
except Exception as e:
    out("*** test runner crashed: %s ***" % repr(e)[:150])
finally:
    try:
        import rospy
        if rospy.core.is_initialized():
            rospy.Publisher("/app/command", __import__("std_msgs.msg", fromlist=["String"]).String, queue_size=1).publish(json.dumps({"cmd": "stop"}))
    except Exception:
        pass
    kill("engine", 8)
    kill("gui", 5)
    try:
        n = delete_spawned()
        out("cleanup: %d test cubes removed from Gazebo" % n)
    except Exception:
        pass
    if launched:
        kill("sim", 20)
        out("cleanup: simulation stopped (it was launched by the test)")
    left = [l for l in subprocess.run(["pgrep", "-fa", "niryo_vision_project/(station|app)/"], stdout=subprocess.PIPE, universal_newlines=True).stdout.splitlines()]
    n_ok = sum(1 for _, ok, _ in RES if ok)
    out("=" * 70)
    out("SUMMARY: %d / %d PASS   (total %.1f min)" % (n_ok, len(RES), (time.time() - T0) / 60))
    for name, ok, info in RES:
        if not ok:
            out("  FAILED: %s -> %s" % (name, info))
    out("processes left: %s" % (left or "none"))
    out("report saved: %s" % REPORT)
