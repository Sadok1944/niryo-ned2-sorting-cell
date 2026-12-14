import json, os, subprocess, time
print("START app_test", flush=True)
import rospy
from std_msgs.msg import String
H = os.path.expanduser("~/niryo_vision_project")
app = subprocess.Popen(["python3", H + "/app/app_station.py", "_cam:=compressed", "_infotopic:=/gazebo_camera/camera_info", "_campose:=wrist"], stdout=open(os.path.expanduser("~/niryo_diag/app_test3_station.txt"), "w"), stderr=subprocess.STDOUT)
rospy.init_node("app_test", anonymous=True)
hist, last = [], {}
def on_state(m):
    d = json.loads(m.data)
    last.update(d)
    hist.append((time.time(), d["state"], d["detail"], d["error"]))
rospy.Subscriber("/app/state", String, on_state, queue_size=100)
pub = rospy.Publisher("/app/command", String, queue_size=10)
T0 = time.time()
def send(**k):
    pub.publish(String(json.dumps(k)))
    print("%6.1f s >>> %s" % (time.time() - T0, k), flush=True)
def wait(pred, timeout):
    t = time.time()
    while time.time() - t < timeout:
        if last and pred(last):
            return True
        time.sleep(0.5)
    return False
try:
    wait(lambda d: d.get("detail") == "ready", 60)
    time.sleep(1)
    send(cmd="set_wanted", colors=["red"])
    time.sleep(1)
    send(cmd="start")
    time.sleep(3)
    for col in ("green", "red"):
        send(cmd="spawn", color=col)
        time.sleep(25)
    ok = wait(lambda d: d["counts"]["red"] >= 1 and d["removed"] >= 1 or d["state"] == "ERROR", 900)
    print("finished waiting:", "OK" if ok else "TIMEOUT", flush=True)
    send(cmd="stop")
    wait(lambda d: d["state"] == "STOPPED", 30)
    time.sleep(2)
    send(cmd="reset")
    wait(lambda d: "reset done" in d.get("detail", ""), 60)
    time.sleep(1)
    send(cmd="clear_grid")
    wait(lambda d: "grid cleared" in d.get("detail", ""), 30)
finally:
    print("=== state history", flush=True)
    prev = None
    for t, st, de, er in hist:
        if (st, de) != prev:
            print("%6.1f %-20s %s %s" % (t - T0, st, de[:90], ("ERR: " + er) if er else ""), flush=True)
        prev = (st, de)
    print("=== final: counts %s | removed %s | stacks %s" % (last.get("counts"), last.get("removed"), {k: v for k, v in last.get("stacks", {}).items() if v}), flush=True)
    app.send_signal(2)
    try:
        app.wait(timeout=15)
    except subprocess.TimeoutExpired:
        app.kill()
    time.sleep(2)
    left = [l for l in subprocess.run(["pgrep", "-fa", "niryo_vision_project/(station|app)/"], stdout=subprocess.PIPE, universal_newlines=True).stdout.splitlines() if not l.startswith(str(os.getpid()))]
    print("processes left:", left or "none", flush=True)
