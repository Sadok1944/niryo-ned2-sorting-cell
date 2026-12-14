#!/usr/bin/env python3
# Desktop app (Tkinter) for the Niryo Ned2 sorting cell: simulation or real robot.
# It only sends JSON commands to the engine (app_station.py) and shows its state. No OpenCV here on purpose.
# The window is resizable: fonts, camera image and grid follow its size.
import ipaddress, json, os, signal, socket, subprocess, threading, time
from concurrent.futures import ThreadPoolExecutor
import tkinter as tk
import tkinter.font as tkfont
from tkinter import ttk, messagebox
import numpy as np
import rosgraph, rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
H = os.path.expanduser("~/niryo_vision_project")
DIAG = os.path.expanduser("~/niryo_diag")
ROS = "source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash && "
COLORS = ["red", "green", "blue"]
HEX = {"red": "#d62728", "green": "#2ca02c", "blue": "#1f77b4"}
ROWS = [["r1c1", "r1c2", "r1c3"], ["r2c1", "r2c2", "r2c3"], ["r3c1", "r3c2", "r3c3"]]
SAFE = ["r1c1", "r1c3", "r2c2", "r3c1", "r3c3"]
CAM = "/tmp/niryo_wrist_cam.ppm"
KNOWN_IPS = ["169.254.200.200", "10.10.10.10"]
CHECK_TOPICS = ["/joint_states", "/niryo_robot_hardware_interface/hardware_status", "/niryo_robot_arm_commander/robot_action/goal",
                "/niryo_robot_vision/compressed_video_stream", "/niryo_robot_vision/camera_intrinsics"]
BASE_W, BASE_H = 1000, 1000  # window size where the scale is 1.0
def port_open(ip, port, timeout=0.4):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False
def local_ip_for(ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, 9))
        return s.getsockname()[0]
    finally:
        s.close()
def own_ips_and_nets():
    out = subprocess.run(["ip", "-4", "-o", "addr", "show"], stdout=subprocess.PIPE, universal_newlines=True).stdout
    ips, nets = [], []
    for line in out.splitlines():
        p = line.split()
        if "inet" not in p:
            continue
        ip = p[p.index("inet") + 1].split("/")[0]
        if ip.startswith("127."):
            continue
        ips.append(ip)
        nets.append(ipaddress.ip_network(ip + "/24", strict=False))
    return ips, nets
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Niryo Ned2 sorting cell")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry("%dx%d+0+0" % (min(BASE_W, int(sw * 0.95)), min(BASE_H, int(sh * 0.88))))
        self.minsize(560, 420)
        self.st, self.ros_ok, self.pub, self.ppm, self.t_img = {}, False, None, None, 0.0
        self.sim_proc, self.engine_proc, self.log_last, self.t_user, self.t_engine = None, None, None, 0.0, 0.0
        self.engine_up, self.locked, self.scale, self.cam_size, self._rs = False, None, 0.0, (320, 240), None
        # ---------- fonts that follow the window size
        self.fonts = {n: tkfont.nametofont(n) for n in ("TkDefaultFont", "TkTextFont", "TkHeadingFont", "TkMenuFont")}
        self.base_sizes = {n: abs(f.cget("size")) or 10 for n, f in self.fonts.items()}
        fam = self.fonts["TkDefaultFont"].cget("family")
        self.f_title = tkfont.Font(family=fam, size=11, weight="bold")
        self.f_state = tkfont.Font(family=fam, size=14, weight="bold")
        self.f_stop = tkfont.Font(family=fam, size=10, weight="bold")
        self.f_cnt = tkfont.Font(family=fam, size=12, weight="bold")
        self.f_small = tkfont.Font(family=fam, size=7)
        self.f_small_b = tkfont.Font(family=fam, size=8, weight="bold")
        self.custom = [(self.f_title, 11), (self.f_state, 14), (self.f_stop, 10), (self.f_cnt, 12), (self.f_small, 7), (self.f_small_b, 8)]
        # ---------- two columns that share the window
        self.columnconfigure(0, weight=2)
        self.columnconfigure(1, weight=3)
        self.rowconfigure(0, weight=1)
        self.left, self.right = ttk.Frame(self, padding=6), ttk.Frame(self, padding=6)
        self.left.grid(row=0, column=0, sticky="nsew")
        self.right.grid(row=0, column=1, sticky="nsew")
        left, right = self.left, self.right
        tk.Label(left, text="Wrist camera", font=self.f_title).pack(anchor="w")
        self.cam = tk.Label(left, text="(no image yet)", bg="#222", fg="#ddd", width=40, height=12)
        self.cam.pack(pady=4)
        self.lbl_state = tk.Label(left, text="STATE: -", font=self.f_state, fg="#555")
        self.lbl_state.pack(anchor="w", pady=(6, 0))
        self.lbl_detail = tk.Label(left, text="", justify="left")
        self.lbl_detail.pack(anchor="w")
        self.lbl_error = tk.Label(left, text="", justify="left", fg="#c00")
        self.lbl_error.pack(anchor="w")
        ttk.Label(left, text="Event log").pack(anchor="w", pady=(8, 0))
        self.log = tk.Listbox(left, height=4)
        self.log.pack(fill="both", expand=True)
        # ---------- connection
        f = ttk.LabelFrame(right, text="Connection", padding=4)
        f.pack(fill="x", pady=2)
        self.mode = tk.StringVar(value="sim")
        ttk.Radiobutton(f, text="Simulation", variable=self.mode, value="sim").grid(row=0, column=0, sticky="w")
        ttk.Radiobutton(f, text="Real robot", variable=self.mode, value="real").grid(row=0, column=1, sticky="w")
        ttk.Label(f, text="Robot IP").grid(row=0, column=2, sticky="e")
        self.ip = tk.StringVar(value=KNOWN_IPS[0])
        ttk.Entry(f, textvariable=self.ip, width=15).grid(row=0, column=3, padx=2, sticky="ew")
        ttk.Button(f, text="Scan network", command=self.scan).grid(row=1, column=0, pady=2, sticky="ew")
        ttk.Button(f, text="Test connection", command=self.test_connection).grid(row=1, column=1, pady=2, sticky="ew")
        ttk.Button(f, text="Connect", command=self.connect_real).grid(row=1, column=2, pady=2, sticky="ew")
        ttk.Button(f, text="Launch simulation", command=self.launch_sim).grid(row=2, column=0, pady=2, sticky="ew")
        ttk.Button(f, text="Start engine", command=self.start_engine).grid(row=2, column=1, pady=2, sticky="ew")
        ttk.Button(f, text="Shutdown", command=self.shutdown).grid(row=2, column=2, pady=2, sticky="ew")
        self.lbl_sim = ttk.Label(f, text="ROS: not connected")
        self.lbl_sim.grid(row=3, column=0, columnspan=4, sticky="w")
        for i in range(4):
            f.columnconfigure(i, weight=1)
        # ---------- robot
        f = ttk.LabelFrame(right, text="Robot", padding=4)
        f.pack(fill="x", pady=2)
        tk.Button(f, text="START", bg="#2ca02c", fg="white", font=self.f_stop, command=lambda: self.send(cmd="start")).grid(row=0, column=0, padx=2, sticky="ew")
        tk.Button(f, text="STOP", bg="#d62728", fg="white", font=self.f_stop, command=lambda: self.send(cmd="stop")).grid(row=0, column=1, padx=2, sticky="ew")
        ttk.Button(f, text="Reset", command=lambda: self.send(cmd="reset")).grid(row=0, column=2, padx=2, sticky="ew")
        ttk.Button(f, text="Open gripper", command=lambda: self.send(cmd="open")).grid(row=0, column=3, padx=2, sticky="ew")
        ttk.Label(f, text="Speed %").grid(row=1, column=0, sticky="e", pady=2)
        self.speed = tk.StringVar(value="30")
        cb = ttk.Combobox(f, textvariable=self.speed, values=["10", "30", "50"], width=5, state="readonly")
        cb.grid(row=1, column=1, sticky="w")
        cb.bind("<<ComboboxSelected>>", lambda e: self.user(cmd="set_speed", value=int(self.speed.get())))
        self.dry_cell = tk.StringVar(value="r2c2")
        ttk.Button(f, text="Dry run (no cube, 10 %)", command=lambda: self.send(cmd="dry_run", cell=self.dry_cell.get(), speed=10)).grid(row=2, column=0, columnspan=2, pady=2, sticky="ew")
        ttk.Label(f, text="to cell").grid(row=2, column=2, sticky="e")
        ttk.Combobox(f, textvariable=self.dry_cell, values=SAFE, width=5, state="readonly").grid(row=2, column=3, sticky="w")
        for i in range(4):
            f.columnconfigure(i, weight=1)
        # ---------- feeder
        f = ttk.LabelFrame(right, text="Conveyor feeder (simulation: new cube at the belt entry)", padding=4)
        f.pack(fill="x", pady=2)
        for i, c in enumerate(COLORS):
            tk.Button(f, text="+ %s cube" % c.capitalize(), bg=HEX[c], fg="white", command=lambda c=c: self.send(cmd="spawn", color=c)).grid(row=0, column=i, padx=2, sticky="ew")
            f.columnconfigure(i, weight=1)
        # ---------- colours
        f = ttk.LabelFrame(right, text="Colours to sort (others pass on the belt)", padding=4)
        f.pack(fill="x", pady=2)
        self.want = {c: tk.BooleanVar(value=True) for c in COLORS}
        for i, c in enumerate(COLORS):
            tk.Checkbutton(f, text=c, variable=self.want[c], fg=HEX[c], command=self.wanted_changed).grid(row=0, column=i, padx=6)
            f.columnconfigure(i, weight=1)
        # ---------- counters: packed at the bottom BEFORE the grid, so they are never cut
        f = ttk.LabelFrame(right, text="Counters (this session)", padding=4)
        f.pack(side="bottom", fill="x", pady=2)
        self.cnt = {}
        for i, c in enumerate(COLORS):
            self.cnt[c] = tk.Label(f, text="%s: 0" % c, fg=HEX[c], font=self.f_cnt)
            self.cnt[c].grid(row=0, column=i, padx=6)
            f.columnconfigure(i, weight=1)
        ttk.Button(f, text="Clear counters", command=lambda: self.send(cmd="clear_counts")).grid(row=1, column=0, pady=2, sticky="ew")
        ttk.Button(f, text="Clear grid", command=self.clear_grid).grid(row=1, column=1, pady=2, sticky="ew")
        # ---------- cells: takes the remaining space (grows and shrinks with the window)
        f = ttk.LabelFrame(right, text="Drop cells (max 4 cubes per stack, then next free cell)", padding=4)
        f.pack(fill="both", expand=True, pady=2)
        self.cellv = {}
        for i, c in enumerate(COLORS):
            tk.Label(f, text=c, fg=HEX[c]).grid(row=0, column=2 * i, sticky="e")
            self.cellv[c] = tk.StringVar(value="")
            cb = ttk.Combobox(f, textvariable=self.cellv[c], values=SAFE, width=5, state="readonly")
            cb.grid(row=0, column=2 * i + 1, padx=(2, 6), sticky="w")
            cb.bind("<<ComboboxSelected>>", lambda e, c=c: self.user(cmd="set_cell", color=c, cell=self.cellv[c].get()))
        self.mixed = tk.BooleanVar(value=False)
        tk.Checkbutton(f, text="Allow mixed colours in a stack", variable=self.mixed, command=lambda: self.user(cmd="set_mixed", value=bool(self.mixed.get()))).grid(row=1, column=0, columnspan=6, sticky="w")
        self.grid_cv = tk.Canvas(f, width=120, height=120, bg="white", highlightthickness=0)
        self.grid_cv.grid(row=2, column=0, columnspan=6, pady=4, sticky="nsew")
        self.note_lbl = ttk.Label(f, text="Top row = far from the robot. Grey cells are disabled (too close to a neighbour stack).")
        self.note_lbl.grid(row=3, column=0, columnspan=6, sticky="w")
        f.rowconfigure(2, weight=1)
        for i in range(6):
            f.columnconfigure(i, weight=1)
        self.grid_cv.bind("<Configure>", lambda e: self.draw_grid())
        self.bind("<Configure>", self.on_resize)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(100, self.apply_scale)
        self.after(300, self.tick)
    # ---------- resizing ----------
    def on_resize(self, e):
        if e.widget is not self:
            return
        if self._rs is not None:
            self.after_cancel(self._rs)
        self._rs = self.after(120, self.apply_scale)
    def apply_scale(self):
        self._rs = None
        w, h = self.winfo_width(), self.winfo_height()
        s = max(0.6, min(1.6, min(w / BASE_W, h / BASE_H)))
        if abs(s - self.scale) > 0.02:
            self.scale = s
            for n, fo in self.fonts.items():
                fo.configure(size=max(6, round(self.base_sizes[n] * s)))
            for fo, b in self.custom:
                fo.configure(size=max(6, round(b * s)))
        lw = max(200, self.left.winfo_width())
        cw = lw - 16
        ch = int(cw * 3 / 4)
        if ch > int(h * 0.45):
            ch = int(h * 0.45)
            cw = int(ch * 4 / 3)
        self.cam_size = (max(120, cw), max(90, ch))
        for lb in (self.lbl_detail, self.lbl_error):
            lb.config(wraplength=lw - 16)
        self.note_lbl.config(wraplength=max(200, self.right.winfo_width() - 40))
        self.draw_grid()
    # ---------- helpers ----------
    def note(self, text):
        self.log.insert(0, "%s  %s" % (time.strftime("%H:%M:%S"), text))
        self.log.delete(80, "end")
    def bg(self, fn):
        threading.Thread(target=fn, daemon=True).start()
    # ---------- connection ----------
    def scan(self):
        self.note("scanning the network for a robot (ROS port 11311)...")
        def work():
            own, nets = own_ips_and_nets()
            cands = list(KNOWN_IPS)
            for n in nets:
                cands += [str(x) for x in n.hosts()]
            cands = list(dict.fromkeys(c for c in cands if c not in own))
            with ThreadPoolExecutor(64) as ex:
                found = [ip for ip, ok in ex.map(lambda ip: (ip, port_open(ip, 11311, 0.3)), cands) if ok]
            tags = ["%s%s" % (ip, " (Niryo API port open)" if port_open(ip, 40001, 0.5) else "") for ip in found]
            def show():
                if found:
                    self.ip.set(found[0])
                    self.note("found: " + ", ".join(tags))
                else:
                    self.note("no robot found (this PC: %s). Check cable/Wi-Fi and VirtualBox 'Bridged Adapter'." % ", ".join(own))
            self.after(0, show)
        self.bg(work)
    def test_connection(self):
        ip = self.ip.get().strip()
        self.note("testing connection to %s ..." % ip)
        def work():
            lines = ["ROS master %s:11311 reachable: %s" % (ip, "YES" if port_open(ip, 11311, 2) else "NO"),
                     "Niryo API port 40001 open: %s" % ("yes" if port_open(ip, 40001, 2) else "no")]
            if lines[0].endswith("YES"):
                env = dict(os.environ, ROS_MASTER_URI="http://%s:11311" % ip, ROS_IP=local_ip_for(ip))
                env.pop("ROS_HOSTNAME", None)
                run = lambda c: subprocess.run(["bash", "-c", ROS + c], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True).stdout
                topics = run("timeout 20 rostopic list").split()
                lines.append("topics on the robot: %d" % len(topics))
                for t in CHECK_TOPICS:
                    lines.append("%s: %s" % (t, "yes" if t in topics else "MISSING"))
                hs = run("timeout 10 rostopic echo -n 1 /niryo_robot_hardware_interface/hardware_status")
                for key in ("hardware_version", "connection_up", "error_message", "calibration_needed"):
                    lines += [l.strip() for l in hs.splitlines() if l.strip().startswith(key + ":")][:1]
                mt = hs.split("motor_types:")[1].split()[:3] if "motor_types:" in hs else []
                if mt:
                    lines.append("motor types: " + " ".join(mt) + "  (fake... = simulation)")
                for t in [t for t in topics if "version" in t.lower()][:2]:
                    v = run("timeout 8 rostopic echo -n 1 %s" % t)
                    lines.append("%s: %s" % (t, " | ".join(l.strip() for l in v.splitlines()[:4])))
            def show():
                for l in reversed(lines):
                    self.note(l)
                messagebox.showinfo("Connection test", "\n".join(lines))
            self.after(0, show)
        self.bg(work)
    def connect_real(self):
        if self.mode.get() != "real":
            messagebox.showinfo("Connect", "Select 'Real robot' first.\n(In simulation the app connects by itself.)")
            return
        if self.ros_ok:
            messagebox.showwarning("Connect", "Already connected. Close and reopen the app to change mode or robot.")
            return
        ip = self.ip.get().strip()
        if not port_open(ip, 11311, 2):
            messagebox.showerror("Connect", "No ROS master at %s:11311.\nCheck the cable / Wi-Fi and the VirtualBox network (Bridged Adapter)." % ip)
            return
        os.environ["ROS_MASTER_URI"] = "http://%s:11311" % ip
        os.environ["ROS_IP"] = local_ip_for(ip)
        os.environ.pop("ROS_HOSTNAME", None)
        self.locked = "real"
        self.connect()
        self.title("Niryo Ned2 sorting cell - REAL ROBOT %s" % ip)
        self.note("connected to the real robot %s (this PC %s)" % (ip, os.environ["ROS_IP"]))
    # ---------- ROS ----------
    def connect(self):
        rospy.init_node("sorting_gui", anonymous=True, disable_signals=True)
        rospy.Subscriber("/app/state", String, lambda m: self.st.update(json.loads(m.data)), queue_size=5)
        rospy.Subscriber("/app/camera", Image, self.on_img, queue_size=1, buff_size=2 ** 24)
        self.pub = rospy.Publisher("/app/command", String, queue_size=10)
        self.ros_ok = True
    def on_img(self, m):
        now = time.time()
        if now - self.t_img < 0.2 or m.encoding != "rgb8":
            return
        self.t_img = now
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
        tw, th = self.cam_size
        ys = (np.arange(th) * a.shape[0] / th).astype(int)
        xs = (np.arange(tw) * a.shape[1] / tw).astype(int)
        a = np.ascontiguousarray(a[ys][:, xs])
        self.ppm = b"P6 %d %d 255\n" % (a.shape[1], a.shape[0]) + a.tobytes()
    def send(self, **k):
        if not (self.ros_ok and self.engine_up):
            messagebox.showwarning("Not ready", "The engine is not running.\nConnect / launch the simulation, then 'Start engine'.")
            return
        self.pub.publish(String(json.dumps(k)))
    def user(self, **k):
        self.t_user = time.time()
        self.send(**k)
    def wanted_changed(self):
        self.user(cmd="set_wanted", colors=[c for c in COLORS if self.want[c].get()])
    def clear_grid(self):
        if messagebox.askyesno("Clear grid", "Remove all cubes from the drop grid?\n(Real robot: confirm only after emptying it by hand.)"):
            self.send(cmd="clear_grid")
    # ---------- processes ----------
    def launch_sim(self):
        if self.mode.get() != "sim" or self.locked == "real":
            messagebox.showinfo("Simulation", "Real robot mode is selected.")
            return
        if rosgraph.is_master_online():
            messagebox.showinfo("Simulation", "A simulation / ROS master is already running.\nUse 'Start engine'.")
            return
        log = open(os.path.join(DIAG, "app_sim_%s.txt" % time.strftime("%Y%m%d_%H%M%S")), "w")
        self.sim_proc = subprocess.Popen(["bash", "-c", ROS + "exec roslaunch %s/launch/sim_real_gripper.launch" % H], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.note("starting Gazebo (about 2-3 minutes)...")
        self.bg(self.prepare_scene)
    def prepare_scene(self):
        t0 = time.time()
        while not self.ros_ok and time.time() - t0 < 120:
            time.sleep(1)
        try:
            from rosgraph_msgs.msg import Clock
            rospy.wait_for_message("/clock", Clock, timeout=240)
            rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=120)
            time.sleep(20)
            subprocess.run(["bash", "-c", ROS + "bash %s/station/setup_scene.sh" % H], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, timeout=180)
            self.start_engine()
        except Exception as e:
            print("prepare_scene:", repr(e)[:120], flush=True)
    def start_engine(self):
        if not self.ros_ok:
            self.after(0, lambda: messagebox.showwarning("Engine", "Not connected: launch the simulation or connect to the robot first."))
            return
        if self.engine_up or (self.engine_proc is not None and self.engine_proc.poll() is None):
            return
        real = self.locked == "real"
        log = open(os.path.join(DIAG, "app_engine_%s%s.txt" % ("REAL_" if real else "", time.strftime("%Y%m%d_%H%M%S"))), "w")
        cmd = "exec python3 -u %s/app/app_station.py%s" % (H, " _sim:=false" if real else "")
        self.engine_proc = subprocess.Popen(["bash", "-c", ROS + cmd], stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=dict(os.environ))
        self.note("engine starting (%s)" % ("REAL ROBOT" if real else "simulation"))
    def stop_proc(self, p):
        if p is not None and p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
    def shutdown(self):
        if not messagebox.askyesno("Shutdown", "Stop the engine (and the simulation if this app launched it)?"):
            return
        if self.engine_up:
            self.send(cmd="stop")
            time.sleep(1)
        self.stop_proc(self.engine_proc)
        self.stop_proc(self.sim_proc)
        self.engine_proc, self.sim_proc = None, None
    def on_close(self):
        if (self.engine_proc and self.engine_proc.poll() is None) or (self.sim_proc and self.sim_proc.poll() is None):
            if messagebox.askyesno("Quit", "Also stop the engine / simulation started by this app?"):
                self.stop_proc(self.engine_proc)
                self.stop_proc(self.sim_proc)
        self.destroy()
    # ---------- display ----------
    def draw_grid(self):
        cv = self.grid_cv
        W, Hc = cv.winfo_width(), cv.winfo_height()
        s = max(30, (min(W, Hc) - 6) // 3)
        x_off, y_off = max(3, (W - 3 * s) // 2), 3
        cv.delete("all")
        stacks, cells = self.st.get("stacks", {}), self.st.get("cells", {})
        cube_h = max(4, (s - s * 0.28) / 4)
        for r, row in enumerate(ROWS):
            for c, k in enumerate(row):
                x0, y0 = x_off + c * s, y_off + r * s
                cv.create_rectangle(x0, y0, x0 + s, y0 + s, fill="white" if k in SAFE else "#ccc", outline="#000")
                cv.create_text(x0 + 3, y0 + 3, text=k, anchor="nw", font=self.f_small)
                if k not in SAFE:
                    continue
                st = stacks.get(k, [])
                for i, col in enumerate(st):
                    yb = y0 + s - 2 - i * cube_h
                    cv.create_rectangle(x0 + s * 0.3, yb - cube_h + 1, x0 + s * 0.7, yb, fill=HEX.get(col, "#888"), outline="#000")
                owners = [c2[0].upper() for c2, v in cells.items() if v == k]
                cv.create_text(x0 + s - 3, y0 + 3, text="%s %d/4" % ("".join(owners), len(st)), anchor="ne", font=self.f_small_b)
    def tick(self):
        try:
            if not self.ros_ok and self.mode.get() == "sim" and self.locked is None and rosgraph.is_master_online():
                self.locked = "sim"
                self.connect()
            if self.ros_ok and time.time() - self.t_engine > 2.0:
                self.t_engine = time.time()
                self.engine_up = any(t == "/app/state" for t, _ in rospy.get_published_topics())
            self.lbl_sim.config(text="mode: %s | ROS: %s | engine: %s" % ({"sim": "simulation", "real": "REAL ROBOT"}.get(self.locked, "not chosen"), "connected" if self.ros_ok else "not connected", "running" if self.engine_up else "not running"))
            if self.ppm is not None:
                with open(CAM, "wb") as fh:
                    fh.write(self.ppm)
                self.ppm = None
                self.photo = tk.PhotoImage(file=CAM)
                self.cam.config(image=self.photo, width=self.photo.width(), height=self.photo.height())
            if self.st:
                state = self.st.get("state", "-")
                self.lbl_state.config(text="STATE: " + state, fg="#c00" if state in ("STOPPED", "ERROR") else ("#2ca02c" if state == "COMPLETED" else "#1f4e9c"))
                self.lbl_detail.config(text=self.st.get("detail", ""))
                self.lbl_error.config(text=("ERROR: " + self.st["error"]) if self.st.get("error") else "")
                if (state, self.st.get("detail")) != self.log_last:
                    self.log_last = (state, self.st.get("detail"))
                    self.note("%s %s" % (state, self.st.get("detail", "")[:60]))
                for c in COLORS:
                    self.cnt[c].config(text="%s: %d" % (c, self.st.get("counts", {}).get(c, 0)))
                if time.time() - self.t_user > 3.0:
                    for c in COLORS:
                        self.want[c].set(c in self.st.get("wanted", COLORS))
                        self.cellv[c].set(self.st.get("cells", {}).get(c, ""))
                    self.speed.set(str(self.st.get("speed", 30)))
                    self.mixed.set(bool(self.st.get("mixed", False)))
                self.draw_grid()
        except Exception as e:
            print("tick:", repr(e)[:150], flush=True)
        self.after(200, self.tick)
if __name__ == "__main__":
    App().mainloop()
