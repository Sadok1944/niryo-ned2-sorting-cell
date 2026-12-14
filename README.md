# Niryo Ned2 – Vision Sorting Cell

**Gazebo simulation + real-robot mode · ROS Noetic · Python · Tkinter desktop app**

*Version française : [README.fr.md](README.fr.md)*

![Application and Gazebo](docs/images/demo.png)

## 1. What it does

Cubes (red, green, blue) arrive on a conveyor. When a cube reaches the IR sensor, the conveyor stops, the **wrist camera** of a
**Niryo Ned2** measures its colour, position and orientation, and the robot picks it and places it in a **3×3 drop grid**,
stacking cubes up to 4 high. Colours that are not requested pass the sensor and are removed by the operator.
Everything is controlled from a **desktop application**, in simulation (Gazebo) or with the real robot.

## 2. Features

- Live wrist-camera view, current state of the state machine, event log, counters per colour.
- Choice of the colours to sort; the other colours pass on the belt.
- Drop cell per colour, **stacks of up to 4 cubes**, automatic switch to the next free cell when a stack is full,
  optional **mixed-colour stacks**.
- Robot speed (10 / 30 / 50 %), **START / STOP / Reset / Open gripper**.
- **Dry run**: the full pick-and-place motion without a cube at 10 % speed, to check the workspace.
- **Simulation**: one button starts Gazebo, builds the scene and starts the engine; buttons create a new cube at the belt entry.
- **Real robot**: network scan, connection test, real conveyor and IR sensor through the robot ports, real camera stream.
- **Automatic test runner**: 26 checks, about 30 minutes, one command.

## 3. Repository layout

| File | Role |
|---|---|
| `app/sorting_gui.py` | Desktop application (Tkinter). Sends JSON commands to the engine and displays its state. No OpenCV inside. The window, fonts, camera image and grid follow the window size. |
| `app/app_station.py` | **Engine** (state machine). Receives commands on `/app/command`, publishes its state on `/app/state` and a reduced camera image on `/app/camera`, drives the conveyor, decides pick / skip, keeps stacks and counters. Starts one `belt_pick_real.py` process per cube. |
| `app/start_app.sh` | Launcher used by the desktop icon (sources ROS, starts the GUI, logs to `~/niryo_diag/app_gui_log.txt`). |
| `station/belt_pick_real.py` | **Pick and place of one cube**: observation pose, camera detection, pose computation, IK selection, approach, grasp, lift, transport, place, verification. Also used for the dry run. |
| `station/conveyor_api.py` | Same conveyor calls for simulation (`SimConveyor`) and real robot (`RealConveyor`, Niryo wrapper, IR on `DI5`). |
| `station/conveyor_sim.py` | **Simulation only**: moves the cubes along the belt in Gazebo and simulates the IR sensor. |
| `station/grasp_assist.py` | **Simulation only**: keeps the cube at the middle of the jaws while the gripper is closed on it (see §8.3). Never started in real-robot mode. |
| `station/setup_scene.sh` | Rebuilds the Gazebo scene after each simulation start (conveyor, original cubes moved to the operator bin, checks). |
| `vision/detector.py` | HSV colour thresholds used by the camera detection. |
| `description/niryo_ned2_gripper1_n_camera_fixed.urdf.xacro` | Copy of the Ned2 description with the **corrected gripper mounting** and **soft jaw pads** (see §8). |
| `launch/sim_real_gripper.launch` | Starts Niryo's simulation and reloads the robot description from the corrected copy. |
| `models/niryo_conveyor/` | Gazebo model of the conveyor (712 × 225 × 60 mm, like the Niryo conveyor). |
| `app/app_test2.py`, `app/app_test3.py`, `station/stack_test.py` | Single tests (sorting with a skipped colour, real-style camera path, 3-level stack). |
| `tests/run_all_tests.py` | Runs all the tests automatically (§11). |
| `data/frames/` | Debug images written at run time (not versioned). |

## 4. Requirements

### 4.1 System (tested versions)

| Item | Version |
|---|---|
| OS | Ubuntu 20.04.6 LTS, kernel 5.15 (a VirtualBox 7.2 VM on Windows 11 works) |
| ROS | Noetic (desktop-full), rospy 1.17.4 |
| Gazebo | 11.15.1 |
| MoveIt | 1.1.16 (`ros-noetic-moveit`) |
| Python | 3.8.10 (Tkinter 8.6) |
| Disk / RAM | about 10 GB free, 8 GB RAM recommended |

### 4.2 Packages

```bash
sudo apt install python3-pip python3-tk ros-noetic-moveit git curl
pip3 install numpy==1.24.4 opencv-python==4.11.0.86
```
- `python3-tk` is needed for the desktop application.
- The other Python modules (`rospy`, `tf`, `gazebo_msgs`, `sensor_msgs`, `std_msgs`, `actionlib_msgs`, `rosgraph`, `rosnode`, `rosservice`)
  come with ROS Noetic and ned_ros.
- No other library is needed for the GUI (no PySide/Qt).

### 4.3 Niryo ned_ros (not included in this repository)

The robot model, its drivers and the Gazebo simulation come from Niryo's official repository (it belongs to Niryo, it is not copied here):
<https://github.com/NiryoRobotics/ned_ros> – tested with branch `master`, commit `a9f54963b81f4ac094335b3f96b0e4fa727b8b74` (2026-07-01, tag `v5.8.3`).

It must be built in `~/catkin_ws_niryo` so that `~/catkin_ws_niryo/install/setup.bash` exists. Example (follow Niryo's own
instructions for the exact build steps of your version):
```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws_niryo/src && cd ~/catkin_ws_niryo/src
git clone https://github.com/NiryoRobotics/ned_ros.git
cd ned_ros && git checkout a9f54963b81f4ac094335b3f96b0e4fa727b8b74
cd ~/catkin_ws_niryo && rosdep install --from-paths src --ignore-src -r -y
catkin_make install      # tested layout: build/, devel/, install/
```
**ned_ros is never modified by this project**: all changes are in copies inside this repository.

## 5. Installation

```bash
git clone <this repository URL> ~/niryo_vision_project      # this exact path is required by the scripts
chmod +x ~/niryo_vision_project/app/start_app.sh
mkdir -p ~/niryo_diag                                        # logs
```

Optional desktop icon (`~/.local/share/applications/niryo_sorting_cell.desktop`, also copy it to the Desktop):
```ini
[Desktop Entry]
Type=Application
Name=Niryo Sorting Cell
Exec=/home/<user>/niryo_vision_project/app/start_app.sh
Icon=applications-engineering
Terminal=false
```
On the Desktop: right-click the icon → **Allow Launching**.

## 6. Running in simulation

**With the application (recommended)**: start the app (icon or `app/start_app.sh`), keep **Simulation** selected, press
**Launch simulation** and wait 2–3 minutes until the status line shows `engine: running`.

**Manually**:
```bash
# terminal 1
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
roslaunch ~/niryo_vision_project/launch/sim_real_gripper.launch
# terminal 2, about 90 s later
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
bash ~/niryo_vision_project/station/setup_scene.sh      # must print "fixed gripper: 1" and "soft jaw pads loaded: 2"
python3 ~/niryo_vision_project/app/sorting_gui.py       # then press "Start engine"
```

## 7. Using the application

| Control | Action |
|---|---|
| Simulation / Real robot | Choose the mode (to change it later, restart the app). |
| Robot IP | Address of the real robot (default `169.254.200.200` for a direct Ethernet cable). |
| Scan network | Looks for a robot (ROS port 11311) at the known Niryo addresses and on the local network. |
| Test connection | Checks the robot without moving it: ROS master, topics, hardware status, motor types, camera. |
| Connect | Connects the app to the real robot. |
| Launch simulation | Starts Gazebo, builds the scene, starts the engine. |
| Start engine / Shutdown | Starts the engine / stops the engine (and the simulation if the app started it). |
| START | Automatic mode: conveyor runs until a cube reaches the sensor, then pick or skip, and so on. |
| STOP | Stops robot and conveyor. **Reset** is then required before START. |
| Reset | Clears the stop / collision state. |
| Open gripper | Opens the gripper (only when STOPPED or in ERROR). |
| Speed % | Arm speed for the next cycles. |
| Dry run + cell | Full motion without a cube at 10 %, to the chosen cell. |
| + Red / Green / Blue cube | Simulation: creates a new cube at the belt entry (refused if the entry is busy). |
| Colours to sort | Colours to pick; the others pass the sensor and are removed by the operator. |
| Drop cells | Cell per colour (`r1c1`, `r1c3`, `r2c2`, `r3c1`, `r3c3`). |
| Allow mixed colours in a stack | Lets different colours share a stack. |
| Clear counters / Clear grid | Resets counters / removes the cubes of the grid (simulation) or resets the stack memory (real robot, after emptying it by hand). |

States shown: `IDLE`, `WAITING_FOR_PIECE`, `MOVE_TO_OBSERVATION`, `PERCEPTION`, `PLANNING`, `MOVING_TO_PREGRASP`, `GRASPING`,
`LIFTING`, `MOVING_TO_DESTINATION`, `RELEASING`, `VERIFYING`, `COMPLETED`, `SKIPPING`, `STOPPED`, `ERROR`.

## 8. Changes made to make it work (and why)

### 8.1 Gripper mounting corrected
In the Ned2 simulation model, the gripper was mounted rotated: the jaws closed along the `z` axis of `tool_link` instead of the
`y` axis, and the jaw tips were not at the default TCP. Cubes escaped or were grasped off-centre. The copy in `description/`
changes `joint_to_gripper` to `xyz="0.0054 0.0008 0.0146"`, `rpy="-pi/2 pi/2 0"`. Result (measured with TF and in Gazebo): jaw tips at
`tool_link (0.085, ±0.010, 0)`, TCP − jaw midpoint = 0.1 mm. The real Ned2 conventions are then valid in simulation: default TCP
`(0.085, 0, 0)`, pose with `pitch = 1.57`, `roll = 0`, `yaw` = gripper angle.

### 8.2 Soft jaw pads
Gazebo contact parameters on both jaws (`mors_1`, `mors_2`): `mu1 = mu2 = 1.0`, `kp = 1e5`, `kd = 10`, `minDepth = 0.0005`,
`maxVel = 0.01`. Stable grasp, no ejection of the cube.

### 8.3 Grasp assist (simulation only)
The cube model of the simulation has no torsional friction: the cube turned between the jaws and slipped during transport.
`grasp_assist.py` (200 Hz) attaches the cube to the middle of the jaws when the jaws are closed on it (jaw joints between −0.003 and
0.0015 for 0.15 s and a cube within 15 mm), and releases it only when the gripper opens. It prints `SLIP-WARN` if the jaws close
on nothing. **It is only a simulation workaround and is never started with the real robot.**

### 8.4 Safe motions (IK selection)
- `inverse_kinematics` of the Niryo wrapper is not deterministic: it is retried, and returns error −232 when there is no solution.
- For each pick, the yaw is chosen among the cube yaw + k·90°, and the **approach and descent poses are chosen as a pair** with a
  joint jump < 0.6 rad and a margin ≥ 0.15 rad from the joint limits. This fixed large wrist rotations (about 110°) seen before.
- The place yaw is the one with the smallest joint travel and a margin ≥ 0.3 rad.
- Large moves are done in joint space; straight-line moves are only used for short vertical moves (descent, lift, retreat),
  because Niryo refuses a straight line that rotates the wrist.

### 8.5 Camera and vision
- Wrist camera 640 × 480, observation pose `(0.188, −0.030, 0.147)` looking down at the belt.
- HSV thresholds: red 0–6 and 174–179, green 40–65, blue 103–118, S ≥ 120, V ≥ 60.
- Filters: region of interest on the belt (x 0.16–0.34 m, y −0.33–0.33 m) and blob area relative to the expected area of a 20 mm cube
  at the current camera height (0.5× to 2×). Orientation from `minAreaRect`.
- Measured error against Gazebo: 0.5–2.5 mm in position, 0.8–1.2° in yaw.

### 8.6 Conveyor simulation
Like the Niryo conveyor: maximum belt speed 0.070 m/s at 100 % (50 % is used), IR sensor at y = −0.05 m, **active low**, belt from
y = 0.34 to −0.318 m. Same calls as the Niryo wrapper (`set_conveyor`, `control_conveyor`, `unset_conveyor`, IR read), so the engine
uses the same code for the real conveyor.

### 8.7 Drop grid and stacking
3 × 3 grid centred at `(0, 0.25)`, cell pitch 31.5 mm. Only the corners and the centre are used (`r1c1`, `r1c3`, `r2c2`, `r3c1`,
`r3c3`): the open gripper (about 35 mm) would hit a stack in a neighbouring cell. Levels at z = 0.010 + 0.020·n m, carry height
0.13 m above the grid. Default cells: red `r3c3`, green `r2c2`, blue `r1c1`. A full stack (4) → next free safe cell.

### 8.8 Speed and stop
- Arm speed set with `set_arm_max_velocity(30)` (the simulation resets it to 10 % at each start; the pick script sets it every cycle).
- **Stop** = cancel of the current goal + Niryo `stop_command`. The arm decelerates for about 2–3 s (measured ≤ 0.05 rad after the
  command), then Niryo reports a collision; **Reset** clears the collision flag and the learning mode.

### 8.9 Real-robot code path
The real Ned2 sends a **compressed** camera stream (`/niryo_robot_vision/compressed_video_stream`) and its lens parameters
(`/niryo_robot_vision/camera_intrinsics`, distortion corrected with OpenCV). The real robot description has no camera frame, so the
camera pose is computed from `wrist_link` plus the fixed offset of the Niryo camera description (0.0385 m, yaw −90° + 10°).
This path was validated in simulation: vision error 0.7 mm, placement error 0.3 mm.

## 9. Main parameters

Engine (`app_station.py`, ROS private parameters): `_sim:=true|false`, `_cam:=raw|compressed`, `_camtopic:=…`, `_infotopic:=…`,
`_campose:=tf|wrist`, `_ir_active_low:=true|false`.

JSON commands on `/app/command`: `start`, `stop`, `reset`, `open`, `spawn {color}`, `set_wanted {colors}`, `set_cell {color, cell}`,
`set_speed {value}`, `set_mixed {value}`, `dry_run {cell, speed}`, `clear_grid`, `clear_counts`.
Example: `rostopic pub -1 /app/command std_msgs/String "data: '{\"cmd\": \"start\"}'"`.

Pick script (`belt_pick_real.py go [observe] [speed=N] [tspeed=N] [only=red,blue] [place=x,y,z] [carrygrid=Z] [dry=x,y,yaw]
[cam=raw|compressed] [camtopic=…] [infotopic=…] [campose=tf|wrist] [real]`).

## 10. Real robot

**Status: prepared and tested in simulation, not yet validated on the hardware.**

1. Ethernet cable between the robot (back panel) and the PC. Ned2 default address: `169.254.200.200`.
2. VirtualBox: Settings → Network → **Adapter 2** → *Bridged Adapter* → the PC's **Ethernet** card. In Ubuntu (the second card is
   usually `enp0s8`):
   ```bash
   nmcli connection add type ethernet ifname enp0s8 con-name niryo-direct ipv4.method manual \
       ipv4.addresses 169.254.200.10/16 ipv4.never-default yes ipv6.method ignore connection.autoconnect yes
   nmcli connection up niryo-direct && ping -c 3 169.254.200.200
   ```
3. In the app: **Real robot** → **Test connection** → **Connect** → **Start engine** → **Dry run at 10 %** first, then one cube.
4. To check on the real cell: IR sensor polarity (`_ir_active_low`), colour thresholds under the real lighting, camera offset
   (place a cube at a known position), conveyor direction.
5. Safety: someone at the **hardware emergency stop**, nobody in the robot workspace, start at 10 % speed.

## 11. Tests

```bash
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
python3 -u ~/niryo_vision_project/tests/run_all_tests.py         # full, about 30 min
python3 -u ~/niryo_vision_project/tests/run_all_tests.py --quick # without the 4-cube stack test
```
It starts the simulation if needed, opens the application, and checks: files, scene, GUI, engine start, camera relay, refused wrong
commands, dry run, pick of each colour, skipped colour, mixed stack, stack of 4 and next free cell, stop while lifting, reset,
clear grid / counters, real-style camera path, engine in real-robot mode. Report in `~/niryo_diag/test_report_<time>.txt`.

Last result (2026-12-14): **26 / 26 PASS** in 29 min; placement error ≤ 3.6 mm, tilt ≤ 0.4°, arm motion after stop ≤ 0.05 rad.

![Tests](docs/images/tests.png)

## 12. Troubleshooting

| Problem | Solution |
|---|---|
| `engine already running` | Close the app (answer *Yes* to stop the engine), or `pkill -f "niryo_vision_project/(station|app)/"`. |
| Buttons do nothing | The status line must show `engine: running`; press **Start engine**. |
| START refused | After STOP or ERROR, press **Reset** first. |
| Simulation slow | Normal in a VM (real-time factor about 0.4); one cycle takes about 2 min. |
| Desktop icon does not start | Right-click → *Allow Launching*; see `~/niryo_diag/app_gui_log.txt`. |
| Real robot not found | `ping 169.254.200.200`; check the cable, the Bridged adapter and the robot address. |

## 13. Limitations and safety

- `grasp_assist.py` is a simulation workaround only.
- The software STOP is a controlled deceleration of about 2–3 s; the **hardware emergency stop** is the real safety device.
- Colour thresholds and the camera offset must be checked under real conditions.
- The scripts expect the repository in `~/niryo_vision_project` and ned_ros in `~/catkin_ws_niryo`.

## 14. License

**PolyForm Noncommercial 1.0.0** (see `LICENSE`).
- Free for **education, research and personal** use, including changes and sharing, as long as the `Required Notice` line with the
  author's name is kept.
- **Any commercial use** requires the author's written permission: contact Sadok Lajmi on
  [LinkedIn](https://www.linkedin.com/in/sadok-lajmi-76747130a).

## 15. Author

**Sadok Lajmi** – Industrial Computer Engineering student, ENET'Com Sfax (Tunisia).
