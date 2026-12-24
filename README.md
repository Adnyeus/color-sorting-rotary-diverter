# Colour-Sorting Rotary Diverter

A single-joint robotic manipulator that sorts coloured blocks. A **JGA25-371 geared DC motor** with a quadrature encoder turns a balanced arm; a passive paddle under the arm tip carries a **TCS34725 colour sensor**. Each block placed at the infeed is classified as red, yellow or black, and the arm sweeps it along a circular arc to its bin, stopping short by the paddle-face offset so the block lands on the pad.

Course project for **Introduction to Robotics (MTS-417)**, DE-45 Mechatronics, NUST College of E&ME, Fall 2026. The joint, its identified plant and the PIDF gains come from our earlier project, [robotic-arm-joint-control](https://github.com/Adnyeus/robotic-arm-joint-control).

<p align="center">
  <img src="figures/photos/rig.jpg" width="49%" alt="The rig: balanced arm on the motor bracket, Arduino Uno, L298N driver and battery pack">
  <img src="figures/hw_binA_ff.png" width="49%" alt="Logged hardware tracking for bin A: no feedforward, plant feedforward, and feedforward with 1.3 V Coulomb compensation">
</p>
<p align="center">
  <img src="figures/gazebo_demo_frames.jpg" width="98%" alt="Gazebo Sim: red block swept to bin A, yellow being swept to bin B, all three blocks sorted">
</p>

**Contents:** [Results](#results-at-a-glance) · [Repository layout](#repository-layout) · [How it works](#how-it-works) · [Firmware](#firmware) · [ROS 2 and Gazebo](#ros-2-and-gazebo) · [Analysis scripts](#analysis-scripts) · [Presentation](#presentation) · [Team](#team)

---

## Results at a glance

| | Value |
|---|---|
| Workspace | 0° to −90° (tool point on a 0.120 m quarter circle) |
| Bins (pad angle → joint command) | A, red: −90° → −84.35° · B, yellow: −50° → −44.35° · C, black: −30° → −24.35° |
| Paddle-face offset δ | 5.65° (22 mm block, 3 mm blade, 127 mm pad radius) |
| Block-slip limit μg/r | 23.2 rad/s² · largest planned at T = 0.8 s: 13.8 rad/s² (59 %) |
| Simulated peak error, FF, V<sub>C</sub> = 0 / 1.3 V | ≈ 71 mrad / 4–5 mrad |
| Measured peak error, FF, V<sub>C</sub> = 0 / 1.3 V | 103–160 mrad / 66–74 mrad |
| Stopping error on the rig (every sort move at T = 0.8 s) | −6.8 to +3.6 mm at the pad |
| Automatic sorting | 25 blocks sorted by colour, 2 unknown readings rejected |
| Logged hardware moves | 73 |

Main finding: the model gets the shape of the tracking error right but underestimates its size. Stiction, not the trajectory profile, sets the error, and the 1.3 V Coulomb feedforward over-compensates the real friction (it halves the peak error but leaves the arm 2–7 mm past its command).

The full write-up is in **[`report/ITR_Project_Report.pdf`](report/ITR_Project_Report.pdf)**.

---

## Repository layout

```
color-sorting-rotary-diverter/
├── report/              Final project report (PDF)
├── firmware/            Arduino Uno sketches (one folder per sketch)
│   ├── itr_diverter/            Sorting firmware used for every logged run (report Appendix A)
│   ├── itr_diverter_autocal/    Same firmware plus an in-place colour auto-calibration (not yet tested on the rig)
│   └── tcs34725_calibrate/      Standalone sensor calibration: prints thresholds to paste into itr_diverter
├── ros2/
│   ├── itr_project_model/       ROS 2 Lyrical package: URDF, meshes, RViz config, launch files, worlds, sweep node
│   └── RUN_ORDER.md             Build and run steps
├── analysis/            Python: firmware-loop simulation, log parser, statistics and report figures
├── data/logs/           Raw serial logs from the two hardware sessions
├── figures/             Report figures; photos/ has rig, CAD, RViz and Gazebo images
└── presentation/        Interactive web deck (open index.html)
```

---

## How it works

**Kinematics.** Frames follow the exported URDF (z up). One DH row (θ, d = 0.088 m, a = 0.120 m, α = 0) plus a fixed tool row (d = −0.088 m) give the tool position x = L cos θ, y = L sin θ with L = 0.120 m. The Jacobian [−L sin θ, L cos θ] has norm L, so there is no singularity. For the task, the block centre must reach the pad, so the IK stops the paddle δ = asin((s/2 + t/2)/r) short: θ* = φ + δ when sweeping towards negative angles. The URDF joint angle is the negative of the firmware angle.

**Trajectories.** Trapezoidal (⅓ blends), cubic and quintic profiles, θ(t) = θ₀ + Δθ·s(t/T). The quintic is the only one with zero acceleration at both ends; the trapezoid has the lowest peak acceleration. The firmware warns when a planned move would exceed the block-slip limit.

**Control.** Identified plant G(s) = 8.009 / [s(s + 2.4465)] with Coulomb friction T<sub>c</sub> = 0.0315 N·m. PIDF (Kp 15.08, Ki 25, Kd 2.05, Tf 0.030 s) at 2 ms with a ±12 V clamp and clamping anti-windup, plus feedforward u<sub>ff</sub> = (α<sub>r</sub> + 2.4465 ω<sub>r</sub>)/8.009 + V<sub>C</sub> sgn(ω<sub>r</sub>).

**Colour.** The TCS34725 (154 ms, 1× gain) is read only while the arm is still. The decision uses G/R and B/R ratios, so it barely depends on brightness: R < 58 is black (or the empty pad if both ratios are high), G/R > 0.48 with B/R < 0.40 is yellow, G/R < 0.48 is red, and anything else is unknown and not sorted. A block is sorted after three matching readings, and the next one is accepted only after the empty pad has been seen again.

---

## Firmware

| Sketch | Purpose | Baud |
|---|---|---|
| `itr_diverter` | Sorting firmware: IK, trajectories, PIDF + feedforward, colour sorting, CSV logging | 250000 |
| `itr_diverter_autocal` | `itr_diverter` plus a `cal` command that learns the colour classes and stores them in EEPROM. Untested on hardware | 250000 |
| `tcs34725_calibrate` | Captures the empty pad and each block (30 readings each), prints the five thresholds to paste into `itr_diverter`, live test mode | 115200 |

**Wiring:** encoder A → D2, encoder B → D4, L298N IN3 → D9, IN4 → D10 (ENB jumper on, common ground), TCS34725 SDA → A4, SCL → A5, VIN → 5 V.

**Demo:** put the arm on the 0° mark, then send `z`, `h`, `o` in the Serial Monitor (line ending "Newline"). Place a block in front of the paddle; after three matching readings the arm sorts it and returns home.

| Command | Action |
|---|---|
| `z` / `h` | Zero the angle at the 0° mark / hold home |
| `o` | Automatic colour sorting on/off |
| `a` `b` `c` / `p<deg>` | Sort one block to bin A, B, C / to any pad angle |
| `1` `2` `3` / `t<sec>` | Trapezoid, cubic, quintic / move time (0.2–3.0 s) |
| `f` / `v<volts>` | Feedforward on/off / Coulomb feedforward V<sub>C</sub> |
| `k` / `r` / `l` | Read colour once / stream colour readings / CSV log on/off |
| `s` | Stop: motor off, cancel everything |

Log lines during motion are `t_ms,ref_rad,theta_rad,u_V,ff_V`; lines starting with `#` are messages, including `# end of move` and `# after dwell` metrics.

---

## ROS 2 and Gazebo

The package `itr_project_model` (ROS 2 Lyrical) holds the SolidWorks-exported URDF with identified joint damping and friction, a hand-added `tool0` frame, STL meshes, an RViz configuration, two launch files and two Gazebo worlds.

```bash
mkdir -p ~/ros2_ws/src && cp -r ros2/itr_project_model ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select itr_project_model && source install/setup.bash
ros2 launch itr_project_model display.launch.py      # RViz2 with the joint slider
ros2 launch itr_project_model sweep_demo.launch.py   # Gazebo sorting demo
```

`sweep_demo.launch.py` spawns `ITR_projectModel_gazebo.urdf` (fixed world joint, box collisions, a JointPositionController on `/arm_cmd` capped at 0.5 rad/s) and runs `sweep_sequence.py`, which spawns each block and sweeps it to 90°, 50° or 30°. The demo checks the sequence, joint direction and paddle–block contact; it does not yet use the IK offset or the quintic profile (next step: gz_ros2_control with a JointTrajectoryController). Full steps are in [`ros2/RUN_ORDER.md`](ros2/RUN_ORDER.md).

---

## Analysis scripts

Requires Python 3 with `numpy` and `matplotlib` (`pip install -r analysis/requirements.txt`). Run from the `analysis/` folder; outputs go to `analysis/out/`.

| Script | What it does |
|---|---|
| `firmware_sim.py` | Simulates the full firmware loop (identified plant with stiction, encoder quantisation, 2 ms sampling, ±12 V clamp, PIDF, anti-windup, feedforward, trajectories) for every case in Table 11; saves `sim.pkl` |
| `parse_logs.py` | Splits the serial logs in `data/logs/` into moves with their samples and metrics |
| `log_stats.py` | Hardware statistics behind Tables 12–14; saves `stats.json` |
| `plot_hardware.py` | Figure 14: logged bin A tracking with and without feedforward |
| `plot_geometry.py` | Figures 5 and 7: workspace with the IK result, and planned trajectories (run `firmware_sim.py` first) |

The logs: `session1_auto_sort_and_move_time.txt` (automatic sorting, queue runs and move times 0.2–3 s) and `session2_bin_{A,C}_profiles_ff.txt` (three runs each of trapezoid, cubic, quintic, no feedforward and V<sub>C</sub> = 1.3 V).

---

## Presentation

`presentation/index.html` is an interactive 13-slide deck: a live top view of the sorter, a frames and DH viewer, an IK sorting simulator, a colour-decision map, a trajectory explorer against the slip limit, a replay of the logged hardware runs, and the Gazebo and hardware videos. Keep `data.json`, `fonts/`, `img/` and `media/` beside it and serve the folder (for example `python -m http.server` inside `presentation/`) so the log replay can load its data. Keys: ← / → to move, **N** for speaker notes, **F** for fullscreen.

---

## Team

**Syndicate C, DE-45 Mechatronics Engineering**

- Ebad Naeem
- Farhan Shahid
- Khadija Siddiqui
- Khizer Kashif

Submitted to **LE Rayan Amir**, Department of Mechatronics Engineering, NUST College of E&ME.
