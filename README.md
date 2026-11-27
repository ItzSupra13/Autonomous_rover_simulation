<div align="center">

# A.R.E.S. ENDURANCE
### Autonomous Rover Navigation in Simulated Planetary Terrain

**Behaviour-based goal pursuit · reactive hazard avoidance · visual sample acquisition**

<img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python 3.12">
<img src="https://img.shields.io/badge/CoppeliaSim-Edu-2C3E50" alt="CoppeliaSim Edu">
<img src="https://img.shields.io/badge/OpenCV-4.x-5C3EE8?logo=opencv&logoColor=white" alt="OpenCV">
<img src="https://img.shields.io/badge/NumPy-SciPy-013243?logo=numpy&logoColor=white" alt="NumPy and SciPy">
<img src="https://img.shields.io/badge/A.R.E.S.-2025-8E44AD" alt="ARES 2025">

<br>

*Software portfolio submitted for a research fellowship in robotics*

</div>

---

> **Scope of this repository.** This is the complete software stack I designed and implemented for **Team Endurance** at **A.R.E.S. 2025** (Advanced Rover Exploration & Simulation, NSSC 2025, IIT Kharagpur). It covers the driver layer, motion primitives, navigation and obstacle-avoidance controllers, fault recovery, occupancy mapping, vision-guided sample search, and the experiment logging used to evaluate every run. The notebook code is unchanged from the submitted work; this README documents it.

## Abstract

This work presents a behaviour-based navigation stack for a simulated planetary rover operating in unmapped, unstructured terrain. The rover is driven through CoppeliaSim Edu's ZMQ Remote API by a layered Python controller: a joint-level driver, kinematic motion primitives, a heading-pursuit behaviour, a distance-weighted reactive avoidance behaviour, and a progress monitor that triggers autonomous stall recovery. Proprioceptive pose, three forward-facing proximity sensors, and a monocular colour camera are combined in a shared world-frame representation, from which a 2D occupancy grid is built. Two complete out-and-back missions are logged and evaluated quantitatively; a third environment validates the vision pipeline for sample search and approach, while manipulator integration remains blocked by an upstream CAD-import limitation. The design deliberately favours reactive, local decision-making over pre-mapped global planning, matching the sensing uncertainty of planetary exploration.

<div align="center">
  <img src="Assets/Env1/output_env1_2d.png" width="48%" alt="Environment 1 trajectory">
  <img src="Assets/Env2/output_env2_2d.png" width="48%" alt="Environment 2 trajectory">
  <br>
  <sub><b>Left:</b> Env 1 — open terrain, custom rover. &nbsp; <b>Right:</b> Env 2 — cluttered terrain, Summit XL. Both trajectories are coloured by elapsed time and show a complete out-and-back mission.</sub>
</div>

---

## At a glance

| Environment | Platform | Core contribution | Outcome |
|---|---|---|---|
| **01 · Open terrain** | `/Endurance`, 4-wheel differential | Goal pursuit, stall detection, autonomous recovery | Round trip complete · **51.3 m** in **86 s**; target acquired to **0.04 m** |
| **02 · Cluttered terrain** | `/RobotnikSummitXL`, skid-steer | Reactive avoidance, sensor-to-world mapping, occupancy grid | Round trip complete · **54.6 m** in **185 s**; target acquired to **0.59 m** |
| **03 · Vision** | Summit XL + monocular camera | HSV target search, contour servoing, arm/gripper API | Sample detected, tracked and approached; pick-and-place blocked upstream |

## Context and contribution

| | |
|---|---|
| **Programme** | A.R.E.S. 2025 — Advanced Rover Exploration & Simulation, NSSC 2025, IIT Kharagpur |
| **Team** | Endurance |
| **Software author** | Supratim Chakraborty — driver layer, control, navigation, perception, mapping, logging, evaluation |
| **Stack** | Python 3.12 · CoppeliaSim Edu (ZMQ Remote API 2.0.4) · NumPy · SciPy · OpenCV · Matplotlib |
| **Scale** | 3 notebooks · ≈1,650 lines of control code · 3 scenes · 2 logged round-trip missions |

The rover itself — chassis, tri-star wheel modules, manipulators, electronics — was a team design. My contribution was the entire simulation and autonomy stack: translating the mission requirements into a working controller, building the sensing and mapping pipeline, and producing the quantitative evidence that the rover could complete its mission.

## System architecture

The stack is organised as a strict hierarchy. Higher layers never touch a joint directly; every command passes through the same differential-drive mixer, and every layer can be run and tested in isolation.

```mermaid
flowchart TB
    subgraph PER["Perception"]
        direction LR
        PX["3 × proximity<br/>front · front-left · front-right"]
        VIS["Monocular vision sensor"]
        ODO["Base pose + yaw"]
    end

    subgraph MAP["Mapping"]
        TF["Sensor hit point<br/>to world frame"]
        OG["Occupancy grid<br/>20 × 20 m · 0.1 m/cell<br/>0.3 m inflation"]
    end

    subgraph BEH["Behaviours"]
        PUR["Goal pursuit<br/>heading error + distance"]
        AV["Reactive avoidance<br/>distance-weighted steering"]
        SRCH["Visual search<br/>scan → lock → approach"]
        REC["Stall recovery<br/>reverse burst + pivot"]
    end

    subgraph CTRL["Control"]
        MIX["Differential mixer<br/>v_left = v − ω<br/>v_right = v + ω"]
        PRIM["Motion primitives<br/>rotate · drive · stop"]
    end

    subgraph PLANT["Plant"]
        J["4 wheel joints<br/>velocity targets"]
        SIM["CoppeliaSim Edu<br/>physics + sensors"]
    end

    PX --> TF --> OG
    PX --> AV
    VIS --> SRCH
    ODO --> PUR
    ODO --> REC
    PUR --> MIX
    AV --> MIX
    SRCH --> MIX
    MIX --> PRIM --> J --> SIM
    SIM --> ODO
    SIM --> PX
    SIM --> VIS
    OG --> LOG["CSV log + 2D/3D plots"]
    SIM --> LOG
```

| Layer | Responsibility | Key functions |
|---|---|---|
| **Driver** | Joint-level actuation, with mirrored right-wheel axes | `set_wheel_velocities`, `set_wheel_speeds`, `set_all_wheels`, `stop_wheels` |
| **Primitives** | Timed and closed-loop in-place rotation | `rotate_in_place`, `rotate_left`, `rotate_right` |
| **State** | World pose, yaw, and angle wrapping | `get_base_position`, `get_base_yaw`, `get_world_pose`, `angle_diff` |
| **Perception** | Proximity hits → world points; camera → sample bearing | `read_proximity_world`, `read_all_sensors_world_raw`, `filter_color` |
| **Mapping** | Occupancy grid with obstacle inflation | `build_occupancy_grid` |
| **Behaviour** | Pursuit, avoidance, search, recovery | `goto_point_recover`, `goto_point_dynamic`, `obstacle_avoidance_diff`, `track_color_block`, `perform_stuck_recovery` |
| **Instrumentation** | Time-stamped logging and trajectory plots | `log_current_position`, CSV writer, 2D/3D Matplotlib renderers |

## The control stack

### 1 · Driver layer

The lowest layer exposes the four wheel joints as a single differential drive. Right-hand joints are mounted mirrored, so their velocity signs are inverted at the driver boundary — an implementation detail that is hidden from every higher layer.

```python
def set_wheel_speeds(lin_speed, ang_speed):
    v_left  = lin_speed - ang_speed
    v_right = lin_speed + ang_speed
    sim.setJointTargetVelocity(wheel_handles[0],  v_left)   # front-left
    sim.setJointTargetVelocity(wheel_handles[1], -v_right)  # front-right (mirrored)
    sim.setJointTargetVelocity(wheel_handles[2],  v_left)   # rear-left
    sim.setJointTargetVelocity(wheel_handles[3], -v_right)  # rear-right (mirrored)
```

Commands are wheel **joint velocities in rad/s**, not body velocities. All controller gains below are expressed in those units.

### 2 · Goal pursuit

Both navigation notebooks share the same geometric core. The bearing to the target is compared with the current yaw, wrapped to [−π, π], and used as the error signal:

$$
e_\theta = \operatorname{wrap}\!\left(\operatorname{atan2}(y_t-y,\;x_t-x) - \psi\right)
$$

- If `|eθ| > 0.38 rad`, the rover stops and rotates in place toward the target.
- Otherwise it drives forward while steering proportionally to `eθ` (`ω = 2·eθ`), producing smooth arc corrections.
- The loop terminates when the Euclidean range drops below a per-leg tolerance, then repeats with start and target swapped.

Env 1 uses a coarser variant (`goto_point_recover`) that acts in 0.1 s bursts and uses a 0.5 rad alignment threshold. This discretisation keeps behaviour predictable on the undulating mesh at the cost of a slightly wider path.

### 3 · Reactive avoidance

Env 2 and Env 3 read three cone proximity sensors at ±45° and 0°. Each reading is converted to a normalised urgency weight, with the frontal sensor biased ×1.6:

$$
w_i = \operatorname{clip}\!\left(\frac{d_\text{max}-d_i}{d_\text{max}},\,0,\,1\right),
\qquad
\omega^\star = -\kappa\,\frac{\sum_i \theta_i\,w_i}{\sum_i w_i}
$$

The steering command is then rate-limited and exponentially smoothed, so sensor noise never reaches the wheels as a step input:

$$
\Delta\omega \le \dot{\omega}_\text{max}\,\Delta t,
\qquad
\omega_k = (1-\alpha)\,\omega_{k-1} + \alpha\,\omega^\star,
\qquad
\alpha = \frac{\Delta t}{\tau + \Delta t}
$$

Forward speed falls in proportion to frontal urgency. When two or more sensors are triggered at close range the controller drops to a minimum crawl and pivots out; when both side sensors fire with a clear front, steering is deliberately damped to avoid oscillation in narrow gaps.

### 4 · Fault recovery

Every control loop monitors actual displacement over a sliding window rather than trusting the command. If progress falls below threshold (Env 1: 2 cm in 1.5 s; Env 2: 5 cm in 1.2 s), the rover:

1. stops and reverses with an alternating left/right burst to unseat itself;
2. recomputes the bearing to the goal and pivots toward it;
3. resets the progress window and resumes pursuit.

This is the same fault-protection pattern used on flight rovers: detect the absence of motion, execute a bounded recovery, and never let a stall end the mission.

### 5 · Mapping

Proximity hits arrive in the sensor frame. A composed rotation matrix (`Rz·Ry·Rx`) transforms each detected point into the world frame, and points are rasterised into a 20 × 20 m grid at 0.1 m resolution:

$$
c_x = \left\lfloor \frac{x-x_0}{r} \right\rfloor,
\qquad
c_y = \left\lfloor \frac{y-y_0}{r} \right\rfloor
$$

Obstacles are inflated by 0.3 m (three cells) using `scipy.ndimage.binary_dilation`, with a pure-NumPy dilation fallback when SciPy is unavailable. The module is validated as a standalone stage and is **not yet closed into the control loop** — the controllers remain reactive by design.

### 6 · Vision and sample search

Env 3 adds a monocular vision sensor. Frames are reshaped from the CoppeliaSim buffer, converted RGB → BGR, and mirrored to match the rendered view. A cyan sample is isolated in HSV space, the largest contour above a noise floor is taken, and its bounding-box centroid provides the bearing error:

$$
\omega = k_p\,(128 - c_x),
\qquad
\text{stop when } A_\text{contour} > A_\text{stop}
$$

When no target is visible the rover rotates in place at a fixed rate, sweeping the camera across the scene until the sample enters the field of view — a simple, robust visual search behaviour. A generic colour sampler (mean HSV, object size) and an HSV background-exclusion test are also defined as helpers.

The notebook also defines a manipulator API (five joint targets, gripper open/close, object attachment by re-parenting). It is scaffolding only: the arm was never present in the simulated scene, so it was never executed.

## Missions

### Environment 1 — Open terrain, custom rover

**Scene** `Assets/Env1/ENV1.ttt` · **Notebook** `ares_env1.ipynb`

The rover starts at (9.33, −9.35), crosses an undulating rock field to a sample at (−6.85, 6.68), and returns. The run uses the discrete `goto_point_recover` controller at 12 rad/s forward and 8 rad/s rotation, with a 0.10 m arrival tolerance outbound and 0.50 m on return. Terrain contact is visible in the base altitude, which varies between 0.70 m and 1.33 m.

**Result.** Reached the sample to **0.04 m**, returned to within **0.39 m** of the start. 427 samples over 86.0 s, 51.3 m travelled. The 12% overhead over the 45.7 m straight-line round trip is the cost of turning and terrain following; no stall event occurred on this run.

<p align="center">
  <img src="Assets/Env1/output_env1_2d.png" width="47%" alt="Env 1 2D path">
  <img src="Assets/Env1/output_env1_3d.png" width="47%" alt="Env 1 3D path">
</p>

**Runthrough.** [env1_final_sim_is_2x.mp4](Assets/Env1/env1_final_sim_is_2x.mp4) (42.7 MB, 2× playback) · [path log](Assets/Env1/rover_path_env1.csv)

### Environment 2 — Cluttered terrain, reactive avoidance

**Scene** `Assets/Env2/ENV2.ttt` · **Notebook** `ares_env2.ipynb`

A denser obstacle field, navigated by `goto_point_dynamic` with the full avoidance stack enabled. The controller runs at roughly 5–10 Hz with 0.1–0.2 s actuation steps. Avoidance is capped at 1.8 rad/s with a 1.6 steering gain, 2.0 m sensor horizon, 0.12 s smoothing constant and 3.5 rad/s² angular acceleration limit.

**Result.** Reached the target to **0.59 m** (tolerance 1.0 m) and returned to within **0.84 m** of the start. 522 samples over 185.4 s, 54.6 m travelled — 19% over the straight-line round trip. Mean ground speed drops to 0.29 m/s, consistent with repeated avoidance detours and two recovery events, while the mission still completes autonomously.

<p align="center">
  <img src="Assets/Env2/output_env2_2d.png" width="47%" alt="Env 2 2D path">
  <img src="Assets/Env2/output_env2_3d.png" width="47%" alt="Env 2 3D path">
</p>

**Runthrough.** [env2_final.mp4](Assets/Env2/env2_final.mp4) (173.6 MB) · [path log](Assets/Env2/rover_path_env2.csv)

### Environment 3 — Vision-guided sample search

**Scene** `Assets/Env3/ENV3.ttt` · **Notebook** `ares_env3.ipynb`

The vision pipeline was validated in the Env 3 scene using the Summit XL platform and the `/visionSensor` camera. In the recorded run the rover scans until the cyan block appears, then servos toward it; the detected contour area grows from 240 px to 2,089 px, crossing the 1,900 px stop threshold, and the rover halts with the sample in front of it.

**Runthrough.** [env3_can_sense_blocks.mp4](Assets/Env3/env3_can_sense_blocks.mp4) (3.3 MB)

**Status.** Full sample acquisition was not completed. The hardware team's SolidWorks rover could not be imported into CoppeliaSim because the URDF pipeline was unsupported, so the manipulator never existed in the scene. The notebook's final mission cell reuses the Env 2 navigation loop verbatim and writes `rover_path_env2.csv`; no separate Env 3 trajectory log exists. The contribution of this environment is the validated perception and search layer, not a pick-and-place result.

## Results

| Metric | Env 1 | Env 2 | Env 3 |
|---|---:|---:|---:|
| Log samples | 427 | 522 | — |
| Mission time | 86.0 s | 185.4 s | — |
| Path length | 51.3 m | 54.6 m | — |
| Straight-line round trip | 45.7 m | 45.7 m | — |
| Detour overhead | +12% | +19% | — |
| Closest approach to target | **0.04 m** (tol 0.10) | **0.59 m** (tol 1.00) | — |
| Return-to-start residual | **0.39 m** (tol 0.50) | **0.84 m** (tol 1.00) | — |
| Base altitude range | 0.70–1.33 m | 0.72–1.27 m | — |
| Mean ground speed | 0.60 m/s | 0.29 m/s | — |
| Vision lock | — | — | 2,089 px at stop |

Metrics are computed directly from the archived CSV logs (`x, y, z, t`). Path length is the sum of consecutive XY displacements; mean ground speed is path length divided by logged mission time.

## Reproducing the runs

**Requirements.** CoppeliaSim Edu 4.x with the ZMQ Remote API enabled (default), Python 3.12, and:

```bash
pip install coppeliasim-zmqremoteapi-client numpy scipy matplotlib opencv-python
```

**Steps.**

1. Clone with Git LFS (the runthrough videos are LFS objects):
   ```bash
   git lfs install
   git clone https://github.com/ItzSupra13/Autonomous_rover_simulation.git
   ```
2. Launch CoppeliaSim and open the scene for the environment you want to run, e.g. `Assets/Env1/ENV1.ttt`. Leave the simulation **stopped** — the notebook starts and stops it explicitly.
3. Open the matching notebook. In the setup cell, update the hard-coded client path (`sys.path.append(r"D:\CoppeliaRobotics\...")`) to your installation, or remove it if the package is installed in the active environment.
4. Run all cells top to bottom. The final cell executes the mission, writes `rover_path_envN.csv` into the notebook's working directory, and renders the 2D and 3D trajectory plots inline.
5. To refresh the archived artifacts, copy the new CSV and plots into `Assets/EnvN/`.

> **Note.** The notebooks were authored on Windows and use `!pip install` in the first cell; on Linux/macOS install the client in the environment before launching Jupyter. A short 3-second start/stop check runs during setup to confirm the API connection.

## Repository layout

```
.
├── ares_env1.ipynb                  # open terrain: pursuit + recovery
├── ares_env2.ipynb                  # cluttered terrain: avoidance + mapping
├── ares_env3.ipynb                  # vision: search, servoing, arm API
├── Assets/
│   ├── Env1/
│   │   ├── ENV1.ttt                 # CoppeliaSim scene
│   │   ├── env1_final_sim_is_2x.mp4 # runthrough (LFS)
│   │   ├── rover_path_env1.csv      # x, y, z, t log
│   │   ├── output_env1_2d.png
│   │   └── output_env1_3d.png
│   ├── Env2/
│   │   ├── ENV2.ttt
│   │   ├── env2_final.mp4
│   │   ├── rover_path_env2.csv
│   │   ├── output_env2_2d.png
│   │   └── output_env2_3d.png
│   └── Env3/
│       ├── ENV3.ttt
│       ├── env3_can_sense_blocks.mp4
│       └── readme.txt               # import-blocker note
├── ARES_Endurance_Report.pdf        # team design report
├── ARES_Endurance_Presentation.pptx.pdf
├── report.md
└── README.md
```

## Limitations and next steps

- **Reactive, not global.** There is no A*/D* planner in the executed pipeline. This is a deliberate design choice for unknown terrain; the cost is non-optimal paths and susceptibility to concave traps.
- **Mapping is open-loop.** The occupancy grid is a validated standalone stage, not yet consumed by the controller. Closing that loop — accumulate hits over time and plan on the inflated grid — is the natural next step.
- **No LiDAR or depth.** The three-sensor array is sufficient for frontal avoidance but leaves lateral blind spots and a short forward horizon.
- **Tuned by hand, per environment.** Gains were selected empirically; no automated calibration or sensitivity analysis was performed.
- **Manipulation unvalidated.** The arm and gripper helpers were never executed because the URDF import blocker removed the arm from the scene.
- **Simulation only.** No hardware-in-the-loop trials; wheel slip and sensor noise are whatever CoppeliaSim models, not measured hardware characteristics.

## Why this work is research-relevant

1. **Behaviour-based autonomy under uncertainty.** The stack demonstrates a complete perceive–decide–act loop with no prior map, which is the operating regime of planetary exploration.
2. **Fault tolerance as a first-class behaviour.** Stall detection and bounded recovery are implemented at the control layer rather than left to an operator.
3. **Quantitative, reproducible evaluation.** Every run produces a time-stamped trajectory log from which accuracy, path efficiency and speed are computed — not just a video.
4. **Honest boundaries.** The mapping, vision and manipulation components are reported at their true level of integration, with the upstream blocker documented rather than hidden.

## Author

**Supratim Chakraborty** — software, control and simulation.
Team Endurance, A.R.E.S. 2025 (NSSC 2025, IIT Kharagpur).

Hardware design, electronics and mission report: the Endurance team (R. Sarkar, R. Mondal, S. Saha).

## Citation

```bibtex
@misc{chakraborty2025endurance,
  author       = {Chakraborty, Supratim},
  title        = {A.R.E.S. Endurance: Autonomous Rover Navigation in Simulated Planetary Terrain},
  year         = {2025},
  howpublished = {Software portfolio, Team Endurance, A.R.E.S. 2025},
  url          = {https://github.com/ItzSupra13/Autonomous_rover_simulation}
}
```

<div align="center">
<sub>Built with Python, CoppeliaSim Edu and a great deal of patience on uneven ground.</sub>
</div>
