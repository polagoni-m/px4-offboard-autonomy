# px4-offboard-autonomy

[![CI](https://github.com/polagoni-m/px4-offboard-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/polagoni-m/px4-offboard-autonomy/actions/workflows/ci.yml)

A ROS 2 (C++17) offboard autonomy stack for a PX4 quadrotor: a lifecycle node that arms, takes off, flies a minimum-snap waypoint mission around obstacles and lands, with a linear MPC (OSQP) compared against PX4's own position controller over repeated PX4 SITL + Gazebo Harmonic runs, plus failsafe handling for link loss, position-estimate loss and geofence breaches.

![Demo: MPC vs position-only baseline, seed 1](results/demo.gif)

*Rendered from recorded SITL state with matplotlib (Gazebo runs headless). Red: MPC; grey: PX4 position controller with position-only setpoints; dashed: minimum-snap reference.*

Everything here runs in simulation only (PX4 SITL + Gazebo Harmonic). Nothing has been flown on hardware.

## Results

15 nominal missions (3 controllers × seeds 1–5) and 3 fault scenarios, each in a fresh PX4 SITL + Gazebo instance. Mean ± std over seeds. Source: [`results/metrics_by_controller.md`](results/metrics_by_controller.md), per-run numbers in [`results/runs_summary.csv`](results/runs_summary.csv).

**Tracking during the 6-waypoint mission** (30.6 s minimum-snap trajectory, peak 2.5 m/s):

| Controller | Runs completed | Mission RMSE [m] | Max error [m] | RMSE xy / z [m] |
|---|---|---|---|---|
| PX4 position controller, position-only setpoints (`baseline_pos`) | 5/5 | 1.584 ± 0.007 | 2.566 ± 0.019 | 1.573 / 0.189 |
| PX4 position controller + velocity/acceleration feed-forward (`baseline_ff`) | 5/5 | 0.149 ± 0.006 | 0.301 ± 0.012 | 0.140 / 0.052 |
| Linear MPC → velocity setpoints (`mpc`) | 5/5 | **0.054 ± 0.001** | **0.222 ± 0.011** | 0.042 / 0.034 |

![Tracking error](results/plots/tracking_error_vs_time.png)

The MPC cuts mission RMSE by 64 % relative to the feed-forward baseline. Arm-to-disarm time is 45.6–45.7 s for all three, because the reference trajectory, not the controller, sets the pace. The position-only baseline follows the path's shape (see [`trajectory_topdown.png`](results/plots/trajectory_topdown.png)) but trails it by up to 2.6 m, because PX4's P position loop needs error to produce speed.

During **takeoff**, the MPC does worse than the baselines (takeoff RMSE 1.09 m vs 0.70 m for `baseline_ff`, from `takeoff_rmse_m` in [`metrics_by_controller.csv`](results/metrics_by_controller.csv)). The vehicle sits on the ground for about 3 s after the takeoff reference starts. The MPC's rate constraint `|u − v| ≤ τ·a_max` then holds its command at 0.89 m/s against a measured velocity of zero, so it leaves the ground roughly 0.8 s after `baseline_ff` (seed-1 logs). See [Next steps](#next-steps).

**Timing** (SIL on a laptop under WSL2, see [Limitations](#limitations)):

| | baseline_pos | baseline_ff | mpc |
|---|---|---|---|
| Setpoint stream rate [Hz] | 50.00 | 50.00 | 50.00 |
| Setpoint period std / largest gap [ms] | 0.27 / 22.5 | 0.25 / 22.2 | 0.25 / 22.0 |
| `vehicle_local_position` latency, median / p99 [ms] | 4.08 / 7.31 | 4.16 / 7.78 | 4.25 / 7.84 |
| Runs with usable time sync for that latency | 5/5 | 4/5 | 5/5 |
| Latency samples excluded (time-sync re-convergence) | 32 % | 35 % | 29 % |
| `VehicleCommand` → `VehicleCommandAck` round trip, median [ms] | 11.6 | 8.4 | 9.4 |
| MPC solve time mean / p99 [ms] (3 axis QPs per tick) | – | – | 0.094 / 0.168 |

The MPC solved 100 % of its QPs in every run (`mpc_solved_fraction` in `runs_summary.csv`).

**Failsafes** (MPC, seed 1; source: [`results/failsafe_summary.md`](results/failsafe_summary.md), [`failsafe_timelines.png`](results/plots/failsafe_timelines.png)):

| Scenario | Injected fault | Node reaction | PX4 mode after | Delay to PX4 mode change | Landed + disarmed after fault |
|---|---|---|---|---|---|
| Data-link loss | node stops publishing setpoints 8.0 s into the mission | MISSION → PX4_FAILSAFE (stops commanding) | AUTO_LAND | 1.05 s (PX4 `COM_OF_LOSS_T` = 1 s) | 9.75 s |
| Position-estimate loss | node stops receiving `vehicle_local_position` 8.0 s into the mission | MISSION → FAILSAFE_LAND after 0.48 s (0.5 s staleness limit) | AUTO_LAND | 0.50 s | 9.52 s |
| Geofence | fence shrunk to x ≤ 9 m, mission pre-check disabled | MISSION → FAILSAFE_LAND on predicted breach | AUTO_LAND | 0.03 s | 8.14 s |

In the geofence run, the vehicle's farthest point was x = 9.32 m (the fence plus 0.32 m of overshoot while braking from mission speed). All three runs end in the controller state `ABORTED`, which means "the vehicle disarmed before the mission completed".

**Integration test** (`launch_testing`, headless SITL: takeoff to 2.5 m, hover 5 s, land): passes natively in 35 s ([`results/sitl_integration_test.txt`](results/sitl_integration_test.txt)). It also passes inside the Docker image ([`results/docker_smoke_test.txt`](results/docker_smoke_test.txt)). That image is 4.27 GB on disk (935 MB compressed) and takes 36 min to build from a cold cache with 4 compile jobs.

**Independent rerun.** All 15 nominal runs and the 3 fault scenarios were flown again from a fresh clone ([`results/verification_rerun/`](results/verification_rerun/)). Tracking reproduced: mission RMSE 1.586 ± 0.014 / 0.154 ± 0.007 / 0.055 ± 0.001 m, the same ranking, and all 15 runs completed. The failsafe delays reproduced within 0.03 s. Timing did not reproduce as cleanly, because another heavy workload shared the laptop during that rerun. Setpoint period std rose to 0.37–1.89 ms, one MPC run had a single 334 ms gap, the latency median was 4.5–6.4 ms with p99 18–20 ms, and 3 of 15 runs were withheld for time sync. The timing figures above therefore describe an otherwise idle host, and they change with host load.

## Architecture

```mermaid
flowchart LR
  subgraph SIM["Simulation (headless)"]
    GZ["Gazebo Harmonic<br/>obstacle_course.sdf<br/>x500 model"]
    PX4["PX4 v1.16.2 SITL<br/>ekf2 · commander · mc_pos_control<br/>uxrce_dds_client"]
    GZ <-- gz_bridge --> PX4
  end
  AGENT["Micro XRCE-DDS Agent v2.4.3<br/>UDP 8888"]
  PX4 <-- "XRCE (UDP)" --> AGENT

  subgraph NODE["offboard_controller (rclcpp_lifecycle, SingleThreadedExecutor)"]
    SM["MissionStateMachine<br/>preflight → offboard → arm → takeoff<br/>→ mission → land · failsafes"]
    TRAJ["PolynomialTrajectory<br/>min-snap, v/a limits"]
    GEO["Geofence + obstacle<br/>clearance check"]
    CTRL{"controller"}
    MPC["Linear MPC<br/>OSQP, N=20, dt=0.1 s"]
    SM --> TRAJ --> CTRL
    GEO --> SM
    CTRL --> MPC
  end
  AGENT -- "/fmu/out/* (DDS)" --> NODE
  NODE -- "/fmu/in/* (DDS)" --> AGENT
  NODE -- "~/status, ~/events" --> REC["px4_offboard_eval<br/>recorder → metrics → plots"]
```

### Packages

| Package | Language | Contents |
|---|---|---|
| `px4_offboard_control` | C++17 | ENU/NED conversion, minimum-snap trajectory generator, linear MPC on OSQP, mission state machine, geofence; the lifecycle/component node; gtest suites |
| `px4_offboard_interfaces` | msg | `TrackingStatus`: one message per control tick with state, reference, command, solver stats, latency |
| `px4_offboard_bringup` | launch | SITL launch (Gazebo server + agent + PX4), mission launch, composable launch, world, parameters, `launch_testing` SITL test |
| `px4_offboard_eval` | Python | recorder, experiment runner, metrics, plots, velocity-lag fit, GIF renderer; pytest suite |
| `px4_msgs` | msg | not vendored as source: imported at tag v1.16.2 via [`dependencies.repos`](dependencies.repos) |

### Topics and QoS

PX4's uXRCE-DDS client creates writers that are BEST_EFFORT + TRANSIENT_LOCAL and readers that are BEST_EFFORT + VOLATILE. A RELIABLE subscriber would be incompatible with those writers and would receive nothing. The endpoints below were checked with `ros2 topic info -v` during a SITL run ([`results/qos_check.txt`](results/qos_check.txt)).

| Topic | Type | Direction | QoS (this node) | Rate |
|---|---|---|---|---|
| `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` | PX4 → node | best effort, volatile, keep last 5 | 100 Hz |
| `/fmu/out/vehicle_status_v1` | `VehicleStatus` (msg version 1) | PX4 → node | best effort, volatile, keep last 5 | on change |
| `/fmu/out/vehicle_land_detected` | `VehicleLandDetected` | PX4 → node | best effort, volatile, keep last 5 | on change |
| `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` | PX4 → node | best effort, volatile, keep last 5 | per command |
| `/fmu/in/offboard_control_mode` | `OffboardControlMode` | node → PX4 | best effort, volatile, keep last 1 | 50 Hz |
| `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` | node → PX4 | best effort, volatile, keep last 1 | 50 Hz |
| `/fmu/in/vehicle_command` | `VehicleCommand` | node → PX4 | best effort, volatile, keep last 10 | re-sent at 1 Hz until confirmed |
| `~/status` | `px4_offboard_interfaces/TrackingStatus` | node → eval | reliable, volatile, keep last 50 | 50 Hz |
| `~/events` | `std_msgs/String` | node → eval | reliable, transient local, keep last 20 | per state transition |

Setpoints use keep-last-1 because a stale setpoint is worse than a dropped one. PX4's command reader is best effort, so delivery of a `VehicleCommand` is not guaranteed. The state machine therefore re-sends mode and arm commands once a second until `vehicle_status` confirms them, and does not rely on the ack.

### Frames

- On the ROS side everything is **ENU** (REP-103): mission YAML, trajectories, MPC, geofence, logs and plots. x = East, y = North, z = Up.
- PX4 uses **NED** in its local frame, with the origin at the EKF origin, i.e. where the vehicle booted. Gazebo spawns the x500 at the world origin, so mission coordinates match the Gazebo world.
- Conversion happens in exactly one place, [`frames.hpp`](src/px4_offboard_control/include/px4_offboard_control/frames.hpp), at the px4_msgs boundary: `(x, y, z)_NED = (y, x, −z)_ENU` (the map is its own inverse) and `yaw_NED = π/2 − yaw_ENU`. It is unit tested in `test_frames.cpp`.
- Unused setpoint fields are sent as NaN, which is PX4's convention for "not controlled".

## Setup

Tested versions:

| Component | Version |
|---|---|
| Ubuntu | 24.04.5 (WSL2, kernel 6.18) |
| ROS 2 | Jazzy (`ros-jazzy-rclcpp` 28.1.23) |
| Gazebo | Harmonic, gz-sim 8.15.0 (ROS vendor packages, `ros-jazzy-ros-gz-sim` 1.0.25) |
| PX4-Autopilot | **v1.16.2** (`px4_sitl_default`, airframe 4001 `gz_x500`) |
| px4_msgs | **v1.16.2** (must match PX4) |
| Micro XRCE-DDS Agent | **v2.4.3** |
| OSQP | 0.6.2 (`ros-jazzy-osqp-vendor` 0.2.0) |

### 1. PX4 SITL and the XRCE-DDS agent

The [Dockerfile](docker/Dockerfile) runs these same steps, so it doubles as a reference.

```bash
sudo apt install ros-jazzy-ros-gz-sim ninja-build python3-empy python3-jinja2 python3-jsonschema \
     python3-yaml python3-toml python3-packaging python3-numpy python3-lxml \
     libopencv-dev python3-vcstool python3-rosdep   # OpenCV: PX4's optical-flow gz plugin
pip3 install --user --break-system-packages kconfiglib pyros-genmsg future

mkdir -p ~/px4 && cd ~/px4
git clone --depth 1 --branch v1.16.2 --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
# NuttX is not needed for SITL; without its tags in a shallow clone the version script fails.
git submodule deinit -f platforms/nuttx/NuttX/nuttx platforms/nuttx/NuttX/apps
source /opt/ros/jazzy/setup.bash      # Gazebo Harmonic libraries come from the ROS vendor packages
cmake -S . -B build/px4_sitl_default -G Ninja -DCONFIG=px4_sitl_default
ninja -j4 -C build/px4_sitl_default

cd ~/px4
git clone --depth 1 -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cmake -S Micro-XRCE-DDS-Agent -B Micro-XRCE-DDS-Agent/build -DCMAKE_INSTALL_PREFIX=$HOME/px4/xrce-agent-install
cmake --build Micro-XRCE-DDS-Agent/build -j4 && cmake --install Micro-XRCE-DDS-Agent/build

export PX4_DIR=$HOME/px4/PX4-Autopilot
export XRCE_AGENT=$HOME/px4/xrce-agent-install/bin/MicroXRCEAgent
```

The launch files and the SITL test read `PX4_DIR` and `XRCE_AGENT`, so keep both exported (e.g. in `~/.bashrc`) in every shell used below.

### 2. Workspace

```bash
git clone https://github.com/polagoni-m/px4-offboard-autonomy.git ~/ws/px4-offboard-autonomy
cd ~/ws/px4-offboard-autonomy
source /opt/ros/jazzy/setup.bash
vcs import --shallow src < dependencies.repos          # px4_msgs @ v1.16.2
# (first time only: sudo rosdep init && rosdep update)
rosdep install --from-paths src --ignore-src -y
colcon build --parallel-workers 4 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

```bash
# One full mission: Gazebo (headless) + agent + PX4 + controller. controller:=baseline_pos|baseline_ff|mpc
ros2 launch px4_offboard_bringup mission.launch.py controller:=mpc seed:=1

# Same, plus recording to a run folder (the launch exits when the mission ends)
ros2 launch px4_offboard_bringup mission.launch.py controller:=mpc run_dir:=runs/demo

# Controller as a component in a component_container (start SITL separately)
ros2 launch px4_offboard_bringup sitl.launch.py
ros2 launch px4_offboard_bringup controller_composable.launch.py controller:=mpc

# Watch it
ros2 topic echo /offboard_controller/events
```

Gazebo always runs server-only (`gz sim -s`). With a working display, `gz sim -g` in another terminal attaches a GUI client to it. All results here were produced headless.

### Reproduce the results

```bash
ros2 run px4_offboard_eval run_experiments --out runs/nominal \
    --controllers baseline_pos baseline_ff mpc --seeds 1 2 3 4 5            # ~19 min
for s in link_loss position_loss geofence; do
  ros2 run px4_offboard_eval run_experiments --out runs/failsafe --scenario $s --controllers mpc --seeds 1
done
ros2 run px4_offboard_eval analyze --nominal runs/nominal --failsafe runs/failsafe --out results
ros2 run px4_offboard_eval fit_velocity_lag --runs runs/nominal --out results/sysid
ros2 run px4_offboard_eval animate --run runs/nominal/nominal_mpc_seed1 \
    --compare runs/nominal/nominal_baseline_pos_seed1 --out results/demo.gif
```

The seed goes to Gazebo (`gz sim --seed`). PX4, Gazebo, the agent and the node are separate processes, so the scheduling between them is not deterministic and runs with different seeds still differ slightly. That spread is what the ± columns measure.

## Test

```bash
# Unit tests + linters (what CI runs): gtest, pytest, uncrustify, flake8, xmllint
colcon test --packages-skip px4_msgs --ctest-args -LE sitl && colcon test-result --verbose

# SITL integration test (needs PX4_DIR / XRCE_AGENT): takeoff -> hover -> land within 200 s
colcon test --packages-select px4_offboard_bringup --ctest-args -L sitl && colcon test-result --verbose

# Or the same SITL test inside Docker
docker build -f docker/Dockerfile -t px4-offboard-autonomy .
docker run --rm --shm-size=512m px4-offboard-autonomy            # default command: smoke-test
```

The unit tests cover:
- **Trajectory generator** (`test_trajectory.cpp`): single-segment min-jerk and min-snap match their closed-form polynomials, waypoints are passed exactly, start and end at rest, C^(2r−2) continuity at the knots, velocity and acceleration limits respected after time scaling, the joint optimum beats stop-at-every-waypoint, and invalid input is rejected.
- **MPC** (`test_mpc.cpp`): discretisation matches a fine-step simulation, closed-loop convergence on the lag model, input and acceleration constraints under saturation, ramp tracking with feed-forward, fallback when the QP is infeasible, and a reference shorter than the horizon.
- **State machine** (`test_state_machine.cpp`): the nominal path, every phase timeout, position-invalid and stale-position failsafes, geofence, PX4 leaving offboard, unexpected disarm, and command retries.
- **Geofence** (`test_geofence.cpp`) and **frames** (`test_frames.cpp`).
- **Metrics** (`test_metrics.py`): RMSE, max error, rate and jitter, latency filtering and time-sync validity, state timing, run summaries and aggregation.

## Verification & Validation

Requirements-based verification of the offboard stack in PX4 SITL + Gazebo Harmonic. Each requirement has one measurable acceptance criterion; tests are linked to requirements; every verdict points to the logged evidence. A failing requirement is reported as FAIL with a problem report. Limits are not adjusted after the fact.

| File | What it holds |
|---|---|
| [`requirements/flight_control.yaml`](requirements/flight_control.yaml) | 31 "shall" requirements: id, text, method (SITL test / unit / both), metric and limit, rationale, and the date and commit each limit was set at (2026-12-13, `ab601c8`) |
| [`requirements/gtest_map.yaml`](requirements/gtest_map.yaml) | requirement → gtest name patterns. pytest tests use `@pytest.mark.req("FC-...")` instead |
| [`requirements/problem_reports.yaml`](requirements/problem_reports.yaml) | root cause (or best hypothesis) for each FAIL and for analyzer issues |
| [`vnv/`](vnv/) | scenario metrics, 24 requirement-linked SITL scenario tests, evidence plugin, matrix builder |
| [`tools/telemetry_analyzer/`](tools/telemetry_analyzer/) | log analyzer and one-page test debriefs (reads the run CSVs and the PX4 ULog via pyulog) |
| [`results/vnv/`](results/vnv/) | traceability matrix (csv / md / html), analyzer evaluation, coverage, test reports, example debriefs |

**Requirement categories**

| Category | IDs | Examples of the acceptance criteria |
|---|---|---|
| Altitude hold and step response | FC-ALT-001..003 | hold error ≤ 0.10 m; 1 m step: 10–90 % rise ≤ 2.65 s, overshoot ≤ 10 % |
| Position hold and step response | FC-POS-001..003 | hold error ≤ 0.10 m; 2 m step: rise ≤ 2.80 s, overshoot ≤ 10 % |
| Trajectory tracking | FC-TRK-001..005 | mission RMSE ≤ 0.25 m (MPC ≤ 0.10 m), max error ≤ 0.50 m, takeoff RMSE ≤ 0.50 m |
| Setpoint stream timing | FC-TIM-001..003 | 49–51 Hz, period std ≤ 2 ms, no gap > 100 ms |
| MPC solver | FC-MPC-001..003 | solve time p99 ≤ 5 ms (of a 20 ms tick), ≥ 99.9 % of QPs solved |
| Failsafes | FC-FS-001..005 | link loss → PX4 AUTO_LAND within 1.5 s; position loss → node reaction within 1.0 s; geofence excursion ≤ 0.5 m; landed and disarmed within 20 s; no setpoints after PX4 takes over |
| Mode transitions | FC-MODE-001..005 | ≥ 1 s of setpoints before the OFFBOARD request; never armed outside OFFBOARD; nominal state sequence |
| Startup checks | FC-START-001..003 | invalid parameters / missions rejected at configure; no OFFBOARD request before PX4 preflight checks pass |
| Interfaces | FC-IF-001 | ENU ↔ NED conversion |

The step scenario holds the takeoff hover and applies reference steps of +1 m altitude (t = 8 s) and +2 m x (t = 16 s), without preview. Each limit comes from a design value: PX4's position-loop gains (MPC_XY_P 0.95 /s and MPC_Z_P 1.0 /s give first-order rise times of about 2.3 s and 2.2 s, plus margin), PX4's offboard-loss timeout (1 s), and the node's own margins (0.5 s position staleness, 0.5 m geofence margin). The YAML header lists which earlier results were already known when the limits were written.

**How to run**

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export PYTHONPATH=$PWD:$PWD/tools/telemetry_analyzer   # run_vnv.sh sets this itself
export ROS_DOMAIN_ID=71 GZ_PARTITION=vnv     # optional: isolate from other ROS 2 / Gazebo users
scripts/run_vnv.sh                           # all stages: sitl faults unit coverage scenario analyzer matrix
scripts/run_vnv.sh unit coverage scenario analyzer matrix   # no simulation; reuses recorded runs
python3 -m vnv list                          # requirements with method and limit
python3 -m telemetry_analyzer runs/vnv/nominal/nominal_mpc_seed1 --out /tmp/debrief   # one debrief
docker run --rm -v $PWD/out:/ws/vnv_out px4-offboard-autonomy vnv-sitl   # 1 seed per scenario in Docker
```

The committed results come from 13 V&V runs (nominal: 2 controllers × 3 seeds; step: 2 × 2; link loss, position loss and geofence with the MPC) plus 20 fault-injection runs for the analyzer, each in a fresh PX4 SITL + Gazebo instance.

### Traceability matrix

Source: [`results/vnv/traceability_matrix.md`](results/vnv/traceability_matrix.md) ([csv](results/vnv/traceability_matrix.csv), [html](results/vnv/traceability_matrix.html)). Each row is requirement → linked tests → verdict → evidence (metric value per run vs the limit, and the log path).

**31 requirements, 31 verified (29 PASS, 2 FAIL), 0 NOT TESTED.**

| Category | Requirements | PASS | FAIL | NOT TESTED |
|---|---|---|---|---|
| Altitude hold and step response | 3 | 3 | 0 | 0 |
| Position hold and step response | 3 | 3 | 0 | 0 |
| Trajectory tracking | 5 | 3 | 2 | 0 |
| Setpoint stream timing | 3 | 3 | 0 | 0 |
| MPC solver | 3 | 3 | 0 | 0 |
| Failsafes | 5 | 5 | 0 | 0 |
| Mode transitions | 5 | 5 | 0 | 0 |
| Startup checks | 3 | 3 | 0 | 0 |
| Interfaces | 1 | 1 | 0 | 0 |

Selected evidence (worst run first where it matters):

| Requirement | Limit | Measured |
|---|---|---|
| FC-ALT-002 altitude step rise time | ≤ 2.65 s | MPC 1.34 / 1.44 s, baseline_ff 2.22 / 2.04 s |
| FC-POS-003 position step overshoot | ≤ 10 % | MPC 8.99 / 9.33 %, baseline_ff 5.06 / 4.98 % (smallest margin in the matrix) |
| FC-TRK-001 mission RMSE | ≤ 0.25 m | worst run 0.176 m (baseline_ff seed 1) |
| FC-TIM-002 setpoint period std | ≤ 2 ms | worst run 1.28 ms (MPC seed 1) |
| FC-MPC-001 solve time p99 | ≤ 5 ms | worst run 0.49 ms |
| FC-FS-001 link loss → PX4 AUTO_LAND | ≤ 1.5 s | 1.03 s |
| FC-FS-002 position loss → node reaction | ≤ 1.0 s | 0.48 s |
| FC-FS-003 geofence excursion | ≤ 0.5 m | 0.28 m |

**The two FAILs** ([`problem_reports.yaml`](requirements/problem_reports.yaml)):
- **FC-TRK-004, takeoff RMSE ≤ 0.50 m: FAIL in 6/6 runs** (baseline_ff 0.67–0.74 m, MPC 1.11–1.14 m). This was expected when the limit was written, and the limit was kept because it is what the design intends. PR-001: the takeoff reference starts moving while the vehicle is still on the ground, and the MPC's rate constraint holds its command back while the measured velocity is zero. The fix is the first item under [Next steps](#next-steps).
- **FC-TRK-003, MPC mission RMSE ≤ 0.10 m: FAIL in 1/3 runs** (0.147 m; the other two 0.055 and 0.051 m). PR-002: every timing indicator of that run is worse than in the other two (setpoint period std 1.28 vs 0.36 / 0.42 ms, solve-time p99 0.49 vs 0.23 / 0.22 ms, setpoint priming 2.04 vs 1.05 / 1.03 s). This points to host load during that run, but it is not proven. The run stays in the evidence and was not re-flown to replace it.

### Telemetry analyzer

`python3 -m telemetry_analyzer RUN_DIR... --out DIR` checks each run against [`limits.yaml`](tools/telemetry_analyzer/limits.yaml) and writes a one-page debrief (Markdown + HTML + plots):

| Check | Method | Flag when |
|---|---|---|
| tracking | commanded vs measured position over MISSION (TAKEOFF if no mission), resampled to 50 Hz | RMSE > 0.25 m or max > 0.5 m |
| lag | reference velocity vs measured velocity: the shift (0–2 s) with the highest Pearson correlation over the overlapping samples | lag > 0.30 s |
| oscillation | error high-passed (minus its 1 s moving average); RMS, share of 0.5–10 Hz power within ±0.25 Hz of the spectral peak, zero-crossing rate | RMS > 2 cm and peak share > 0.5 |
| saturation | PX4 ULog: collective thrust within 0.01 of `MPC_THR_MAX` (read from the log) or any motor ≥ 0.99, as a fraction of airborne time | duty > 5 % |
| dropouts | setpoint inter-arrival gaps > 3 × the 20 ms period while streaming | any gap |

**Evaluation against injected faults.** The limits were calibrated on earlier nominal runs and development runs (seed 99), then frozen. After that, 20 fault runs (5 faults × 2 controllers × seeds 1–2) and the 6 nominal V&V runs were scored against [`ground_truth.yaml`](tools/telemetry_analyzer/ground_truth.yaml). Faults: PX4 velocity-loop gain `MPC_XY_VEL_P_ACC` 1.8 → 6.0; 0.3 s command delay in the node; `MPC_THR_MAX` 0.75 and a milder 0.78 (hover needs about 0.73 here); and setpoint stream stops of 0.4 s every 4 s. Source: [`results/vnv/analyzer_eval.csv`](results/vnv/analyzer_eval.csv), per run: [`analyzer_eval.md`](results/vnv/analyzer_eval.md).

| Check | TP | FN | FP | TN | Recall | False-positive rate |
|---|---|---|---|---|---|---|
| tracking | 0 | 0 | 0 | 6 | n/a | 0 % |
| lag | 2 | 2 | 0 | 6 | 50 % | 0 % |
| oscillation | 2 | 2 | 0 | 6 | 50 % | 0 % |
| saturation | 4 | 4 | 0 | 10 | 50 % | 0 % |
| dropouts | 4 | 0 | 3 | 19 | 100 % | 14 % |

What the misses and false alarms are:
- **lag FN (2):** the latency fault on the MPC. The MPC previews the reference, so a 0.3 s command delay does not show up as reference-to-velocity lag (0.078–0.088 s). It shows up as ringing instead: oscillation is flagged on both runs, but that cell is unscored. On baseline_ff the same fault gives a 0.48 s lag and is caught (2/2).
- **oscillation FN (2):** the gain fault on baseline_ff. The ULog confirms `MPC_XY_VEL_P_ACC` = 6.0 was applied, but with this controller the error did not ring (high-passed RMS 0.4–0.5 cm). With the MPC, the same fault gives 5.4–9.4 cm and is caught.
- **saturation FN (4):** the mild 0.78 thrust limit saturates only 2.1–2.5 % of airborne time, under the 5 % limit. It is kept as a sensitivity case; the 0.75 limit gives 5.1–7.0 % and is caught 4/4.
- **dropout FP (3):** gaps of 113, 154 and 679 ms in runs without an injected dropout. In all three, the node's own message stamps stay 20 ms apart through the gap and the samples arrive later in a burst. The recorder stalled; the stream to PX4 did not stop. PR-003: measure gaps on the publisher stamp instead, and score that change on new runs.
- tracking flags 5 of the 20 fault runs (unscored): the latency fault on baseline_ff (both runs, 0.58 m RMSE), one gain-fault run, one mild-thrust run and one dropout-fault run.

**Debrief excerpt** ([`results/vnv/debrief_examples/fault_gain_mpc_seed2`](results/vnv/debrief_examples/fault_gain_mpc_seed2/debrief.md)):

> **Verdict: ANOMALIES FLAGGED** (tracking, oscillation)
>
> Non-default PX4 parameters in the ULog: `MPC_XY_VEL_P_ACC` = 6 (default 1.8)
>
> | Check | Verdict | Measured | Limit |
> |---|---|---|---|
> | tracking | **FLAG** | RMSE 0.195 m, max 0.527 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
> | lag | **OK** | measured velocity lags the command by 123 ms (peak correlation 0.94) | <= 0.3 s |
> | oscillation | **FLAG** | high-passed error RMS 9.4 cm, peak 1.25 Hz holds 99 % of in-band power, zero-crossing rate 1.29 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
> | saturation | **OK** | 0.0 % of airborne time saturated | <= 0.05 |
> | dropouts | **OK** | 0 gaps > 60 ms (longest 26 ms) while streaming | <= 0 gaps |

![Debrief plots, gain fault on the MPC](results/vnv/debrief_examples/fault_gain_mpc_seed2/debrief.png)

### Structural coverage

gcov/lcov on the C++ unit tests (gtest), `px4_offboard_control` sources and headers, Debug `-O0 --coverage` build (`scripts/coverage.sh`; [`results/vnv/coverage/`](results/vnv/coverage/)):

| | Lines | Functions | Branches |
|---|---|---|---|
| All gcov branches | 68.9 % (801 / 1162) | 73.9 % (68 / 92) | 40.3 % (1165 / 2892) |
| Exception branches excluded | 68.9 % | 73.9 % | 64.6 % (1164 / 1801) |

Per file: `mpc.cpp` 97.7 % lines, `trajectory.cpp` 94.4 %, `geofence.cpp` 92.0 %, `mission_state_machine.cpp` 83.3 %, and `offboard_controller_node.cpp` 41.0 %. Most of the node's code runs only with PX4 connected, so the SITL scenarios exercise it, and those runs are not instrumented. gcov counts object-code branches, including the exception edges the compiler adds, which is why two branch figures are given. **MC/DC is not measured**, and neither figure is DO-178C decision coverage.

### Verification of the Docker / CI path

CI has two V&V jobs. `vnv-unit` runs `run_vnv.sh unit coverage scenario analyzer matrix` in `ros:jazzy`; with no recorded runs there, the SITL tests skip and their requirements show NOT TESTED. The SITL job runs `vnv-sitl` in the Docker image (1 seed per scenario). `vnv-matrix` then merges both into one matrix in the job summary. CI was not run for this change. The same commands were run locally, and the Docker part was run against an image with this branch's runtime layer ([`results/vnv/docker_check/`](results/vnv/docker_check/traceability_matrix.md)). That run covered 1 seed per scenario with no unit stage: **16 verified (13 PASS, 3 FAIL), 15 NOT TESTED**. FC-TRK-004 failed as it does natively. FC-ALT-002 (rise 4.24 s) and FC-TIM-002 (period std 2.89 ms) failed in the same MPC step run. In that run, PX4's own height estimate and vertical velocity disagree: over 1 s the velocity integrates to 0.31 m while the height changes 0.05 m (PR-004, open). A local run of the `vnv-unit` commands with no recorded runs gave 7 PASS and 24 NOT TESTED ([`results/vnv/ci_local/`](results/vnv/ci_local/traceability_matrix.md)). Merging it with the Docker evidence, as the `vnv-matrix` job does, gives 31 verified (28 PASS, 3 FAIL), 0 NOT TESTED ([`ci_local/merged/`](results/vnv/ci_local/merged/traceability_matrix.md)).

While checking the Docker path, a bug in the evidence extraction was found and fixed: the position-loss trigger took the first repeated position sample, which can happen under load before the fault, so in one container run the reaction time came out several times longer than the event log showed. It now uses the start of the final frozen stretch. The native value (0.48 s) did not change, and the limit was not touched.

## Design decisions and trade-offs

**Lifecycle node.** `on_configure` loads and validates every parameter, plans the mission, and checks it against the geofence and obstacles before anything is armed. A mission that clips an obstacle fails the `configure` transition; during development it caught a waypoint set passing 1.47 m from a pillar when 1.5 m was required. `on_activate` starts the 50 Hz loop. `on_deactivate` stops the setpoint stream, which PX4 treats as an offboard loss, so a supervisor can always hand control back to PX4's failsafe.

**Single-threaded executor.** Four short subscriptions and one timer share a single vehicle-state struct. One thread means no locks and a deterministic callback order. The measured cost of that choice is small: the loop period std is 0.07–0.08 ms and the MPC takes 0.09 ms of each 20 ms tick, so nothing waits long enough for parallelism to help. A multi-threaded executor would only pay off if a callback could block (e.g. online replanning). That callback would then get its own callback group. The composable launch uses the single-threaded `component_container` for the same reason.

**Minimum snap with uniform time scaling.** Each segment is a degree-7 polynomial per axis in normalised time, solved in closed form through the KKT system (Mellinger & Kumar 2011; Richter et al. 2013). Initial segment times come from a trapezoidal velocity profile. All segment times are then scaled by one factor, which divides velocity by s and acceleration by s², so the binding limit lands at 95 %. This is simple and provably within limits, but not time-optimal per segment.

**MPC on PX4's velocity loop, not on attitude.** The MPC models PX4's closed velocity loop as a first-order lag per axis (`v' = (u − v)/τ`, exact ZOH, N = 20 steps at 0.1 s) and outputs velocity setpoints. PX4 keeps its well-tested attitude and thrust loops. The condensed QP has 20 variables and 40 constraints per axis, and only the linear term and bounds change between solves, so OSQP is set up once and warm-started. Because the model's velocity is a convex combination of the previous velocity and the input, the input box `|u| ≤ v_max` also bounds every predicted velocity, so no state constraints are needed and the QP stays feasible. acados and CasADi were not used. A linear per-axis model does not need nonlinear-MPC tooling, and OSQP ships as a Jazzy package (`osqp_vendor`), so no extra install is needed.

**Where τ comes from (honestly).** The MPC uses τ_xy = 0.3 s, which is a tuning value. Fitting `v' = (u(t−d) − v)/τ` to the logged MISSION data ([`results/sysid/velocity_lag.json`](results/sysid/velocity_lag.json)) is ill-conditioned:
- **x and y:** with delay d free, the fit finds τ = 0.14–0.23 s with d = 0.38–0.50 s. The x delay sits at the edge of the search grid.
- **z:** τ hits the 0.02 s lower bound of the grid.
- **Without delay:** τ ≈ 0.6 s.

The data are closed-loop and smooth, so delay and lag cannot be told apart. Five seeds with τ = 0.6 s (the no-delay fit) gave mission RMSE 0.072 ± 0.009 m vs 0.055 ± 0.001 m for τ = 0.3 s, flown in the same session ([`results/tau_sensitivity.md`](results/tau_sensitivity.md)), so 0.3 s stayed. τ = 0.6 s does remove the takeoff penalty described above (takeoff RMSE 0.71 m vs 1.09 m), because it loosens the rate constraint `τ·a_max`. A proper step-response identification is listed under next steps.

**PX4 parameter overrides for SITL.** Each run writes a per-run airframe hook (`4001_gz_x500.post`) that sets two parameters:
- `NAV_DLL_ACT=0`: no ground-station-loss action. The x500 airframe sets RTL, and with no QGroundControl attached PX4 refuses to arm.
- `COM_OBL_RC_ACT=4`: land on offboard loss.

A hook is needed because `PX4_PARAM_*` environment variables are applied before the airframe's `param set-default`, and so get overridden.

**Command delivery.** Commands are best effort, so they are re-sent until confirmed by vehicle state, never assumed. The node never fights PX4. If PX4 leaves OFFBOARD for any reason (its own failsafe or a pilot), the node moves to PX4_FAILSAFE and stops commanding.

**Latency measurement.** There are two measurements, because neither is clean on its own:
1. **One-way.** Node receipt time on the system clock minus `VehicleLocalPosition.timestamp`, which the uXRCE-DDS client has already shifted into agent time using its time-sync offset (`UXRCE_DDS_SYNCT`). This includes DDS + XRCE transport, the agent and the executor, but it is only as good as the time sync. WSL2 steps the Linux wall clock when it resyncs with Windows. PX4 then logs "time jump detected" and its offset is wrong by up to about 2.5 s for several seconds. Samples more than 50 ms from the run median are excluded and the fraction is reported (29–35 %). A run is withheld entirely if its median is negative or if more than half of its samples were excluded, because either means the sync was wrong for most of that run (1 of 15 in the committed results, by the negative-median rule).
2. **Round trip.** `VehicleCommand` → `VehicleCommandAck`, timed on the host steady clock only. This is independent of clock sync, but it includes commander's processing and there are only 3 samples per run.

The recorder logs `time.monotonic()` for the same reason: setpoint-period statistics computed from wall-clock time showed multi-second phantom gaps.

## Log triage

Batch event detection and defect-style triage over many recorded runs ([`vnv/triage/`](vnv/triage/)). The scanner walks a folder tree, reads each run's PX4 ULog with pyulog plus the ROS 2 recorder logs (`status.csv`, `setpoints.csv`, `events.csv`, `timesync.csv`), runs the existing analyzer checks and a set of event detectors, groups the events across runs into anomaly types and writes one ticket per type.

```bash
export PYTHONPATH=$PWD:$PWD/tools/telemetry_analyzer
python3 -m vnv.triage scan runs/analyzer_eval runs/vnv/nominal --out results/triage/scans/eval
python3 -m vnv.triage report results/triage/scans/eval results/triage/scans/other --out results/triage
python3 -m vnv.triage evaluate results/triage/scans/eval --out results/triage
python3 -m vnv.triage regress --a default_gains results/triage/scans/eval/runs__vnv__nominal__*.json \
    --b rate_gain_x6 results/triage/scans/release_b --out results/triage
python3 -m pytest vnv/triage/tests -q        # 24 unit tests, no SITL data needed
```

**Detectors** (all rules and thresholds in [`rules.yaml`](vnv/triage/rules.yaml), each with its source). Every event gets a first-bad timestamp on the PX4 ULog clock and relative to the node's TAKEOFF entry, a duration, a severity and a suspected subsystem. Medium and high events become tickets.

| Event | Rule | Suspected subsystem |
|---|---|---|
| PX4 mode change / failsafe | `vehicle_status` leaves OFFBOARD while armed before the node asked to land; a `failsafe_flags` field goes false → true while airborne; node events FAILSAFE_LAND / PX4_FAILSAFE | PX4 failsafe; the flag's own subsystem (offboard signal lost → offboard link, position invalid → estimator); node reason text |
| Estimator reset | EKF2 xy / z / vxy / vz reset counter changes while airborne (`vehicle_local_position`) | estimator |
| Estimator inconsistency | over 1 s, ∫vz dt and the height change differ by > 0.27 m (the PR-004 symptom) | estimator, or host timing if the window has a ULog sample gap > 4 × the median period |
| Setpoint dropout | gap > 60 ms on both the node's stamp and the recorder's receive time | offboard link |
| Recorder stall | receive-time gap > 60 ms while the node's stamps stay 20 ms apart (PR-003) | host timing |
| Command-path delay | shift that best maps the node's logged command onto the `trajectory_setpoint` PX4 logged, > 0.10 s | offboard link |
| Thrust saturation | intervals ≥ 0.1 s with thrust at `MPC_THR_MAX` or a motor ≥ 0.99 (analyzer definitions); high if > 5 % of airborne time | controller |
| Tracking excursion | \|p − p_ref\| > 0.5 m (FC-TRK-002) in MISSION | controller |
| Attitude-rate spike / oscillation | \|(p, q)\| > 2.86 rad/s, or its 2 s RMS > 0.78 rad/s | controller |
| Host timing | node tick > 60 ms, PX4 cpuload > 0.8, ULog sample gaps, time-sync clock steps (the last two are low severity) | host timing |
| Analyzer checks | tracking / lag / oscillation FLAG from the frozen `limits.yaml` | controller |

Precedence inside a run: if a command delay or a real dropout is present, the run's tracking, lag and oscillation symptoms are attributed to the offboard link. **Clustering:** per run, events with the same (type, subsystem) form an instance with a 4-value signature (log count, log total duration, log peak / threshold, first-bad time). Instances are compared only within the same (type, subsystem) bucket. Inside a bucket, agglomerative clustering (scipy, average linkage) runs on standardized features, cut at distance 1.5. Each ticket lists the count, the affected runs, the repro artifact (ULog path, scenario, controller, seed, and the `run_experiments` command), the first bad timestamp, the linked requirements with their matrix verdict, and a matching problem report.

**Calibration before evaluation.** The new thresholds (rate spike / RMS, estimator mismatch, CPU load, command delay) were set only from the 12 seed-99 development runs (`runs/dev`, and two rate-gain runs flown for this work). The source is [`calibration.md`](results/triage/calibration.md), committed before the evaluation scans. Requirement limits and analyzer limits were reused unchanged. The ground truth ([`labels.yaml`](vnv/triage/labels.yaml)) maps each injected fault to the subsystem a correct triage should name.

**Evaluation** on the 20 fault runs and the 6 nominal V&V runs ([`results/triage/eval.md`](results/triage/eval.md)):

| Fault | Expected subsystem | Detected | Top-1 suspected subsystem |
|---|---|---|---|
| `MPC_XY_VEL_P_ACC` 6.0 (gain) | controller | 2/4 | 2/4 |
| 0.3 s command delay | offboard link | 4/4 | 4/4 |
| `MPC_THR_MAX` 0.75 | controller | 4/4 | 4/4 |
| `MPC_THR_MAX` 0.78 (mild) | controller | 4/4 | 4/4 |
| 0.4 s setpoint dropouts | offboard link | 4/4 | 4/4 |
| **all faults** | | **18/20** | **18/20** |

- **False tickets on nominal runs: 1 of 6 runs** (nominal_mpc_seed1). Its height and vertical-velocity estimates disagree by 0.53 m in one 1 s window, during a 40 ms PX4 SITL stall. The ticket blames host timing and links PR-002, the problem report for that run. It is 1 of 23 clusters in the evaluation set.
- **Clustering purity 90 %** (share of instances whose fault label is their cluster's majority). Severe and mild thrust limits land in separate clusters. The mixed clusters are analyzer tracking flags, host-timing tickets (estimator mismatch during SITL stalls, recorder stalls) and a battery failsafe flag. These show up under several faults.
- **Misses:** the gain fault with baseline_ff (2 runs). Its roll/pitch rate stays at 0.28 rad/s peak and the analyzer does not flag it either. One of those two runs is ticketed only for an SITL battery failsafe flag (`battery_unhealthy`), which is a real event in that log but not the injected fault.
- The command-delay detector finds 0.30-0.31 s on all 4 latency runs (-0.02 to 0.01 s on every other evaluation run), including the 2 MPC runs the analyzer's lag check missed. The recorder-stall rule separates the 3 analyzer dropout false positives (PR-003) from real dropouts. That rule follows PR-003's own next step and was designed after those runs were known, so it is not an independent test.
- PR-004 is **not** reproduced by the scan. In the Docker step run, no EKF2 reset happens while airborne (the counters change only before takeoff, as in every run). The worst 1 s height / velocity mismatch is 0.20 m, under the 0.27 m threshold.

**Triage report** over the 40 committed runs (V&V, fault, step, failsafe and Docker-check runs): 79 anomaly instances in **31 tickets** ([`triage_report.md`](results/triage/triage_report.md), [json](results/triage/triage_report.json)). Three tickets link a problem report: two recorder-stall tickets link PR-003 and one host-timing ticket links PR-002.

**Regression summary.** Release A is the 6 nominal V&V runs. Release B is 4 nominal runs of the same build (00997de) with a deliberately injected regression: PX4 roll/pitch rate-loop P gain 0.15 → 0.9 (mpc and baseline_ff, seeds 1–2). The raw logs were deleted after scanning; the scan records are kept. Result: **5 new, 1 fixed, 0 persisting** clusters ([`regression_default_gains_vs_rate_gain_x6.md`](results/triage/regression_default_gains_vs_rate_gain_x6.md)). The new clusters are thrust / motor saturation in 4/4 runs (54–64 % of airborne time), sustained rate oscillation in 4/4 (2 s RMS 0.83–0.88 rad/s; nominal 0.06–0.16), the analyzer tracking flag in 3/4, and tracking excursions above 0.5 m in 2/4. The "fixed" cluster is the PR-002 host-timing ticket, which simply did not recur in 4 runs. The same comparison between controllers on the evaluation set, baseline_ff → mpc, gives 8 new, 9 fixed and 6 persisting ([`regression_baseline_ff_vs_mpc.md`](results/triage/regression_baseline_ff_vs_mpc.md)).

**Runtime:** 56 runs, 0.926 GB of ULog + CSV, scanned in 12.9 s in one process, about 261 runs per minute ([`runtime.md`](results/triage/runtime.md)). pyulog parses only the 10 topics the detectors need.

**Limits.**
- PX4 SITL + Gazebo only.
- The labelled set is small: 20 fault runs, 6 nominal runs, 5 fault types. The per-fault rates are counts, not statistics.
- Detectors are rule-based with documented thresholds; there is no learning.
- Suspected-subsystem attribution is a heuristic: it uses event type, flag name and the precedence rules above, not a root-cause analysis. Two faults map to "controller", so a top-1 hit does not mean the specific cause was identified.
- Position-loss and link-loss faults are injected at the node, as in the V&V scenarios.
- Release B is a parameter change on the same build, not a code change. Its rate gain (0.9) was chosen on a seed-99 development run (`runs/triage_dev`) that was also part of the calibration set, so its new clusters were expected rather than discovered.
- A detector skips a check when its input is missing (no ULog, no airborne interval, too few command samples, analyzer off). Such runs are listed as having missing inputs in `eval.md` and in the triage report header instead of being read as clean; none of the 26 evaluation runs or 40 report runs has one.
- CAN, LIN and automotive Ethernet are not part of this project. The transport here is uXRCE-DDS over localhost UDP.

## Limitations

- **Simulation only.** PX4 SITL + Gazebo Harmonic. Nothing has been flown on hardware, and no number here says anything about a real vehicle, real sensors, wind or a real radio link.
- **Latency numbers come from SIL on one laptop under WSL2** (Ryzen 5 8645HS). PX4, Gazebo, the agent and the node all share one machine and talk over localhost UDP. The one-way figure depends on uXRCE-DDS time sync, which the WSL2 clock steps disturb (see above). Treat it as an order of magnitude for this transport path, not as a flight-controller-to-companion latency.
- **Position-estimate loss is injected at the node** (it stops consuming `vehicle_local_position`). The EKF itself is not degraded, so the test covers the node's reaction, not PX4's estimator failsafes. After the injection, the failsafe plot has no altitude trace, because the recorder logs the node's view of the vehicle.
- **Data-link loss is simulated by stopping the setpoint stream** in the node, not by cutting the network. PX4's response (offboard loss → AUTO_LAND after 1 s) is the real PX4 logic.
- **WSL2 clock steps can trigger PX4's offboard-loss failsafe.** In 1 of 5 τ = 0.6 s runs, PX4 left OFFBOARD 30 s into the mission right after its time synchroniser logged a "time jump", while the node was still streaming setpoints ([`results/tau_sensitivity.md`](results/tau_sensitivity.md)). The vehicle landed safely through PX4's own failsafe. None of the 30 nominal runs (committed set and rerun) hit this.
- **GCS-loss failsafe is disabled** (`NAV_DLL_ACT=0`) because no ground station is connected in SITL. A real vehicle should keep it enabled.
- **Obstacle handling is validation, not avoidance.** Trajectories are checked against cylinder obstacles and rejected if too close. There is no replanning and no perception.
- **The MPC model is a per-axis linear lag.** Dead time and axis coupling are ignored. τ is a tuning value, not an identified parameter (see above). The MPC also tracks takeoff worse than the feed-forward baseline.
- **N = 5 seeds** per controller on one mission. The differences between controllers are far larger than the run-to-run spread, but this is one trajectory, not a benchmark suite.
- **CI scope.** One job builds the workspace in `ros:jazzy` and runs lint and unit tests. A second job runs the unit-level V&V (gtest, coverage, analyzer tests, requirement tests) and uploads its matrix. A third builds the Docker image (PX4 compiled from source, cached between runs with the GitHub Actions cache), runs the headless SITL smoke test and the SITL V&V scenarios with one seed each, and a last job merges both into one traceability matrix. The full evaluation batch and the analyzer fault campaign (≈ 45 min of simulation) are not run in CI. Their outputs are committed under `results/`.
- **V&V scope.** Requirements are derived from the design, not from a hazard analysis or system requirements, and the same person wrote the requirements, the code and the tests. Coverage is from unit tests only; MC/DC is not measured. The analyzer has been evaluated on 26 runs (20 with faults), so its recall and false-positive figures are rough.

## Next steps

1. Start the takeoff reference only once PX4 reports the vehicle airborne, or take off on position setpoints and switch to the MPC afterwards. This removes the MPC's takeoff penalty.
2. Identify the velocity loop from dedicated open-loop step experiments, model the dead time explicitly (state augmentation), and compare τ/d against the closed-loop fit.
3. Gradient-based per-segment time allocation (Richter et al.) instead of uniform scaling, to shorten the mission for the same limits.
4. Acceleration-setpoint MPC on a model of PX4's attitude/thrust loop. Also add obstacle constraints (linearised half-planes) in the QP instead of validation only.
5. EKF-level fault injection (e.g. disabling the simulated GPS) to test PX4's own position-loss failsafe alongside the node's.
6. Run on a native Linux host to separate the transport latency from the WSL2 clock effects.

## Repository layout

```
.github/workflows/ci.yml      build + lint + unit tests in ros:jazzy; V&V unit level; SITL smoke
                              test + SITL V&V scenarios in Docker; merged traceability matrix
dependencies.repos            px4_msgs pinned to v1.16.2 (vcs import)
docker/                       multi-stage image: PX4 SITL + agent + workspace, headless smoke test
results/                      metrics tables (md + csv), plots, sysid fit, tau sensitivity, QoS capture,
                              demo GIF; verification_rerun/ holds the independent rerun tables
requirements/                 flight-control requirements, gtest links, problem reports
results/vnv/                  traceability matrix, analyzer evaluation, coverage, debrief examples
results/triage/               triage report, evaluation, regression summaries, runtime, scan records
scripts/                      run_vnv.sh (V&V runner), coverage.sh (gcov/lcov)
src/px4_offboard_control/     C++ core library, lifecycle/component node, gtests
src/px4_offboard_interfaces/  TrackingStatus.msg
src/px4_offboard_bringup/     launch files, world, parameters, launch_testing SITL test
src/px4_offboard_eval/        recorder, experiment runner, metrics, plots, pytest
tools/telemetry_analyzer/     log analyzer and test debriefs (pyulog), fault evaluation
vnv/                          requirement-linked scenario tests, evidence plugin, matrix builder
vnv/triage/                   batch log triage: ULog + recorder-log event detectors, clustering,
                              defect-style tickets, release comparison, evaluation
```

## License

MIT, see [LICENSE](LICENSE). PX4-Autopilot (BSD-3-Clause), px4_msgs (BSD-3-Clause), Micro XRCE-DDS Agent (Apache-2.0) and OSQP (Apache-2.0) are used as external dependencies and are not redistributed in this repository.
