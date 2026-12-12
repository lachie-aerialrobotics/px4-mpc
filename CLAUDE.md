# CLAUDE.md

Context for working on this repo inside the `~/px4_ws` ROS 2 workspace.

## Environment

- WSL2, Ubuntu 22.04 (`Ubuntu-22.04` distro), ROS 2 Humble (sourced in `~/.bashrc`).
- Gazebo Harmonic (gz sim 8) installed via PX4's `Tools/setup/ubuntu.sh --no-nuttx`.
- QGroundControl is installed on the Windows side, not in WSL.
- Claude has no passwordless sudo: hand any `sudo` commands to the user to run.

## Workspace layout

```
~/px4_ws/
├── PX4-remora-wt/       # the sim's firmware: git worktree of PX4-Autopilot-AAM on branch remora_sim
├── PX4-Autopilot-AAM/   # lachie-aerialrobotics/PX4-Autopilot-AAM (fork of PX4/PX4-Autopilot), nmp_mpc
└── src/
    └── px4-mpc/         # this repo: lachie-aerialrobotics/px4-mpc (fork of DISCOWER/px4-mpc)
                         # scripts/launch_sim.sh <- symlinked as ~/px4_ws/launch_sim.sh
```

PX4-Autopilot-AAM sits at the workspace root, not in `src/`: its root `package.xml`
would otherwise make colcon try to build the firmware.

## Branches

- **Sim firmware (since 2026-12-11): `remora_sim` in `~/px4_ws/PX4-remora-wt`** = the real drone's
  firmware, REMORA-AAD/PX4-Autopilot `remora` (PX4 v1.16 + the user's MAVLink stream changes and
  a 4th instance; remote `remora` in PX4-Autopilot-AAM), with our sim commits from `nmp_mpc`
  cherry-picked on top (GPS model, gimbal, x500_siyi, GstCameraSystem fix, whale actors, gz models).
  The scripts take the tree from `PX4_DIR` (default `~/px4_ws/PX4-remora-wt`); px4_msgs is synced
  to it (v1.16). `PX4_DIR=~/px4_ws/PX4-Autopilot-AAM` runs the old `nmp_mpc` firmware (resync
  px4_msgs first). Git refuses to move this worktree (it has submodules).
- PX4-Autopilot-AAM: `nmp_mpc`, branched from `sim-fixes-ign`. Do not use `main`:
  it predates the gz simulation folder and cannot run the x500.
- px4-mpc: `nmp_mpc`, branched from `master`.

## Simulation

Use the gz **x500** (`gz_x500`), not the Gazebo Classic iris.

Launch with `~/px4_ws/launch_sim.sh`, a symlink to this repo's `scripts/launch_sim.sh`
(the script itself is version-controlled here). If the symlink is missing, recreate it:
`ln -s src/px4-mpc/scripts/launch_sim.sh ~/px4_ws/launch_sim.sh` (run from `~/px4_ws`). It:
- with `--qgc` only, opens QGroundControl on Windows (`C:\Program Files\QGroundControl`) if it
  isn't running (the user asked for no laptop QGC by default: the Herelink is the GCS);
- forces the NVIDIA GPU for Gazebo (`MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`, also set in `~/.bashrc`);
- clears a stale `/tmp/px4-sock-*` / `/tmp/px4_lock-*` left by a killed PX4 (otherwise the next PX4 won't start);
- adds a MAVLink link from PX4 to the Windows host (`-t <default gateway> -o 14550`, local port 14559),
  because WSL2 NAT networking means PX4's default `localhost:14550` link never reaches Windows QGC;
- stops Gazebo when PX4 exits (`make` otherwise waits on Gazebo forever), so `shutdown` at `pxh>` closes the window.

From a Claude session, so the user sees Gazebo (WSLg) and gets the `pxh>` console in its own window:

```bash
wt.exe -w new --title "PX4 SITL x500" wsl.exe -d Ubuntu-22.04 -- /home/lachie/px4_ws/launch_sim.sh
```

Gotchas:
- Never put `;` in a `wt.exe` command line: Windows Terminal treats it as its own separator and
  spawns extra windows/tabs. Put multi-step commands in a script.
- Close the extra terminal windows you open once done (the user asked for this); leave the user's own.
- Don't edit `scripts/launch_sim.sh` while a sim started from it is running: bash reads scripts as it goes.
- `px4-mavlink` client calls print into the PX4 window, not back to the caller, and can return 255
  on success. Check links with `build/px4_sitl_default/bin/px4-listener telemetry_status`
  (`heartbeat_type_gcs: True` means QGC is connected).
- Don't `pkill -f "gz sim"` from a shell whose own command line contains that text: it kills itself.
  Use a bracket pattern like `pkill -f "[g]z sim"`.
- If the sim is slow, check `nvidia-smi`: the user also runs ML training on this GPU.
- QGC ignores a graceful `taskkill.exe /IM QGroundControl.exe`; close it with `taskkill.exe /F /IM QGroundControl.exe`.

## Packages in this repo

- `px4_mpc` (ament_python): MPC nodes (`mpc_quadrotor.py`, `mpc_spacecraft.py`),
  controllers in `px4_mpc/controllers/`, launch files in `px4_mpc/launch/`,
  tuning in `px4_mpc/config/`.
- `mpc_msgs`: message definitions.

## MPC demo (working as of 2026-12-10)

```bash
~/px4_ws/src/px4-mpc/scripts/launch_mpc_demo.sh --fly  # --fly: auto arm + Offboard; --gui: Gazebo window too;
                                                       # --speed N: faster than real time
~/px4_ws/src/px4-mpc/scripts/stop_mpc_demo.sh
```

Opens one Windows Terminal window with tabs **Sim** (`launch_sim.sh --headless`), **XRCE Agent**
(`run_xrce_agent.sh`) and **MPC** (`run_mpc.sh`: `ros2 launch px4_mpc mpc_quadrotor_launch.py` + RViz).
Gazebo runs headless by default: with both Gazebo and RViz open, WSLg reported
"Remote Desktop is not responding". The MPC only commands PX4 in Offboard mode: `--fly` runs
`scripts/auto_fly.sh`, which waits for PX4, the MPC's offboard_control_mode stream and preflight
checks, then switches to Offboard and arms; the MPC takes off by itself (~20 s after launch). Move the target with the RViz
interactive marker: drag the arrows to move, the ring to set yaw (yellow arrow = target heading),
then right-click > Command Pose (it calls `/set_pose`). The MPC's red arrow shows the active setpoint.
`--speed 4` with RViz running measured 3.3x actual sim speed and the MPC at 43.5 Hz (2026-12-10):
RViz and the visualizer add load the headless test doesn't have; the user found it fine to play with.

## Headless test (use this to check MPC changes)

```bash
~/px4_ws/src/px4-mpc/scripts/test_mpc_headless.sh            # [--speed N] [--hold S] [--tol M] [--no-build]
# extra launch args for the MPC node (repeatable), e.g. a model-mismatch run, estimator off:
~/px4_ws/src/px4-mpc/scripts/test_mpc_headless.sh --mpc-arg thrust_scale:=0.85 --mpc-arg disturbance_time_constant:=0
```

No windows, no QGC, no RViz: PX4 runs as a daemon (`bin/px4 -d`) with Gazebo's server only.
It auto-arms, flies takeoff + 4 setpoint steps (`scripts/mpc_tracking_test.py`), prints final
error / settling time / overshoot / RMS per step plus the MPC's command rate in sim time, and tears
everything down. Exit 0 = PASS, 1 = tracking FAIL, 2 = setup error. Runs at 4x real time by default:
~24 s wall (~12 s startup + 50 s of sim flight); `--speed 1` takes ~64 s. Logs and
`trajectory.csv` go to `~/px4_ws/test_logs/<timestamp>/` (px4.log, mpc.log, agent.log, auto_fly.log).
Baseline on 2026-12-10 (sim time, x1/x2/x4/x8 all similar): PASS, final errors ~0.04-0.08 m,
settling ~2-3 s, overshoot < 0.12 m.

- Refuses to start if a sim / agent is already running: stop the demo first (`stop_mpc_demo.sh`).
- Sets `NAV_DLL_ACT=0` for the run (the x500 airframe's 2 also blocks arming without a GCS) and
  resets it on exit, since SITL saves parameters across runs.
- Speed limit is the MPC, not Gazebo: the Python MPC node is single-threaded and nothing makes
  Gazebo wait for it. Measured 2026-12-10: x4 keeps 50 Hz (MPC thread ~85% of a core, Gazebo < 0.5
  core); x8 saturates the MPC (47.6 Hz) and Gazebo only reaches ~x6. If the printed MPC rate drops
  below ~45 Hz the result is not comparable (e.g. CPU busy with the user's ML training): rerun slower.
- PX4 code changes are picked up (it runs `make px4_sitl` first, a no-op if unchanged); Python
  changes in px4_mpc need no rebuild (symlink install), except new executables in setup.py
  (`colcon build --symlink-install --packages-select px4_mpc`); the acados solver is regenerated each start.

## Thrust model and offset-free MPC (added 2026-12-10)

Goal (user): keep the vehicle-specific MPC parameters minimal; the aim is planning under complex
constraints, not maximum flight performance, so predictions must match reality.

- Model input is PX4's normalised thrust T in [0, 1] (sent as `-T`, no scale factor, no mass).
  Thrust accel = `T g / T_hover`. Previously F in m/s^2 with mass 1, hover 0.73 in the model but a
  separate `* 0.07` in the node (inconsistent with 0.73/9.81 = 0.0744).
- acados runtime parameters `p = [T_hover, d_x, d_y, d_z]` (set on all nodes each solve, no
  regeneration). `d` = constant unmodelled acceleration in the setpoint-yaw frame: `v_dot += d`.
- `T_hover` comes from PX4's `mc_hover_thrust_estimator` via `/fmu/out/hover_thrust_estimate`
  (added to `dds_topics.yaml` in PX4-Autopilot-AAM nmp_mpc), used when `valid`; parameter
  `hover_thrust` (default = PX4's MPC_THR_HOVER) is the fallback. SITL x500 estimate: ~0.722; the
  airframe sets MPC_THR_HOVER 0.60, so the sim scripts export `PX4_PARAM_MPC_THR_HOVER=0.72`
  (with 0.60 the takeoff overshoot was 0.22 m instead of 0.05 m).
- `d` estimate (node, `update_disturbance`): low-pass (tau `disturbance_time_constant`, 1 s;
  <= 0 disables) of `a_measured (EKF ax/ay/az) - a_model(last T sent, d=0)`, in ENU world,
  clamped to +/- `disturbance_max` (3 m/s^2). Only updated in Offboard and off the ground; reset
  to 0 when land_detector says landed/maybe_landed/ground_contact (ground reaction would look like d).
- Thrust cost term is `T g/T_hover - (g - d_z)`, ref 0, weight 20 (same units as before). The
  reference MUST be the equilibrium thrust including d: with any other reference the plan always
  intends to throttle off later in the horizon, so the vehicle parks offset from the setpoint
  (the original F -> 0 reference caused the +4..6 cm high offset; d with ref g left +4 cm).
- `thrust_scale` (default 1, testing only) multiplies the thrust actually sent: a mismatch the
  controller can't see (PX4's hover estimate sees the scaled thrust, so it doesn't absorb it).
- mpc.log prints `T_hover`, `T`, `d_ENU` every 2 s (sim).
- Results 2026-12-10 (x4): nominal PASS, vertical error at step ends within +/-1 cm (was +4..6 cm),
  d_z ~ -0.07. thrust_scale 0.85 with d off: FAIL, sits 0.45 m low on every step. With d on: PASS,
  d_z -1.81 (theory -1.74 + the -0.07 baseline), vertical within +/-1.5 cm, settle ~2.5 s.

## MPC tunables, PX4 limits and rqt_reconfigure (added 2026-12-10)

- All tunables are ROS parameters of `/px4_mpc/mpc_quadrotor` with ranges (`declare_tunables` in
  `mpc_quadrotor.py`), applied to the running solver on change (`apply_tunables`; acados
  `constraints_set` lbu/ubu and `cost_set` W, no regeneration): `max_rate`, `max_yaw_rate`,
  `thrust_min`, `thrust_max`, `hover_thrust`, `use_hover_thrust_estimate`,
  `disturbance_time_constant`, `disturbance_max`, `thrust_scale`, `weight_*` (pos, vel, tilt, yaw,
  thrust, rate, yaw_rate, pos_terminal, vel_terminal; defaults in `MultirotorRateMPC.DEFAULT_WEIGHTS`).
- Ranges/defaults from PX4 parameters, read once at startup over MAVLink (`px4_params.py`,
  pymavlink, `mavlink_url` default `udpin:0.0.0.0:14540` = SITL's offboard link; waits up to
  `px4_param_timeout` 60 s, falls back to PX4's defaults): thrust bounds and hover range =
  MPC_THR_MIN..MAX, hover default = MPC_THR_HOVER, rate maxima = MC_ROLL/PITCH/YAWRATE_MAX.
  Descriptor ranges can't change after declaration, hence read-before-declare.
- The MPC's own rate limits stay small (0.5 / 1.0 rad/s) on purpose: PX4 does NOT clamp offboard
  rate setpoints (MulticopterRateControl passes them through; MC_*RATE_MAX only limit PX4's own
  attitude controller, 220 deg/s), and the MPC's model assumes rates change instantly.
- Out-of-range sets are rejected by rclpy; `thrust_min >= thrust_max - 0.05` by the node.
- `rqt_reconfigure` opens with the demo (launch arg `reconfigure`, default = `rviz`); select
  `/px4_mpc/mpc_quadrotor`. CLI: `ros2 param set /px4_mpc/mpc_quadrotor max_rate 0.3`.
- Verified 2026-12-10 headless: all 6 PX4 params read; live max_rate 0.3 / weight_pos 20 set
  mid-flight, test still PASS; out-of-range and thrust_min checks rejected.
- Pitfall: a Bash command line containing `mpc_quadrotor` gets killed by the test's cleanup pkill
  (exit 144); put such commands in a script file or run them in a separate call.

## Models: x500 and tricopter_base (added 2026-12-10)

- `--model x500|tricopter_base` on launch_sim.sh, launch_mpc_demo.sh, test_mpc_headless.sh.
  Per-model PX4 overrides in `scripts/sim_models.sh` (MPC_THR_HOVER: x500 0.72, tricopter 0.36).
- tricopter_base: PX4-Autopilot-AAM airframe 22001, coaxial Y6 (6 rotors), ~8 kg, MC_YAWRATE_MAX
  60, MPC_TILTMAX_AIR 20. Self-contained model (the other tricopter models need the `stewart`
  package's stewart_platform). Flew the setpoint test unchanged: PASS, 1-6 cm, hover est ~0.355.
- Switching models in SITL: SYS_AUTOSTART changes, so PX4 resets parameters for the new airframe.

## Trajectory tracking: circle (added 2026-12-10)

- Parameters (live, rqt_reconfigure): `trajectory` hover|circle, `circle_radius` (2 m),
  `circle_speed` (1 m/s), `circle_clockwise`, `yaw_mode` fixed|tangent. Circle is about the RViz
  marker, at its altitude; fixed yaw = marker yaw. `trajectories.py`: Hover, Circle.
- User wants NO smoothing: starting, and changing speed/radius/centre, are immediate reference
  changes (errors from that are the point). Only the phase is kept continuous while circling;
  a start from hover begins at the point of the circle nearest the vehicle (a radius-size step).
- Each step the trajectory is sampled at the N+1 shooting nodes; the MPC frame is at the
  reference's current point and heading (for hover = the old setpoint-error frame). Stage
  references include feedforward from the reference acceleration: f = a_ref + [0,0,g] - d gives
  the attitude reference (body z along f, reference heading; `attitude_from_acceleration`,
  vectorised) and the thrust term's reference |f| - (g - d_z); yaw-rate reference = heading rate.
  (So in hover with a horizontal disturbance the attitude reference now leans into it.)
- References are acados parameters: p = [T_hover, d (3), r (14)] per stage, cost y = y(x,u) - r,
  yref = 0, all set with one `set_flat('p')` (51 cost_set calls cost ~0.5 ms). Solution read with
  get_flat. Predicted and reference paths published at 10 Hz (~0.6 ms each to build).
- RViz: `/px4_mpc/reference_path` (horizon, green), `/px4_mpc/trajectory` (whole circle, grey).
- Loop budget: at 4x sim speed a 50 Hz step has 5 ms of wall time; mpc.log status line prints
  `loop X ms`. After the above: ~3.3-3.6 ms, 48-50 Hz at 4x (was 26 Hz before optimising).
- Tracking test has `--circle` (test_mpc_headless.sh --circle [--test-arg ...]); not needed by the
  user for now. One early run (with a 3 s ramp, since removed): 6 cm RMS, altitude 1 cm.

## Joystick flying (added 2026-12-10)

- `launch_mpc_demo.sh --fly --joystick [--model M]` (= launch arg `trajectory:=joystick`; also
  switchable live via the `trajectory` parameter). Sticks: QGC (Windows) USB joystick or virtual
  joysticks -> MAVLink MANUAL_CONTROL -> PX4 -> `/fmu/out/manual_control_setpoint` (already in
  dds_topics; SITL sets COM_RC_IN_MODE 1 = joystick) -> MPC.
- `StickCarrot` (trajectories.py), like PX4 Position mode: right stick = horizontal velocity in
  the carrot's heading frame, throttle = climb rate (centre = hold), yaw stick = yaw rate (+ =
  clockwise). The MPC horizon sees the carrot moving at the commanded velocity.
  Params: joystick_max_speed 2, joystick_max_climb 1, joystick_max_yaw_rate 0.8 rad/s,
  joystick_deadband 0.1, joystick_leash 2 m, joystick_min_altitude 0.5 m.
- Safety: throttle ignored until seen centred (QGC's virtual throttle may rest at the bottom);
  sticks older than 0.5 s = centred (hold); leash limits only stick motion (marker drags still
  move the carrot anywhere); carrot frozen while landed (else the leash caps the takeoff height).
- launch_sim.sh sets COM_RCL_EXCEPT=4 (bit 2 Offboard): losing joystick input (e.g. turning
  QGC's virtual joystick off) would otherwise trigger NAV_RCL_ACT = Return.
- MANUAL_CONTROL mapping (mavlink_receiver): x -> pitch, y -> roll, z 0..1000 -> throttle
  (z/500 - 1, so 500 = centred), r -> yaw; all /1000.
- Verified headless 2026-12-10 (pymavlink MANUAL_CONTROL on 14540): half forward 2 s -> 1.8 m
  along heading; full climb 2 s -> +1.95 m; full yaw right 2 s -> -94 deg; centred/no input holds.
- QGC setup (user side): virtual joysticks = Application Settings > General > Virtual Joystick
  (+ Auto-Center Throttle); USB = Vehicle Setup > Joystick: enable, calibrate, throttle mode
  "center stick is zero throttle".

## Joystick responsiveness (2026-12-10)

User found joystick flying laggy with drift on all axes. Measured with
`test_mpc_headless.sh --joystick` (stick steps as MAVLink MANUAL_CONTROL; `--test-arg --set
--test-arg NAME=VALUE` sets MPC params before flying), x500 at 2x:

| config | t90 | stop overshoot | drift last 2 s | cross (moving) |
|---|---|---|---|---|
| before (velocity-step carrot, max_rate 0.5, weight_rate 500) | 1.00 s | 1.10 m | 0.18 m | 0.34 m |
| disturbance estimator off | 0.95 | 0.96 | 0.14 | 0.31 |
| accel-limited carrot + braking reset + estimator freeze | 1.07 | 0.58 | 0.17 | 0.24 |
| + max_rate 1.0, weight_rate 100 | 0.74 | 0.18 | 0.08 | 0.18 |
| + max_rate 1.5, weight_rate 50 (now default) | 0.69 | 0.12 | 0.09 | 0.18 |

- Causes: (1) rate limit/penalty made tilting slow (the main lag); (2) velocity steps with zero
  reference acceleration, so no attitude/thrust feedforward; (3) on release the carrot stopped
  where it was while the vehicle was ~1 m behind at full speed -> overshoot and return;
  (4) the disturbance estimator absorbing rate-lag mismatch during manoeuvres (minor).
- Fixes: `joystick_max_accel` (3 m/s^2; 0 = old behaviour): carrot velocity is a state moving to
  the stick target at that acceleration, horizon reference carries the acceleration; on release
  (horizontal / vertical separately) the carrot restarts from the vehicle's position and
  velocity and brakes. `disturbance_freeze_rate` (0.1 rad/s): no d update while commanded
  roll/pitch rate exceeds it. Defaults now max_rate 1.5 (model.max_rate), weight_rate 50;
  setpoint-step test unchanged or slightly better; tricopter joystick test similar (0.08 m).
- Remaining cross-axis on x500 FORWARD moves (~0.16-0.2 m north): heading swings ~+3 / -6 deg.
  NOT motor saturation (checked in the PX4 ulog, rootfs/log/<date>/*.ulg, pyulog): motors
  0.58-0.85 in full-stick moves (0.47-0.95 in full climb), control_allocator_status 0%
  saturated, torque always achieved. What saturates is the MPC's own pitch-rate bound (1.5 rad/s
  for ~0.15 s, pitch reaching ~-24 deg). PX4's yaw-rate loop lags the MPC's yaw-rate command by
  ~0.3-0.4 s (vs ~0.1 s for pitch), so the MPC's yaw correction (it assumes instant rates)
  overshoots. The initial ~+3 deg kick during the hard pitch-down is not explained by the
  measured body yaw rate (~0) - unresolved; likely the EKF heading estimate moving during hard
  acceleration (attitude yaw changes while the gyro shows ~0 yaw rate), unverified.
  Yaw weights calmed to 160 / 40 (was 320 / 20): joystick cross 0.22 -> 0.19 m, steps still PASS
  (W5 D2 overshoot 0.19 m). 100 / 50: cross 0.14 m but W5 D2 overshoot 0.34-0.38 m. Options: slower yaw weights, PX4 MC_YAWRATE gains,
  or a first-order rate model (structural).

## Yaw tracking (added 2026-12-10)

- `/set_pose` uses the yaw of the requested orientation (roll/pitch ignored). ENU: 0 = east, 90 = north.
- No solver change for the frame: `mpc_quadrotor.py` rotates the state into a frame aligned with
  the setpoint yaw (position error, velocity, and attitude relative to the setpoint heading)
  before each solve. The MPC's cost drives attitude to identity, which in that frame is the
  setpoint heading; its outputs (thrust, body rates) are body-frame, so nothing is rotated back.
  Predicted path positions are rotated back for RViz.
- Tuning was needed (`controllers/multirotor_rate_mpc.py`): originally qz weight 0.2 vs yaw-rate
  weight 1000 and no terminal qz weight, so yaw was effectively uncontrolled (drifted 6-17 deg even
  at a yaw-0 target; verified by rerunning the test with the old weights). Now `Q_QZ` = 640 (stage
  and terminal) and `R_YAW` = 40 (LQR time constant ~ sqrt(4 R/Q) ~ 0.5 s). Yaw rate limit raised
  from max_rate/2 (14 deg/s) to `model.max_yaw_rate` = 1 rad/s. Roll/pitch weights unchanged.
- RViz marker: only the yaw ring is kept. Interactive marker controls act along the x axis of
  their orientation, so the yaw ring is orientation (w=1, y=1); the original `rotate_z` (w=1, z=1)
  was actually pitch, and the `move_y`/`move_z` names are swapped for the same reason (harmless).
- Test steps include yaw targets; result shows yaw error and yaw settle time (`--yaw-tol`, default
  5 deg). Baseline 2026-12-10: all yaw errors <= 0.1 deg, 90-180 deg turns settle in ~2.5-3.7 s.
  `trajectory_yaw.csv` and `trajectory_cmd.csv` (the MPC's FRD rate commands) are saved too.
- Pitfall hit: the NED->ENU quaternion formula `(w+z, x+y, x-y, w-z)` has norm sqrt(2): normalise
  before extracting yaw, or yaw reads e.g. 116.6 instead of 90 (exact only at 0/180).

## Sim time (everything runs on Gazebo's clock)

- `gz_clock_bridge` (px4_mpc executable, started by the launch file) republishes gz
  `/world/default/clock` as ROS `/clock` via the Gazebo Harmonic Python bindings: the apt
  `ros-humble-ros-gz-bridge` targets Gazebo Fortress and cannot talk to Harmonic.
- Every node in `mpc_quadrotor_launch.py` gets `use_sim_time` (launch arg, default true); the MPC
  stamps its PX4 messages with `self.get_clock()`. Launch arg `rviz:=false` skips RViz, the marker
  and the visualizer (used by the headless test).
- PX4 runs with `UXRCE_DDS_SYNCT=0` (set via `PX4_PARAM_UXRCE_DDS_SYNCT=0` in `launch_sim.sh` and the
  test): it then reads message timestamps as its own clock, which in SITL is Gazebo sim time.
  Note SITL saves this param, so a plain `make px4_sitl gz_x500` keeps it at 0 too; a wall-clock ROS
  node talking to that PX4 would have its Offboard setpoints rejected as stale.
- Gotchas:
  - The bridge must not subscribe before Gazebo publishes the clock: PX4's startup treats any
    `/world/*/clock` in `gz topic -l` (subscribers included) as "Gazebo already running" and then
    waits forever ("Timed out waiting for Gazebo world"). The bridge polls `topic_list()` first.
  - A pip protobuf 7.x in `~/.local` (from tensorboard, the user's ML work; don't change it) breaks
    gz-msgs10's generated code ("Descriptors cannot be created directly"). The bridge sets
    `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python` before importing.
  - `stop_mpc_demo.sh` and the test cleanup `pkill -f` patterns that include
    "ros2 launch px4_mpc", "gz_clock_bridge" and "mpc_quadrotor": run them in a Bash call whose own
    command line doesn't contain those strings (e.g. editing mpc_quadrotor.py in the same call),
    or they kill the calling shell (exit 144). Edit and test in separate calls.
  - Background Bash tasks seem to run in a separate process namespace: `pgrep`/`top` from another
    call can't see processes started there. Sample inside the same command.

Fixes made for this firmware (`sim-fixes-ign`, PX4 >= 1.16):
- PX4 publishes versioned topics with a suffix: the MPC subscribes `/fmu/out/vehicle_status_v1`
  (`/fmu/out/vehicle_status` exists but nothing publishes on it). Check `ros2 topic list` when
  other topics look silent.
- `mpc_quadrotor_launch.py`: `rviz_pos_marker` and px4_offboard's `visualizer` run with no
  namespace, as RViz's config expects `/rviz_target_pose_marker` and `/px4_visualizer/...`.

## Dependencies (installed 2026-12-10)

- **px4_msgs** (`~/px4_ws/src/px4_msgs`): PX4/px4_msgs with `msg/` and `srv/` replaced by the
  firmware's (`msg/*.msg` + `msg/versioned/*.msg`). Regenerate with `scripts/sync_px4_msgs.sh`
  after changing firmware branch or messages, then rebuild px4_msgs (~4 min).
- **px4_offboard** (`~/px4_ws/src/px4-offboard`): Jaeyoung-Lim/px4-offboard, for the RViz visualizer.
- **acados v0.4.5** built in `~/acados`, `acados_template` pip-installed (`--user -e`), casadi 3.6.7,
  `t_renderer` v0.0.34 in `~/acados/bin`. `ACADOS_SOURCE_DIR` and `LD_LIBRARY_PATH` set in `~/.bashrc`.
  Don't move to acados >= 0.5: this code sets `ocp.dims.N`, which 0.4.x migrates to
  `solver_options.N_horizon` but newer versions ignore. Keep numpy at 1.26.x (ROS Humble needs numpy < 2):
  pip-install with a `numpy==1.26.4` constraint.
- The MPC generates and compiles its solver at startup into the working directory;
  `run_mpc.sh` uses `~/px4_ws/mpc_run`.
- **Micro XRCE-DDS Agent v2.4.3** built from source in `~/Micro-XRCE-DDS-Agent`, installed to
  `~/.local` (`~/.local/bin/MicroXRCEAgent udp4 -p 8888`).
- Not done: `sudo rosdep init && rosdep update` (needs the user's password).

Build:

```bash
cd ~/px4_ws && colcon build --symlink-install && source install/setup.bash
```

## Ground-target constraint (mpc_ground_target)
The base MPC is tagged `base-mpc`. Constraint experiments extend it through hooks rather than
editing it: `MultirotorRateMPC` (`init_params`, `cost_expressions`, `cost_weights`,
`configure_ocp`, `apply_weights`, `set_stage_params(..., extra)`) and `QuadrotorMPC`
(`MODEL_CLASS`, `MPC_CLASS`, `TRAJECTORIES`, `WEIGHT_RANGES`, `extra_tunables`,
`set_mpc_params`, `publish_extras`). With no subclass the base behaves as before.

- `models/multirotor_pointing_model.py`: a body-fixed line, forward and `line_angle_deg`
  (default 70) below body x, hits the ground at p_g. Five extra parameters per stage: the circle
  centre (MPC frame), its radius, the ground z (MPC frame) and the angle.
- `controllers/multirotor_pointing_mpc.py`:
  - Cost: |p_g - c|, with weights `pointing` / `pointing_terminal`. The horizontal position
    weights are zero while the target is active.
  - Soft constraint: |p_g - c|^2 / r^2 - 1 <= 0 at stages 1..N, with slack cost
    `circle_slack`. The QP needs h normalised like this: with |e|^2 - r^2 and lh = -1e9 it hit
    50 QP iterations, 27 ms per solve. Normalised it takes 6 iterations, about 4 ms.
  - Generated code goes in `c_generated_code_pointing`.
- `trajectories.GroundTarget(StickCarrot)`:
  - The carrot is the circle: x, y are its centre, z the vehicle height, yaw its heading.
  - `sample()` returns the level vehicle reference L = z / tan(angle) behind the centre, with
    v and a differentiated through L and the yaw, plus 'target'.
- `mpc_ground_target.py`:
  - Mode `trajectory:=ground_target`. In the other modes the controller is the base MPC.
  - RViz MarkerArray `/px4_mpc/ground_target`: the line, the hit point (green inside / red
    outside), the circle and heading arrow, and the predicted hit points.
  - Logs hit-point statistics every 2 s.
- Launch: `controller:=mpc_ground_target trajectory:=ground_target`, or
  `launch_mpc_demo.sh --ground-target`.
- Headless test: `--joystick --mpc-arg controller:=mpc_ground_target --mpc-arg
  trajectory:=ground_target --test-arg --node --test-arg mpc_ground_target`. Its position metrics
  are for the vehicle, not the hit point; read the node's log instead.
- Kill patterns use `[p]x4_mpc/mpc_ground_target` (the executable path): a bare
  `mpc_ground_target` matches the test's own command line (`controller:=...`), and the test
  kills itself.

First run (tricopter, 2x, stick steps at 2 m/s and 3 m/s^2, radius 1 m):
- Hit point at 0.1–0.6 of the radius on average.
- Briefly outside, up to 1.2 r, about 7% of the time when the sticks first move. The soft
  constraint gives way while the attitude lags.
- Loop 3.5 ms.

### Wobble / runaway fix (2026-12-10)
In a live x500 flight the vehicle wobbled at 8 m, with every rate command saturated and yaw swinging
±40°. It then flipped and flew about 120 m away. Causes, from the ulog and solver experiments:

1. **Unreachable references.** Tilting by θ moves the hit point by h θ / sin²(angle), so a 1 m circle
   allows about 17° of tilt at 3 m but only about 6° at 8 m. The stick reference still asked for
   3 m/s² (17°) and instant yaw-rate steps.
2. **Tilting the line is a "cheat".** When the circle is out of reach, the cheapest way to reduce the
   violation within 1 s is to pitch the line: nose-up flings the hit point forward while flying the
   vehicle backwards. This is positive feedback, and in a standalone solve it happens even with every
   pointing cost at zero.
3. **Unmodelled rate-loop lag.** The MPC assumed instant rates and used attitude, including yaw, as
   a fast actuator. The x500's yaw loop lags about 0.5–0.8 s.
4. **No horizontal anchor.** The horizontal position weight was zero, so nothing held the vehicle.

Fixes, all in the extension (the base is unchanged apart from three new hooks: `initial_state`,
`augment_state` and `carrot_config`):
- The model has rate states with a first-order lag, x of 13 states. The node feeds measured rates from
  `vehicle_odometry`. Fitted from SITL logs: roll/pitch 0.06–0.09 s; yaw about 0.5 s on the tricopter
  and 0.8 s on the x500, both poor first-order fits. Sliders: `rate_lag_rp` 0.08, `rate_lag_yaw` 0.5.
- `GroundTarget.limits`:
  - Acceleration is limited to g tan(`target_tilt_share` · θ_allowed).
  - Yaw acceleration is limited to that divided by L.
  - The leash is at most the radius.
- Soft tilt limit (`max_tilt_deg` 30) and a soft constraint that the line keeps pointing down.
- Terminal tilt weight (`tilt_terminal`) and a horizontal anchor (`anchor` / `anchor_terminal`).
- Fallback: beyond `target_fallback` (2.5) radii the node turns the constraint off (base tracking).
  It turns it back on once the hit point is inside the circle.

Results:
- Aggressive stick script (`--test-arg --stick-script`: climb to 8 m, reversals, yaw), x500 at 2x:
  | Version | Result |
  |---|---|
  | Previous | FAIL: flipped (tilt 179°), hit the ground, 64 m away |
  | New | PASS: hit point inside 100% after takeoff, tilt ≤ 6°, rms rates 0.1 rad/s |
- Stick steps at 3 m: hit point inside 100% of the time, t90 1.4 s (slower, limited by the geometry).
- Loop 4.3 ms.

### Circle speed and track (2026-12-10)
- `joystick_max_speed`:
  - Slider max is PX4 `MPC_VEL_MANUAL` (Position mode's full-stick speed, 10 m/s by default) in
    both nodes.
  - Ground-target default is that value. The base joystick default stays at 2 m/s.
- Result on the x500 at 3 m, 1 m radius, tilt share 0.5:
  - It reaches 9 m/s in 6.1 s, at the geometry-limited acceleration of about 1.4 m/s².
  - The hit point stays inside the circle the whole time.
  - Braking uses the same limit, so it needs about 35 m (7 s) to stop from 10 m/s.
- `/px4_mpc/target_track`: the circle centre's ground track (nav_msgs/Path, 10 Hz, last 1000
  points), drawn in RViz as "Circle track".

### Two-stage ground target (2026-12-10; previous controller tagged `ground-target-v1`)
- *The binary stages below were replaced by a continuous blend, see "Blended aggressiveness".*
- **Stages** (`GroundTarget.update`, mode switching in `mpc_ground_target.set_mpc_params`):
  - **Precise:** geometry-limited acceleration and yaw acceleration, leash at most the radius,
    circle constraint on.
  - **Manoeuvre:** entered when the commanded velocity differs from the circle's by more than
    `manoeuvre_speed_change` (1 m/s), or the yaw rate by more than `manoeuvre_yaw_rate_change`
    (0.3 rad/s). Releasing the sticks at speed counts. The circle then accelerates and brakes at
    `manoeuvre_accel` (default PX4 `MPC_ACC_HOR_MAX`, 5) with yaw-rate steps, and the MPC tracks
    the level reference with the constraint off. The tilt limit stays on in every stage.
  - **Back to precise** needs all of: the commanded change below 1/5 of the thresholds, the
    vehicle's velocity within 0.5 m/s of the reference, and the hit point inside the circle.
- **Leash:** `StickCarrot.LEASH_STOPS = False` for `GroundTarget`. It holds position and keeps
  velocity; zeroing velocity looked like a big stick change and made the stages flip during
  cruise.
- **Drag:** linear horizontal drag in the pointing model (`drag_coefficient`). It's set per model
  by `sim_models.sh sim_model_mpc_args`: x500 0.12, tricopter 0.016, from rotorDragCoefficient,
  rotor speed and mass. Without it, the disturbance estimate absorbed about 1.2 m/s² of drag at
  10 m/s and kept pushing after stopping. That led to a crash: the solver's commands flipped
  between opposite limits every step, then turned non-finite, which PX4 executed as full-rate
  commands with zero thrust.
- **Guarded solve** (`solve_mpc`): a solver error, a non-finite result, or 4 consecutive sign
  flips at the rate limit switch to tracking mode and reset the solver. If that fails too, it
  sends hover thrust with levelling rates. Never sends non-finite commands.
- **RViz:**
  - Stick-input arrow at the centre: the commanded velocity change, scaled so the circle's edge
    is the manoeuvre threshold. Green inside, red beyond.
  - The circle is cyan in the precise stage and orange in manoeuvre or tracking.
- **Results** (x500 at 2x):
  - Full stick to 10 m/s: t90 1.95 s (was 6.1), stop in about 11 m (was 35).
  - Small corrections (0.8 m/s): stay precise, hit point within 0.1 r.
  - Aggressive script: PASS, but tilt reached 51° (p95 32°): the 30° limit is soft.
  - Base regression: PASS. W5 D2 overshoot 0.36–0.45 m, the same on the `base-mpc` tag code,
    so that's the base MPC, not these changes.

### Blended aggressiveness (2026-12-10; replaces the binary manoeuvre switch)
- **Why:** the 1 m/s switch threshold was 10% of the stick at 10 m/s full scale, so the circle was
  easy to punch out of. The jump to 5 m/s² plus the weights switching all at once gave large
  pitch and roll overshoots (aggressive script: 51° tilt).
- **Stick shaping** (`GroundTarget.stick_targets` / `shape`): the precise zone is stick ≤
  `precise_stick` (0.6, after the deadband). In it, speed = `precise_speed` (2 m/s) × (m/m_p)²
  and yaw rate goes up to `precise_yaw_rate` (0.3 rad/s). Beyond it, both rise linearly to
  `joystick_max_speed` / `joystick_max_yaw_rate`.
- **β (0 = precise, 1 = base joystick):** the largest of:
  - the stick beyond the precise zone;
  - the circle's speed above precise_speed;
  - while braking from above precise_speed, sqrt(speed still to shed / max speed), so it keeps
    braking firmly all the way to the stop.

  β changes at most 1/`blend_time` (1 s) per second, doesn't fall while the hit point is outside
  the circle (`beta_hold`), and is forced to 1 in fallback (`beta_force`).
- **β scales:**
  - acceleration from the geometric limit to `joystick_max_accel` (3, the base joystick's;
    `manoeuvre_accel` was removed);
  - yaw acceleration from the geometric limit to 4 rad/s²;
  - the leash from the radius to `joystick_leash`.
- **MPC** (`MultirotorPointingMPC.set_blend`):
  - xy position weights go from anchor to pos (stage and terminal);
  - pointing, terminal-tilt and circle-slack costs are multiplied by (1−β);
  - circle radius r/(1−β) (`circle_radius`), inactive near 1;
  - weights are re-sent only when β moves by 0.02.

  The tilt limit and the guarded solve are unchanged.
- **RViz:** the arrow is the stick itself; the circle's edge is the end of the precise zone. The
  circle colour blends cyan to orange with β.
- **Test option:** `mpc_tracking_test.py --stick-level` sets a partial horizontal deflection for
  the steps.
- **Results** (x500 at 2x):

  | Run | Result |
  |---|---|
  | Aggressive script | PASS, tilt max 32° (p95 29°), rms rates 0.62. Base joystick on the same script: 35° / 27° / 0.67 |
  | Full stick, 10 m/s | t90 3.3 s, stops in about 20 m, drift in the last 2 s 0.3 m |
  | 55% stick (1.4 m/s) | t90 0.95 s, overshoot 3–4 cm, hit point inside 100% (≤ 0.7 r) |
  | 35% stick (0.43 m/s) | tilt ≤ 5° |
  | Base regression | PASS |
- **Gentler defaults** (user, same day: "easy to track a moving circle up to around 5 knots"):
  - `precise_stick` 0.7, `precise_speed` 3 m/s, `blend_time` 2 s.
  - β grows with the square of the stick beyond the precise zone.
  - Results:
    - 5 kn cruise (2.57 m/s, 68% stick, 12 s): hit point inside 100% (typically 0.05–0.3 r,
      max 0.9 r), tilt ≤ 14°.
    - 78% stick (4.3 m/s): inside 100%.
    - Aggressive and full-speed runs: PASS (tilt 32° / 24°).

## Whale follow (added 2026-12-10)
The ground target is for a whale-tracking drone; the detector (the user's whale_seg project:
body-only instance masks) will be projected onto the ground. The controller must not rely on
the detector's tracking: **the contract is a ground mask only**, with no identities.
- **Contract:** `/whale/ground_mask`, nav_msgs/OccupancyGrid in `map` (ENU), axis-aligned:
  -1 unseen, 0 seen, 100 whale.
- **`whale_sim`** (`whale_sim.py`, launch arg `whales:=true`, `launch_mpc_demo.sh --whales [N]`)
  simulates this mask:
  - Ellipses 2 m × 5 m × a random scale of 1–2, moving with random speed and turn rate
    (0.3–5 m/s).
  - Only what a pinhole camera along the body line sees: 80° HFOV, 16:9, 60 m range.
  - Also publishes `/whale_sim/markers` (true outlines, camera footprint) and `/whale_sim/truth`
    (PoseArray, for tests).
  - Scenario `pass` (tests): one whale (scale 1.4) heading east at 1.5 m/s along y = 1, starting
    once the vehicle is above 6 m.
- **`whale_tracker.BlobTracker`** (runs in mpc_ground_target, on each mask). The user asked
  that **no shape be fitted or assumed** (real masks are amorphous; the simulated whales stay
  ellipses).
  - Each track keeps a template: the blob's own cells in a body frame that moves with the whale.
  - Each mask is registered against the template with **point-to-plane ICP on the blob's
    outline**: whale cells next to *seen* water, so edges cut by the camera's view don't count.
  - The match distance tightens from 2 m to 0.45 m; damped least squares keeps unconstrained
    directions at the prediction.
  - A constant-velocity Kalman filter runs on (x, y, rotation). A cut-off blob counts for less:
    position std ×2, rotation ×4.
  - The template is refreshed when the blob is fully in view (or bigger than a cut-off template),
    placed with the raw ICP pose.
  - Lessons, each found offline (scratchpad `whale/offline*.py` plus unit tests):
    - ICP on all cells sees no motion: every grid cell has an exact match at zero shift.
    - Point-to-point on outline cells reads a 0.3 m shift as 0.05 m: cells on the long sides
      match exactly, and the informative ends got trimmed as outliers.
    - With only the rounded head in view, rotation is poorly observed and wandered by up to 60°.
  - Confirmed after 3 hits, dropped after 3 s unseen. About 1 ms per mask.
- **`whale_tracker.WhaleFollow`** (in `GroundTarget`): idle → candidate → locked.
  - **Candidate:** a whale cell within the circle's radius, sticks within the precise zone, and
    the circle moving less than 3 m/s relative to that spot on the whale.
    - It used to also require aggressiveness β < 0.05. In flight, far-outside fallbacks during
      manoeuvring held β up for seconds, and the user could hardly lock on.
  - **Lock:** after `whale_capture_time` (0.5 s).
  - **Locked:** the circle holds **the spot where the pilot left it**, not the whale's centre
    (the user asked for this).
    - The spot is a body-frame point, snapped onto the nearest whale cell if it's just off the
      whale; the sticks move it.
    - drift = α(spot velocity, translation + rotation, + pull), with pull =
      `whale_pull_gain` (1.0/s) × (spot − centre), at most 3 m/s. α ramps over
      `whale_ramp_time` (1 s). β is at least α × `whale_beta` (0.3).
  - **Release:** stick beyond `whale_release_stick` (0.15 of the outer zone). That whale is then
    blocked until the circle leaves it, or until the sticks have stayed in the precise zone for
    2 s (so an accidental release recovers by itself). A dropped track also releases.
  - `whale_follow` turns it on or off. `whale_align_yaw` (off) turns the heading towards the
    whale's direction of travel.
- **RViz:**
  - "Whale mask" (Map, costmap colours), "Whales (truth, camera)", "Whale tracks".
  - Tracked whales are drawn as their template cells (POINTS): blue tracked, yellow candidate,
    green locked, plus a sphere on the spot.
- **Status:** `/px4_mpc/whale_lock` (String: idle / candidate N / locked N).
- **Tests:** `mpc_tracking_test.py --whale-test` with `whales:=true
  whale_scenario:=pass|wander`, plus `--whale-busy` and `--whale-track-time`. The scenario
  `wander` is `pass`, then after 20 s it wanders (speed mean 2.5 m/s, turn sigma 0.1 rad/s).
  - The score is the circle's distance to its spot, measured in the true whale frame.
  - `--whale-busy`: fly to the whale with the stick ∝ distance / 20 m (full stick far away), then
    let go at 4 m.
  - The first two busy-pilot patterns were test bugs, not controller faults:
    - One-second left/right reversals: with acceleration limited, they drift (offline repro).
    - A bang-bang chase: it overshot by its braking distance.
  - Results, x500 at 2x, shape-free tracker:

    | Test | Result |
    |---|---|
    | pass | spot 0.48 m mean / 0.68 m max |
    | wander, seeds 1 and 2 | spot 0.55 / 0.96 m and 0.68 / 1.18 m |
    | busy, two runs | lock 0.4 s after the sticks were centred (old controller: 1.5 s, then FAIL on the spot); spot 0.1 / 0.24 m |
    | Aggressive script with 6 random whales | PASS |

  - Tilt while tracking 1–9°; release 0.05–0.1 s.
- **Earlier tuning, kept:** whale_beta replaced extra acceleration alone, which brought back the
  runaway (10 m sideways drift, 51° tilt). The wander test before/after that tuning: mean from
  centre 1.38 / 0.87 m → 0.36 / 0.45 m.
- **RViz follows the vehicle:**
  - The base node broadcasts TF map → `base_link` (pose) and map → `base_follow` (position
    only, map axes) at 25 Hz.
  - config.rviz's Orbit view targets `base_follow`. Set Target Frame to `<Fixed Frame>` in the
    Views panel for a fixed view.
- **Kill patterns:** stop_mpc_demo.sh and test_mpc_headless.sh must include
  `[p]x4_mpc/whale_sim`. Before that was added, stale whale_sims survived the tests and
  published a second set of whales.

## Simulated GPS (PX4 fork, gz_bridge; added 2026-12-10)
The real drone has a Here4 with **no RTK base**, so the sim GPS models an uncorrected receiver.
`src/modules/simulation/gz_bridge` in PX4-Autopilot-AAM (`GZBridge.cpp`, `parameters.c`) replaces
the old hard-coded noise (a few cm, settles in under a second) with these parameters:
- `SIM_GPS_RATE` 10 Hz: decimates gz navsat, which runs at 30 Hz in the model sdf.
- `SIM_GPS_DELAY` 110 ms: matches the `EKF2_GPS_DELAY` default. The output is queued and released
  from the IMU callback.
- Position error: Gauss-Markov wander `SIM_GPS_H_SD` 0.7 m (per axis) / `SIM_GPS_V_SD` 1.5 m with
  `SIM_GPS_TAU` 120 s, plus white noise `SIM_GPS_WN` 0.05 m.
- `SIM_GPS_VEL_SD` 0.05 m/s: white velocity noise.
- The reported eph / epv / s_variance follow the noise settings.

For a clean GPS, set the SD parameters to 0.

Checked from the flight logs (`vehicle_gps_position` at 10 Hz; `sensor_gps` is only logged at 1 Hz):
- Over a 73 s flight the EKF position drifted from truth by up to 0.5–0.6 m horizontally and 1.1 m
  vertically. Velocity error was 0.1 m/s std.
- The delay shift is exact. Truth vs GPS already had about a -35 ms offset, so the net is about 80 ms.
- The base test and the whale wander test still PASS.

whale_sim now projects the masks from Gazebo's true pose (see "Whales in Gazebo"), so GPS error
reaches the tracker as it will with a real camera.

## Whales in Gazebo (added 2026-12-11)
- **World:** `--world sea` on `launch_sim.sh`, `launch_mpc_demo.sh` and `test_mpc_headless.sh`
  sets `PX4_GZ_WORLD`. `--whales` on the demo implies it.
  - The sea world lives in the gz models submodule on branch `remora` of PX4-gazebo-models
    (branched from `sim-fixes-ign` on 2026-12-11 for the whale work):
    `worlds/sea.sdf` is default.sdf with the grey ground visual swapped for `models/sea_surface`.
  - `sea_surface` is a 1 km OBJ quad whose UVs tile a generated, seamless `water.png` every 20 m.
  - The ground plane's collision is kept, so take-off and landing work as before.
- **`gz_whales.py`** (used by whale_sim; launch argument `whale_gazebo`, default true):
  - **Spawning:** spawns `whale_<i>` through `/world/<w>/create`. Each is a static ellipsoid with no
    collision, sunk so its waterline ellipse is the mask ellipse.
  - **Moving:** moves the whales with one `/world/<w>/set_pose_vector` call at `gazebo_rate`
    (20 Hz sim time), extrapolated from the 10 Hz whale step.
  - **True pose:** reads the vehicle's true pose from `/world/<w>/dynamic_pose/info`, throttled to
    25 msgs/s. The model is found by the regex `(x500|tricopter)..._N`, or set with `gz_model`.
  - The world is auto-detected, with retries until Gazebo is up.
  - Cost, measured: about 5% CPU for the pose updates and 3% for the subscription. The masks
    themselves take about 55% at 2x.
- **Protobuf:** the gz Python messages need `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python`, set
  before any protobuf import (the same issue as gz_clock_bridge).
- **Masks from the true pose:** the true camera sees the true whales, and the image is placed with
  the EKF pose. For a cell g in the map frame, the true ground point is
  `p_true + (g - p_est) * h_true / h_est`.
  - p_est is interpolated at the truth's sim timestamp, because PX4 runs on Gazebo's clock. A 40 ms
    mismatch at 5 m/s would read as 0.2 m.
  - The offset is then smoothed with tau 1 s.
  - `/whale_sim/truth` and the truth markers are shifted into the map frame the same way, so the
    test metrics compare like with like.
  - whale_sim logs "EKF vs Gazebo truth" every 10 s. A wander run showed -1.1 m east after about
    80 s, which matches PX4's own groundtruth topic in the ulog.
- **gz_clock_bridge:** `gz_topic` now defaults to '' = the first `/world/*/clock`, so it works
  with any world.
- **Offscreen render check** (no window): run a private `gz sim -s --headless-rendering` with
  `GZ_PARTITION` set and a server config that loads the Sensors system (ogre2). Spawn a camera
  model and save one frame from its gz Image topic. Gazebo segfaults on kill afterwards; that is
  harmless.
- **Results:**
  - sea pass: spot error 0.28 / 0.44 m.
  - sea wander, seed 1: spot error 0.50 / 0.84 m, PASS.
  - base test on the default world: PASS.
- **Self-kill trap:** never name `mpc_quadrotor_launch.py` in your own command lines (it matches
  `[m]pc_quadrotor`).

## Remora drone sim: x500_siyi, SIYI emulator, `--real` (added 2026-12-11)
The user's real drone (REMORA-AAD/remora, cloned at `~/remora`) has a SIYI A8 mini gimbal camera
(SIYI SDK over UDP 37260, H.265 RTSP `rtsp://192.168.144.25:8554/main.264`) and an Ainstein US-D1
radar altimeter. The sim reproduces both so remora runs unchanged:
- **Model `x500_siyi`** (airframe 4022 in PX4-Autopilot-AAM; models `x500_siyi` and `siyi_a8_mini`
  on PX4-gazebo-models `remora`): a 3-axis gimbal (velocity-commanded joints), a 1280x720 camera
  with the real intrinsics and distortion, and a downward 1-ray gpu_lidar standing in for the
  US-D1 (10 Hz, 0.315-50 m). It reaches MAVROS as `/mavros/rangefinder`.
- **`siyi_sim`** stabilises the gimbal from the true attitude (Gazebo odometry). Pitch rate comes
  from RC aux1, yaw stays centred, and it starts 70 deg down. It also hosts `siyi_emulator.py`:
  - the SIYI SDK server (the commands remora's `siyi_sdk.py` uses: firmware, hardware ID (A8 mini),
    attitude, gimbal speed, centre, set angles, data stream);
  - the RTSP H.265 server. The encoder is `auto`: ffmpeg `hevc_nvenc` when it works, else x265.
    GStreamer 1.20's nvh26xenc can't be used: the 621 driver dropped its legacy presets.
- **`launch_mpc_demo.sh --real [--whales] [--fly] [--no-rviz]`**: no MPC (`controller:=none`), PX4
  in Position mode (`auto_fly.sh --position`: takeoff, then posctl), plus a 4th tab `remora`
  (`run_remora.sh`, `~/remora_ws` with a symlink to `~/remora`; remora branch `sim_integration`):
  MAVROS on udp 14540 plus remora's nodes, with `camera_node_sim` (the hardware camera_node with
  its Jetson GStreamer elements swapped for software ones).
  - Needs `sudo ip addr add 192.168.144.25/32 dev lo` once per WSL boot (the SIYI's address).
  - `launch_sim.sh --no-video` keeps PX4's GstCameraSystem off QGC's port 5600, which gets
    remora's overlay stream instead.
- **MAVROS link** (udp 14580 -> 14540) is restarted at about 92 KB/s, like the real 921600-baud
  serial link (it was 4 MB/s, costing about 1.7 cores in MAVROS), with DISTANCE_SENSOR at 50 Hz.
- **GStreamer + rclpy crash** on desktop Ubuntu: GStreamer loads libunwind, which breaks FastDDS's
  exception handling, so node creation segfaults or aborts. Fix: load
  `ctypes.CDLL('libgcc_s.so.1', RTLD_GLOBAL)` before importing gi (done in camera_node_sim).
- The camera bridge to `/camera/image_raw` only runs with RViz. The user prefers demos without
  RViz (`--no-rviz`), since the laptop is CPU-bound.

## Herelink controller (added 2026-12-11): `launch_mpc_demo.sh --real --whales --herelink --no-rviz`
The user's real Herelink flies the sim, as on the real drone:
- The Herelink is in dual control as the **secondary**, with the laptop as its main.
  `scripts/herelink_bridge.py` runs on Windows (WSL NAT can't do LAN/mDNS). It advertises the
  laptop as a Herelink main and forwards its SBUS packets (UDP 16666) to WSL.
- `herelink_rc` (px4_mpc) sends SBUS1 to PX4 as RC (RC_CHANNELS_OVERRIDE on port 14280). PX4
  applies the real drone's RC calibration and mapping (`config/remora_rc.params`, from the
  user's parameter export): RC only, as on the drone. SBUS2 steers the simulated SIYI, like the
  real gimbal's direct SBUS input.
- Telemetry: a PX4 link (UDP 14590 <-> Herelink 14550) in PX4's normal streams (the user's choice;
  `telemetry_mode`). PX4 has no `-m normal`: omit -m.
- Video: remora's overlay goes to 127.0.0.2:5600, and herelink_rc relays it to the Herelink's
  UDP 5600 (and the laptop).
- The sea world's origin is Exmouth Gulf, WA (-21.95, 114.22); it was PX4's Zurich default.
- `--fly` (with --real) takes off to `--start-alt` (20 m; MIS_TAKEOFF_ALT set for the climb, then
  restored) and switches to Position mode. herelink_rc holds the Herelink's telemetry and video
  until PX4's preflight checks pass and, with --fly, until auto_fly creates `~/px4_ws/.sim_airborne`,
  so the pilot picks the drone up hovering (no boot warnings or takeoff on the Herelink).

## Biopsy darts and tether (added 2026-12-12): `px4_mpc/darts.py`, stepped by whale_sim
- Trigger (MAVROS `/mavros/rc/in` ch16 > 1900) with the safety off (ch14 <= 1900, remora's red
  reticle) fires a dart from the x500_siyi `launcher_link` (remora's `launcher` TF: 0.1 m left,
  67 deg down; tube visual only). Any number per flight; pool of 10 darts, oldest reused.
- Darts are 2x real size (40 x 300 mm) and half speed (25 m/s) to be visible on the video. Launch
  angle 63.7 deg (param `dart_angle_deg`, settable live) so a ballistic dart lands on remora's
  straight-line reticle from 20 m. Kinematic (no Gazebo physics): ray tests against the whales'
  posed meshes; a whale hit bounces it 2.4-4 m up, then it floats; a sea hit floats it.
- Tether: 12 m neon-yellow, newest dart only (firing cuts the old one), position-based-dynamics
  chain of 0.25 m links (~2.5 ms/frame, unconditionally stable); taut at 12 m it catches the
  dart (from 20 m it can't reach the water: fly below ~10 m); on the water line pays out to
  12 m, then tows. Spool ch15 held reels in at 1 m/s; at the muzzle the dart is stowed.
- whale_sim catches dart errors (darts disabled, whales keep running).
- Takeoff waits for whale_sim's `~/px4_ws/.whales_spawned` (actor loading stalls Gazebo; taking
  off during it once ended in a NaN termination). During the auto climb COM_RC_OVERRIDE is 0
  (sticks can't take over); afterwards it is restored and MIS_TAKEOFF_ALT reset to default.
- Gimbal (siyi_a8_mini): commanded pitch capped at 90 deg down from the horizon (siyi_sim), but
  the pitch joint reaches 135 deg down from the body, so stabilization holds straight down
  through nose-up tilt, like the real A8.

## Status board (added 2026-12-12): `px4_mpc/sim_status.py`, `scripts/run_status.sh`
- First tab of the demo window (focused; `--no-status` to skip): sim time / RTF, CPU, Gazebo
  camera fps, remora's video to the Herelink (herelink_rc counts RTP frames: /herelink/video_stats
  [fps, kbit/s, sent]), HUD rate, PX4 mode/battery/alt/GPS, Herelink sticks and release, payload
  channels, gimbal, whales, darts, PX4 status texts.
- Darts: whale_sim publishes /darts/events (std_msgs/String JSON: fired / hit (whale, region) /
  water (nearest whale, miss) / taut (stopped short by the tether) / stowed, with aim_err from the
  straight-line 67 deg aim point). Outcomes appended to ~/px4_ws/dart_log.csv.
- Tether origin: params tether_x/y/z (body FLU, default 0, 0.30, 0), live-settable, so the line
  enters the video from the left.
- run_remora.sh restarts remora (up to 5x) if camera_node isn't connected to the SIYI RTSP 20 s
  after starting (it never retries; a 0 fps "to Herelink" on the board is this).

## Water optics, dart water entry, whale turns (added 2026-12-12, later)
- Low-angle opacity: sea_ripples spawns its 24 frames at 5 transparency levels (0.35 -> 0) and
  picks the level from the gimbal camera's look angle (/siyi/attitude): contrast of something
  0.5 m down against the reflected sky (Fresnel, sky ~15x the light from under the water).
  36 x 8 = 288 models cost ~25 % frame rate; 120 is the compromise.
- whale_sim `refraction`: each whale is drawn deeper by the line-of-sight path factor (render
  only; physics, darts and masks use the true depth); backs keep refraction_back m showing.
- Darts hitting only water plunge (quadratic drag, buoyancy) to ~1.1 m, rise and float.
- Whale turns: TURN in whale_mesh.py was the wrong sign (tail swung outward); now negative and
  ~1.6x; bank -0.30 x turn; turn gain length/0.45, tau 1.0 s.
- sea.sdf magnetic_field was still Zurich's after the move to Exmouth: EKF2 rejected GPS (mag
  inconsistent), dead-reckoned, and aborted climbs ("invalid setpoints", blind land /
  termination). Now Exmouth's field from PX4's own WMM tables. Keep it in step with the origin.
- run_remora.sh watches camera_node for the whole run (restart after 20 s disconnected).

## Moving water, loading banner, dark drone (added 2026-12-12)
- `sea_ripples` (started with sea_lighting): 36 frames of a 3 s looping wind-ripple normal map
  (capillary-gravity dispersion, 0.25-4 m, 11 deg mean slope like the old static map), cached in
  ~/px4_ws/.cache/sea_ripples, spawned as copies of the water surface and swapped at 12 Hz. The
  static surface is now its own model `sea_water` in sea.sdf (parked once frames are in).
  Touches ~/px4_ws/.sea_ripples when spawned; auto_fly `--wait-file` (repeatable) waits for it
  and the whales.
- sim_status loading banner: stages Gazebo, PX4, preflight, then `expect` (whales, ripples,
  climb, video) from launch_mpc_demo.sh; READY TO FLY + bell when done.
- x500_base frame mesh (shared by all x500 models in the fork): legs dark grey (ambient AND
  diffuse: the light ambient alone kept them pale), less specular; launcher matte 6 % grey.
- Tether: fixed 1/120 s steps (Verlet jitters with varying dt), more damping, drawn from a 50 ms
  low-passed copy: ~2.5x less frame-to-frame jitter.
- stop_mpc_demo.sh kills run_remora.sh first: its camera retry loop otherwise relaunches remora
  during a stop, leaving a stale copy that fights the next run's camera (0 fps to the Herelink).

## Sea visuals (added 2026-12-11)
- **Whales:** 6 by default, total length uniform in 10-17 m (`length_min`/`length_max`). Rigged
  blue_whale mesh via `whale_mesh.py`, no shadows. Gazebo can't deform a static mesh, so poses
  are baked:
  - 20 phases of the file's own "Swimming" animation (4.1 s cycle, swing scaled by
    `swim_amplitude` 0.5 so the flukes stay under while cruising), times 5 sideways turn bends;
  - 17 dive bends built on the cycle's calm frame.
  - That is 117 poses x 6 whales, all spawned at once and parked at `PARK` (2e4, 2e4), outside
    every camera's view, so parked models aren't drawn. The mesh is ~2400 triangles.
  - `whale_sim.Swimming` picks the pose. The tail beat is paced by speed and size, the body curves
    with turn rate / speed and banks slightly. Before a dive the whale finishes its stroke and
    straightens out, then the dive bend eases in, so there is no jump. The masks use the same pose.
- **Underwater:** `sea_surface` is a transparent surface, three tinted transparent layers and an
  opaque floor at 3.2 m, so shallow whales show through and fade by about 3 m. **Transparent
  visuals are drawn in declaration order**: keep the layers declared deepest first.
  - whale_sim masks include parts within `visible_depth` (default 1.5 m) of the surface. The
    footprint skips downward-facing triangles and buckets triangles by size: about 3 ms per whale.
- **Glare:** a generated ripple normal map, roughness 0.15, and the sun at full specular give a
  glitter path.
- **`sea_lighting`** (launch arg `sea_lighting`, set with the sea world): the sun arcs over a
  20 min cycle with Ornstein-Uhlenbeck cloud cover; cloud dims the scene and removes the glare.
  It uses Gazebo's `/world/<w>/light_config` and runs on **wall time**: following `/clock` in
  Python cost about 0.3 core.
- **White water and blows** (`whale_effects.py`, drawn by gz_whales; assets from the
  `whale_effects` model's `generate.py`). Gazebo uses texture alpha as a cutout (alpha test), not
  a blend, and `visual_config` changes colours at runtime but **not transparency**. So fades are
  swaps between nested dither levels: each level only adds speckles, so the change reads as foam
  building up or dissolving rather than popping.
  - Foam: per whale, a smoothed intensity (Surfacing.foam_target) shown as 7 levels x 3 "boil"
    phases cycled at 4 Hz. When the whale dives, the foam stays behind as a fluke print and
    dissolves over about 10 s.
  - Blows: a shared pool of 32 puff slots x 4 levels. Each breath launches 14 puffs that rise
    with drag (about 5-6.5 m), drift with `wind_speed`/`wind_dir_deg`, and grow sparser.
  - All 254 effect models are spawned once via `/world/<w>/create_multiple`, then posed or parked
    at z -100. Cost is small: whale_sim stays at about 0.8 core with 6 whales.
  - Particle emitters work: add the system at runtime via `/world/<w>/entity/system/add`. But they
    are drawn before the transparent sea surface and leave a box artifact.
- **Visual test bench:** `scripts/sea_bench.py OUT_PREFIX [extra.sdf]` runs a private headless gz
  server with the sea model, whales at fixed depths, a down camera and a sun-facing camera, and
  saves a frame from each (about 5 s per render). Use it to iterate on looks before a full sim.
