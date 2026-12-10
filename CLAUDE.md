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
├── PX4-Autopilot-AAM/   # lachie-aerialrobotics/PX4-Autopilot-AAM (fork of PX4/PX4-Autopilot)
└── src/
    └── px4-mpc/         # this repo: lachie-aerialrobotics/px4-mpc (fork of DISCOWER/px4-mpc)
                         # scripts/launch_sim.sh <- symlinked as ~/px4_ws/launch_sim.sh
```

PX4-Autopilot-AAM sits at the workspace root, not in `src/`: its root `package.xml`
would otherwise make colcon try to build the firmware.

## Branches

- PX4-Autopilot-AAM: `nmp_mpc`, branched from `sim-fixes-ign`. Do not use `main`:
  it predates the gz simulation folder and cannot run the x500.
- px4-mpc: `nmp_mpc`, branched from `master`.

## Simulation

Use the gz **x500** (`gz_x500`), not the Gazebo Classic iris.

Launch with `~/px4_ws/launch_sim.sh`, a symlink to this repo's `scripts/launch_sim.sh`
(the script itself is version-controlled here). If the symlink is missing, recreate it:
`ln -s src/px4-mpc/scripts/launch_sim.sh ~/px4_ws/launch_sim.sh` (run from `~/px4_ws`). It:
- opens QGroundControl on Windows (`C:\Program Files\QGroundControl`) if it isn't running;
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

## Not yet set up (as of 2026-12-10)

`px4_mpc` will not build or run until these are in place:

- **px4_msgs**: generate from `PX4-Autopilot-AAM/msg` (the AAM fork may have custom
  uORB messages), rather than cloning stock PX4/px4_msgs.
- **px4_offboard**: listed as a dependency in `px4_mpc/package.xml`.
- **acados** + `acados_template` Python package: https://docs.acados.org/installation/
- **Micro XRCE-DDS Agent**: bridges PX4 SITL and ROS 2 topics.
- `sudo rosdep init && rosdep update`: confirm with the user whether this was run.

Build (once dependencies exist):

```bash
cd ~/px4_ws && colcon build --symlink-install && source install/setup.bash
```
