# CLAUDE.md

Context for working on this repo inside the `~/px4_ws` ROS 2 workspace.

## Environment

- WSL2, Ubuntu 22.04 (`Ubuntu-22.04` distro), ROS 2 Humble (sourced in `~/.bashrc`).
- Gazebo Harmonic (gz sim 8) installed via PX4's `Tools/setup/ubuntu.sh --no-nuttx`.
- Claude has no passwordless sudo: hand any `sudo` commands to the user to run.

## Workspace layout

```
~/px4_ws/
├── PX4-Autopilot-AAM/   # lachie-aerialrobotics/PX4-Autopilot-AAM (fork of PX4/PX4-Autopilot)
└── src/
    └── px4-mpc/         # this repo: lachie-aerialrobotics/px4-mpc (fork of DISCOWER/px4-mpc)
```

PX4-Autopilot-AAM sits at the workspace root, not in `src/`: its root `package.xml`
would otherwise make colcon try to build the firmware.

## Branches

- PX4-Autopilot-AAM: `nmp_mpc`, branched from `sim-fixes-ign`. Do not use `main`:
  it predates the gz simulation folder and cannot run the x500.
- px4-mpc: `nmp_mpc`, branched from `master`.

## Simulation

Use the gz **x500** (`gz_x500`), not the Gazebo Classic iris.

```bash
cd ~/px4_ws/PX4-Autopilot-AAM
make px4_sitl gz_x500
```

To launch from a Claude session so the user sees the Gazebo GUI (WSLg) and gets the
`pxh>` console in their own window:

```bash
wt.exe -w new --title "PX4 SITL x500" wsl.exe -d Ubuntu-22.04 -- \
  bash -ic 'cd ~/px4_ws/PX4-Autopilot-AAM && make px4_sitl gz_x500; exec bash'
```

If the sim runs very slowly, first check whether the GPU is busy with other work
(this happened during the first test), before treating it as a setup problem.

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
