# AGENTS.md

Repository guidance for autonomous coding agents. Scope: `ugv_ros/` (ROS 2 upper-computer workspace for a Jetson Orin Nano Super). Jetson bring-up notes (Chinese): `Note.md`. Cross-project UART/JSON protocol details: `../AGENTS.md`.

## Mandatory GitHub workflow for every agent

Complete this workflow after each development task that changes repository files, including documentation. Work locally in JetRover on `main`. Deploy to `waveshare` only through GitHub using `git push` and `git pull --ff-only`.

**Never use scp, rsync, SFTP, SSH file writes, copied patches, archives or equivalent transfers to synchronize code.** This includes scripts, launch files, configuration, documentation and submodule sources. SSH and ssh_mcp may run Git, build, test and inspection commands on the robot. Only data that cannot be uploaded to GitHub, such as private calibration measurements, restricted model weights or raw recordings, may be transferred separately by scp or rsync. Keep those files outside version control, preferably under `data/`. Never bundle code with them.

1. Check `git status -sb` and `git submodule status --recursive` locally and on waveshare. Preserve unrelated edits. Review diffs, run relevant local checks and stage only task files. Check `git diff --cached --check` before committing.
2. Commit changed submodules first. For `VINS-Fusion-ROS2`, `ldlidar_stl_ros2` and `rf2o_laser_odometry`, run `git push origin HEAD:refs/heads/jetrover` inside each changed fork. Verify its remote branch contains the commit before staging its path in JetRover. Keep `depthai-ros` pinned to a published revision. Never publish a pointer to a local-only commit.
3. Commit the parent changes and updated submodule pointers. Run `git push origin main` and verify `git ls-remote origin refs/heads/main` matches the local `git rev-parse HEAD`.
4. On waveshare, verify the checkout is on `main` and run these commands in order. Stop on any failure.

```bash
cd /home/nvidia/UGV_Rover
git pull --ff-only origin main
git submodule sync --recursive
git submodule update --init --recursive
git rev-parse HEAD
git submodule status --recursive
git status -sb
```

5. Compare both checkouts with the published parent SHA and every pinned submodule SHA. Investigate unexpected changes or submodule prefixes `-`, `+` or `U`. For odometry code, run `./ros2_ws/scripts/build_odom.sh` on waveshare and test affected packages. For documentation-only changes, verify the deployed files. Report commits, sync status and test results.

If authentication, network access, conflicts or local edits block synchronization, preserve the work and report the blocker. Never force-push, discard edits or bypass Git with file copies. Publish fixes through the same workflow.

## Layout

- ROS 2 workspace under `ros2_ws/`. Python packages in `src/*_py` (ament_python), C++ in `src/*_cpp` (ament_cmake).
- Packages:
  - `ugv_bringup_py` — main package: serial UART bridge, IMU/odometry/voltage publishers, servo calibration, teleop. Nodes (console_scripts): `serial_node`, `joyparser_node`, `sensordebug_node`, `camera_node`. Launch: `joy_teleop.launch.py`; config: `covariances.json`.
  - `ugv_localization_py` — `encoder_node` (encoder/odometry).
  - `ugv_slam` — Cartographer wrapper only: `ugv_cartographer.launch.py` + `config/cartographer.lua`; no nodes.
  - `ugv_description` — URDF assets.
  - `ugv_bringup_cpp` — C++ port of bringup (recent; see git log).
  - `ugv_odom` launches the three odometry sources. The odometry build compiles the pinned LD06, RF2O and VINS sources and uses the system DepthAI ROS driver. The DepthAI source submodule remains pinned for reference.
- Generated dirs (never edit): `ros2_ws/build/`, `install/`, `log/`.

## Build / test (on the Jetson — this host has no ROS 2 or colcon)

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install                                   # whole workspace
colcon build --symlink-install --packages-select ugv_bringup_py  # one package
colcon test --packages-select ugv_bringup_py                     # tests for one package
colcon test --packages-select ugv_bringup_py --ctest-args -R test_flake8   # single test
colcon test-result --verbose                                     # results summary
source install/setup.bash                                        # overlay after build
```

- There is no separate lint/format tool invocation: Python lint (flake8, pep257, copyright) runs as ament tests via `colcon test`; C++ lint via `ament_lint_auto` and warnings `-Wall -Wextra -Wpedantic` in `ugv_bringup_cpp`.
- No `.clang-format` or Python formatter config exists; follow existing style in the file you're editing.

## Conventions

- ROS 2 patterns: declare parameters in `__init__`, explicit QoS depth, `self.get_logger()` for logging, `rclpy.init()/shutdown()` in `main()`.
- Serial/JSON code (`serial_node.py` mirrors firmware `json_cmd.h`): catch parse errors, log the raw line, and resynchronize rather than crash — the protocol is documented at the top of `../base_driver/ROS_Driver/json_cmd.h`.
- When adding dependencies or files: update `package.xml` and `setup.py` (including `data_files` for launch/config globs and `console_scripts` for new nodes).
- Keep diffs minimal and mirror existing patterns; add tests under `test/` only for non-trivial behavior.
