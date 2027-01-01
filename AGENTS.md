# AGENTS.md

Repository guidance for autonomous coding agents. Scope: `ugv_ros/` (ROS 2 upper-computer workspace for a Jetson Orin Nano Super). Jetson bring-up notes (Chinese): `Note.md`. Cross-project UART/JSON protocol details: `../AGENTS.md`.

## Mandatory GitHub workflow for every agent

**Before every development task**, run `git fetch origin`, `git status -sb`, `git rev-list --left-right --count HEAD...origin/main` and `git submodule status --recursive` both locally and on `waveshare` (`/home/nvidia/UGV_Rover`). Check submodules for uncommitted changes and unpublished commits too. Review and commit pending local project changes separately, then push all outstanding local commits using the workflow below. Fast-forward any behind checkout and synchronize submodules. If Jetson has unique work, histories diverge or a file's ownership is unclear, preserve the work and resolve the discrepancy before proceeding. Start development only when both worktrees are clean, both `main` branches match GitHub and all submodules match their published pins.

After each task that changes repository files, including documentation, complete the workflow below. Work locally in JetRover on `main`. Deploy to `waveshare` only through GitHub using `git push` and `git pull --ff-only`.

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

- `ros2_ws/src/ugv_bringup` owns the C++ UART bridge, IMU, wheel odometry, teleoperation, speaker and fixed-camera URDF.
- `ugv_description` installs the Rover meshes referenced by the URDF.
- `ugv_oak` and `ugv_vins` configure the OAK-D Lite and stereo-inertial estimator. Use the system DepthAI ROS driver.
- `ugv_odom` launches wheel, RF2O and VINS odometry. `ugv_localization` evaluates fusion offline. `ugv_slam` wraps Cartographer.
- Keep generated `build/`, `install/` and `log/` directories out of version control.

## Navigation maps

With `/scan`, `/odom` and TF running, launch one localizer for Nav2.
Use `ros2 launch ugv_nav nav2_amcl.launch.py map_name:=home` for AMCL or
`ros2 launch ugv_nav nav2_cartographer.launch.py map_name:=home` for frozen Cartographer.
Keep each site's `map.yaml`, `map.pgm` and Cartographer `map.pbstream` together in
`ros2_ws/src/ugv_nav/map/<name>/`. Always resolve live maps from this directory.
Use the installed `ugv_nav` share only for standalone deployments without source.
Nav2 reads the YAML and its adjacent PGM. Cartographer uses the matching state.
Keep these private files and editor backups out of Git. Stage new exports separately,
verify them, and stop navigation before replacing a map. Editing pixels does not
update the pose graph. Keep `tools/PGM_EDITOR/` ignored and desktop-only.

## Build and test on the Jetson

Run from the repository root. The local development host lacks ROS 2 and colcon.

```bash
./ros2_ws/scripts/build_odom.sh
cd ros2_ws
source install/setup.bash
colcon test --packages-select ugv_bringup ugv_odom ugv_localization vins
colcon test-result --verbose
colcon test --packages-select ugv_bringup --ctest-args -R test_yaw_pi
```

Run ament lint checks through colcon. Follow existing formatting and resolve C++ compiler warnings.

## Conventions

- ROS 2 patterns: declare parameters in `__init__`, explicit QoS depth, `self.get_logger()` for logging, `rclpy.init()/shutdown()` in `main()`.
- Serial/JSON code (`serial_node.cpp` mirrors firmware `json_cmd.h`): catch parse errors, log the raw line, and resynchronize rather than crash — the protocol is documented at the top of `../base_driver/ROS_Driver/json_cmd.h`.
- When adding dependencies or files: update `package.xml` and the package’s `CMakeLists.txt` or `setup.py` (including `data_files` for launch/config globs and `console_scripts` for new nodes).
- Keep diffs minimal and mirror existing patterns; add tests under `test/` only for non-trivial behavior.
