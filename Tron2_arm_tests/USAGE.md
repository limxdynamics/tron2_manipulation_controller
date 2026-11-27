# Tron2 Dual-Arm Protocol Test Guide

**English** | [中文](USAGE_CN.md)

This guide explains how to run `Tron2_arm_tests`. Offline pytest only checks parsing, validation, trajectory and report logic and does not connect to the WebSocket. The default and only supported target for the live scripts is the local simulation at `127.0.0.1:5000`; running them connects to the WebSocket and sends motion commands.

## 1. Setup

Install the Python dependencies:

```bash
cd Tron2_arm_tests
python3 -m pip install -r requirements.txt
```

For local simulation we recommend three terminals. The robot SN must be set before the controller starts:

```bash
cd Tron2_controller
source install/local_setup.bash
setRobotSN DACH_TRON2A_001
```

`setRobotSN` lives in `Tron2_controller/install/bin/` and can be called directly after sourcing. The SN for local simulation is `DACH_TRON2A_001`; the program writes it to the default SN configuration location of the controller runtime package. If the SN is not set or is empty, the controller may not start with the correct model. You do not need to set it again on the same machine unless the SN changes.

If you have just cloned this repository, or the top-level `robot_description` is empty, initialize the robot model submodule from the repository root first:

```bash
git submodule update --init --recursive
```

Then start the C++ simulator and the controller in this order:

```bash
cd Tron2_simulation_mujoco
./scripts/run_gui.sh
```

```bash
cd Tron2_controller
source install/local_setup.bash
install/run_manipulation_sim.sh
```

Offline pytest can be run from the repository root, for local checks and GitHub Actions:

```bash
cd ..
python3 -m pytest -q
```

Offline pytest does not start the simulator, connect to the controller or send motion commands. `run_all.sh` and the dedicated scripts that follow are all live simulation steps and need the simulator, controller and advanced developer mode set up as above.

Check that the WebSocket port is available:

```bash
python3 -c "import websocket; ws=websocket.create_connection('ws://127.0.0.1:5000', timeout=3); ws.close(); print('ok')"
```

## 2. Advanced developer mode

High-level dual-arm interfaces such as MoveJ, MoveH, MoveP, ServoJ and ServoP are only available in advanced developer mode. The test program does not switch modes for you; before a live run it performs a preflight:

- It checks the IMU, motor and run state in `notify_robot_info`, only if the client has already received that notification.
- It probes whether `request_get_joint_state` is available.
- If the server returns `fail_is_not_develop_mode`, the program aborts before sending any motion.
- It also aborts if the joint state has fewer than 16 dimensions, contains non-finite values or the velocity has not settled.
- The default stillness threshold is `stable_velocity_rad_s: 0.05`, to tolerate the slight velocity jitter of a still simulation; the report includes `max_abs_dq` and `joint_dq`.

If `notify_robot_info` has not been received, the current implementation does not fail the preflight because of it, and its absence does not prove the target is safe. Before every live run you must still confirm by hand that you are connected to the intended simulation, that the simulation is healthy, that the controller has taken over and that the workspace is safe.

The WebSocket control protocol follows the official `tron2_env` and uses plain `ws://` with no authentication or TLS. This open-source test suite only keeps local loopback simulation; the target address should be `127.0.0.1`, and no configuration for real robots or on-site networks is provided.

In local simulation, use `joystick_sim` at the repository root to switch modes. Without a remote controller, publish the recorded `/joystick` button combinations directly:

```bash
cd joystick_sim
./pub.sh switch
```

`switch` first publishes `idle` (`L1 + X`), waits about 2 seconds by default, then publishes `develop` (`R1 + Right`). You can also run `./pub.sh idle` and `./pub.sh develop` separately; the alias for `idle` is `l1x`, and the aliases for `develop` are `dev`, `r1right` and `r1-right`.

`pub.sh` accepts options such as `--topic`, `--rate`, `--hold`, `--release`, `--gap` and `--wait-sub`; see [`../joystick_sim/README.md`](../joystick_sim/README.md). If no subscriber is detected, the script prints a warning but still publishes and exits with 0. Check the `Tron2_controller` terminal for mode-switch messages such as `L1+X damping`, `manipulation_damping controller starting` or `R1+RIGHT`.

This workspace only provides simulated joystick commands (the `./pub.sh` above); the local simulation setup does not cover connecting a real remote controller. The switch goes like this:

1. Run `./pub.sh idle` (`L1 + X`) to switch to `idle` mode.
2. Check that the `Tron2_controller` terminal prints `manipulation_damping controller starting`.
3. Run `./pub.sh develop` (`R1 + D-pad Right`) to enter advanced developer mode.

Only then run the Move or Servo SDK live control. If you hit a non-developer mode, switch back to advanced developer mode and rerun the test.

## 3. Recommended order

For local testing the order must be: set the robot SN (`setRobotSN DACH_TRON2A_001`), start the MuJoCo simulator, start the dual-arm controller, confirm the WebSocket and advanced developer mode are working, and only then start the tests. The controller depends on `/motor/state` published by the simulator, so do not swap the simulator and controller startup order.

Run the short smoke test first:

```bash
./scripts/run_all.sh
```

`run_all.sh` still uses `config/test_cases.yaml` and only runs the short smoke cases.

The three dedicated scripts load long-running, simulation-only suites; we recommend running them one at a time:

```bash
./scripts/run_move.sh
./scripts/run_servo.sh
./scripts/run_vla_servoj.sh
```

All cases in these suites are marked `simulation_only`, and live runs only accept the local simulation target `127.0.0.1`. Remote or real-robot IPs are rejected before a connection is made; passing `--yes` does not bypass this. `--run-live` and `--long-run-sim` are still accepted but no longer change the behavior.

## 4. Suite size and scripts

`run_all.sh` runs the default smoke cases and is suited to a quick check of the WebSocket protocol path.

- `run_move.sh`: 2 groups each of MoveJ, MoveH and MoveP, 6 groups in total.
- `run_servo.sh`: 2 groups each of ServoJ and ServoP, 4 groups in total.
- `run_vla_servoj.sh`: 1 group, a VLA ServoJ replay with the original timing.

The dedicated suites have 11 groups in total. Move and Servo each have 2 time settings (1 s and 2 s). Each Servo type keeps 2 deterministic trajectory patterns. Move no longer uses named patterns; instead, each group lists several different waypoints directly in `config/move_cases.yaml`, and the time settings are still used for fast and slow command scheduling.

In MoveJ, MoveH and MoveP the time setting is written to the protocol `time` field, the planned arrival time. In ServoJ and ServoP it is written to `segment_duration`, the interpolation duration from the current state to the target and for the return. Each Move group loops through its configured waypoint sequence for at least 65 seconds of effective motion; once the 65 s threshold is reached the current segment finishes, so the actual `active_elapsed_sec` may be slightly over 65 seconds. Each Servo group interpolates to one target only and then returns safely, with no periodic back-and-forth.

Each Move group has at least 3 distinct waypoints, and every controlled axis in the group gets a target and changes between adjacent waypoints: the 14 arm joints for MoveJ, head pitch/yaw for MoveH, and the position and orientation of both arms for MoveP. The 2 Servo patterns cover raising both elbows with wrist-head coordination, and left-right translation.

The dedicated ServoJ/ServoP and VLA suites stream continuously at 300 Hz rather than sending single commands; the existing ServoJ/ServoP smoke cases in `run_all.sh` are explicitly set to 100 Hz. Receiving `notify_servoJ` or `notify_servop` aborts the current case immediately. VLA is not part of the default smoke run. It loads the safe trajectory from the bundled `examples/vla_height/states_controller_safe.txt`, keeps its 104.5667 s timeline and replays it once in full. At the start of each group it sends the current position for a 1.5 s warm-up, then interpolates from the current position to the first frame of the VLA trajectory; the warm-up and transition are not counted in the 104.5667 s trajectory timing.

## 5. Duration estimate

The minimum effective motion time for Move is `6 × 65 s = 390 s`; the VLA trajectory time is `1 × 104.5667 s = 104.5667 s`. Each dedicated Servo group performs one interpolation to the target and one return, so its actual duration depends on the 1–2 s time setting. Pure motion is therefore expected to take:

```text
390 s + 104.5667 s + Servo interpolation and return ≈ 9 min+
```

This does not include the preflight, the transition from the current position, the safe return after each group, the final settling wait, process startup or report writing. To make supervision, failure recovery and report archiving easier, we recommend running Move, Servo and VLA as three separate runs.

## 6. Common options

```bash
--robot-ip 127.0.0.1
--port 5000
--accid DACH_TRON2A_001
--output-dir results/sim-001
```

These set the connection target, the software serial number and the report directory. The default and only supported IP is the local simulation `127.0.0.1`; the default ACCID is `DACH_TRON2A_001`.

```bash
--yes
```

A no-op kept for compatibility with older commands. The current implementation does not support connecting to a remote IP or a real robot.

```bash
--run-live
--long-run-sim
```

No-ops kept for compatibility with older commands. The current implementation always connects and sends motion commands; the dedicated simulation suites run by default as long as the target is the loopback address.

## 7. VLA trajectory checks and limit clamping

When loading, VLA first checks the column format, monotonic timestamps, finite values, jumps between adjacent frames, source velocity and the physical hard limits in the XML, then checks the intersection of the XML and controller arm limits. `hard_limit_tolerance_rad` only tolerates XML recording errors of up to `0.001 rad` and cannot bypass the controller limits. The `examples/vla_height/states_controller_safe.txt` used by the VLA suite already stays within the limits, so it is set to `0`.

This trimmed version only keeps the safe trajectory file needed at runtime and no longer includes the original recordings, offline generation scripts or generated reports. Each group reads the current joint state before the trajectory, sends the current position as a warm-up, generates a speed-limited transition from the current position to the first frame, and returns safely after the trajectory ends; the warm-up and transition are not counted in the 104.5667 s trajectory timing.

## 8. Reading the reports

Each live run first writes this to the output directory:

- `preflight_summary.json`

Only after the preflight passes and the cases start does it write:

- `cases_summary.csv`
- `cases_summary.json`

Key fields:

- `ok`: whether the case passed.
- `result`: the failure type, such as `response_fail`, `timeout` or `notify_or_accuracy_fail`.
- `response_status`: `data.result` from the server ACK.
- `failure_stage`: where the failure happened, such as `waypoint_N`, `active_stream`, `source`, `safe_return` or `final_stability`.
- `pattern` / `time_index` / `repeat_index`: the Servo trajectory pattern, the time setting and the VLA repeat number. The long-running Move groups have no `pattern`; their waypoints come from `waypoints` in the config.
- `requested_arrival_sec`: the protocol `time` for Move.
- `requested_segment_sec` / `segment_duration_sec`: the duration of a single Servo segment.
- `requested_active_duration_sec` / `active_elapsed_sec`: the target and actual effective motion duration.
- `completed_cycles` / `completed_segments`: the number of complete trajectory loops and waypoint segments completed.
- `requested_send_rate_hz` / `actual_send_rate_hz`: the target and measured send rate.
- `planned_send_count` / `actual_send_count`: the planned and actual number of samples sent.
- `joint_max_abs_rad` / `joint_rms_rad`: joint error.
- `head_max_abs_rad` / `head_rms_rad`: head error.
- `pose_position_m` / `pose_orientation_rad`: end-effector pose error.
- `arrive_elapsed_sec`: time spent waiting for arrival.
- `max_abs_dq`: the largest joint velocity observed during the preflight.
- `clamped_value_count` / `clamped_frame_count` / `max_clamp_correction_rad` / `hard_limit_tolerance_rad`: statistics of runtime clamping to the XML hard limits, and the allowed tolerance; for the derived safe file they should all be zero.
- `messages`: a raw summary of protocol failures, asynchronous notifications or per-command status.

Note: `response_status=success` only means signaling has accepted and published the command, not that the robot has reached the target. The final verdict rests on arrival, stability, error and the asynchronous notifications.

## 9. Troubleshooting

Connection timeout: make sure the simulation controller or the robot's WebSocket service is running, and check `--robot-ip`. For simulation the default should be `127.0.0.1`.

The controller fails to start or the ACCID is wrong: make sure you have run `setRobotSN DACH_TRON2A_001`, and that the default `--accid DACH_TRON2A_001` matches the controller SN, or override it with `--accid`.

Not in advanced developer mode: the preflight may return `developer_mode_required`. Switch to advanced developer mode first, then run again.

Diagnostics failure: if the IMU or motor state is not `OK`, the program aborts. Fix the robot diagnostics first.

Unstable state: the run aborts if a joint velocity exceeds `stable_velocity_rad_s`. Wait until the robot is still, then retry.

Arrival timeout: the target may be unreachable, the controller may not have taken over, the threshold may be too strict or the motion time too short. Check the final state and errors in `cases_summary.json` first.

Servo notification failure: look at the raw `notify_servoJ` or `notify_servop` content in `messages`. Common causes are invalid commands, motor errors or jumps that are too large.

Send rate too low: reduce the system load, or cut down other high-frequency tasks. The target rate for the long-running Servo/VLA suites is 300 Hz; the existing Servo smoke cases in `run_all.sh` run at 100 Hz.

Live run rejected: make sure the target is the local simulation `127.0.0.1`. `--yes` does not lift the loopback restriction.

## 10. Interruption, failure and recovery

The default configuration is `safety.stop_on_failure: true`: after a group fails, the Runner skips the remaining groups. After the effective motion completes normally it tries a safe return and a final stability/error check. But if the active segment response fails, a Servo/VLA streaming notification fails, or `safe_return` itself fails, do not assume the test process has brought the robot back to home. Use `failure_stage`, `result`, `messages` and the final state to work out where it stopped.

This test suite does not implement a software emergency stop. Pressing `Ctrl+C` to interrupt the test process, closing the WebSocket, a preflight abort or a failed return is not an emergency stop. This open-source test suite does not provide a workflow for connecting to a real robot. After an anomaly we recommend:

1. Stop the current test process.
2. Check the simulator, the controller, the joint state and the surrounding space; if needed, restart the simulator and then the controller.
3. Confirm the WebSocket is back and enter advanced developer mode again.
4. Run the short `./scripts/run_all.sh` first.
5. Check `failure_stage` in the previous `cases_summary.json` and decide by hand whether to restart the corresponding suite.

## 11. Adding new cases

MoveJ/ServoJ joint targets should follow the 16-dimension protocol mapping of `robot_grasper.xml`: 7 for the left arm, 7 for the right arm, `head_pitch` and `head_yaw`. The gripper linkage joints are not part of the 16-dimension MoveJ/ServoJ protocol.

To add a long-running Move group, list several waypoints directly in the matching `groups` entry of `config/move_cases.yaml`; do not rely on named patterns. Each MoveJ waypoint should give all 14 arm joints, MoveH both pitch and yaw, and MoveP the position and orientation of both arms, and all these axes should change between adjacent waypoints. Prefer small increments around `home_position` or the default reference pose, and do not go right up to the physical hard limits.

To add a ServoJ trajectory, generate a continuous trajectory by interpolation, and keep the jump between adjacent commands well below `command_jump_threshold`.

To add a VLA file, keep the same column format as the current safe trajectory, apply the controller limits outside the project first, then put the directly replayable safe trajectory into the project and reference it in `config/vla_servoj_cases.yaml`. At runtime the program checks the column count, monotonic timestamps, finite values, the effective XML/controller joint limits and jumps between adjacent frames.
