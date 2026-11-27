# Tron2_arm_tests

**English** | [中文](README_CN.md)

`Tron2_arm_tests` is the test suite for the DACH_TRON2A dual-arm WebSocket JSON protocol. It covers MoveJ, MoveH, MoveP, ServoJ and ServoP, plus a separate VLA ServoJ replay.

See [`USAGE.md`](USAGE.md) for the full guide.

## Quick start

Install the dependencies:

```bash
cd Tron2_arm_tests
python3 -m pip install -r requirements.txt
```

Run the offline pytest tests (no WebSocket connection, no motion commands):

```bash
cd ..
python3 -m pytest -q
```

After starting the simulator and the controller and entering advanced developer mode, run the short live smoke test first. Without a remote controller, run `./pub.sh switch` in `joystick_sim` at the repository root; it publishes `idle` (`L1 + X`) and then `develop` (`R1 + Right`), 2 seconds apart by default. For more aliases and options, see [`../joystick_sim/README.md`](../joystick_sim/README.md).

```bash
./scripts/run_all.sh
```

The script connects to the WebSocket directly and sends motion commands. The three dedicated scripts are long-running, simulation-only suites:

```bash
./scripts/run_move.sh
./scripts/run_servo.sh
./scripts/run_vla_servoj.sh
```

Live runs only accept the local simulation target `127.0.0.1`. Remote or real-robot IPs are rejected before connecting; `--yes` is kept only for compatibility and cannot authorize remote connections. `--run-live` and `--long-run-sim` are still accepted but no longer change the behavior.

## Size and duration of the dedicated suites

- Move: 2 groups each of MoveJ, MoveH and MoveP, 6 groups in total.
- Servo: 2 groups each of ServoJ and ServoP, 4 groups in total.
- VLA ServoJ: 1 group.
- 11 groups in total.

Move and Servo each use 2 time settings (1 s and 2 s). Servo keeps 2 deterministic safe trajectory patterns. Move configures several different waypoints per group directly in `config/move_cases.yaml`; every controlled axis in the group moves, and the sequence loops for at least 65 seconds. Once that threshold is reached, the current segment finishes before exiting. For Move the time value is the protocol `time`; for Servo it is the single-target interpolation duration `segment_duration`. Each Servo group interpolates to one target only and then returns safely, with no periodic back-and-forth.

VLA uses the bundled `examples/vla_height/states_controller_safe.txt` and replays it once in full, keeping the timestamps and the original 104.5667 s timing of the safe trajectory file. At the start of the group it reads the current joint state, interpolates from the current position to the first frame of the VLA trajectory, then replays with the source timing.

Based on the minimum effective motion time, pure motion takes about:

```text
6 × 65 s + 1 × 104.5667 s + Servo interpolation and return ≈ 9 min+
```

With preflight, returning after each group, settling waits and process overhead added, we still recommend running the full live suite as three separate manual runs (Move, Servo, VLA) and saving each report.

## Safety behavior

- Running a live script connects to the robot and sends motion commands; offline pytest does not connect to the WebSocket.
- The default IP is the local simulation `127.0.0.1`.
- The WebSocket control protocol follows the official `tron2_env` and uses plain `ws://` with no authentication or TLS. This test suite only keeps local loopback simulation, and the target address should be `127.0.0.1`.
- The long-running dedicated cases are all marked `simulation_only` and only accept the local simulation target.
- Before a live run, a preflight probes the advanced developer service and checks the joint state dimensions, finite values and velocity stability. The IMU, motor and run state in `notify_robot_info` are checked only if that notification has been received; a missing notification does not prove the target is safe. Before going live you must still confirm by hand that you are connected to the intended simulation, that the simulation is healthy and that the workspace is safe.
- If `fail_is_not_develop_mode` is returned, the program aborts before sending any motion.
- The Servo/VLA dedicated suites send at 300 Hz; each dedicated Servo group only does a single-target interpolation and return. The existing Servo smoke cases in `run_all.sh` send at 100 Hz. Receiving `notify_servoJ` or `notify_servop` aborts the current case immediately.
- `stop_on_failure: true` is the default: after the first failing case, the remaining groups are skipped. A normal finish performs a safe return. If the active segment, streaming or return stage fails, handle it according to `failure_stage`; do not assume automatic recovery succeeded.
- This test suite does not implement a software emergency stop. Stopping the test process, closing the WebSocket, a preflight abort or a failed return is not an emergency stop. This open-source test suite does not provide a workflow for connecting to a real robot.

For local testing, set the robot SN first (in `Tron2_controller`, run `source install/local_setup.bash` and then `setRobotSN DACH_TRON2A_001`), then start the MuJoCo simulator, then the dual-arm controller. Once the WebSocket and advanced developer mode are working, run the tests. After an interruption or failure, stop the tests, confirm the simulation/robot state and that the workspace is safe, enter advanced developer mode again, recover with the short smoke test, and then continue with the unfinished suites.

## Reports

A live run first writes:

- `preflight_summary.json`

Only after the preflight passes and the cases actually run does it also generate:

- `cases_summary.csv`
- `cases_summary.json`

Fields to look at:

- Per case: `pattern` (Servo/VLA), `time_index`, `repeat_index`, `requested_arrival_sec`, `requested_segment_sec`, `requested_active_duration_sec`. Move waypoints come from `waypoints` in the config.
- Per loop: `active_elapsed_sec`, `completed_cycles`, `completed_segments`.
- Streaming: `requested_send_rate_hz`, `planned_send_count`, `actual_send_count`, `actual_send_rate_hz`.
- ACK and errors: `response_status`, `result`, `messages`, `failure_stage`.
- VLA runtime hard-limit clamping: `clamped_value_count`, `clamped_frame_count`, `max_clamp_correction_rad`, `hard_limit_tolerance_rad`.

This trimmed version only keeps the safe trajectory needed at runtime, `examples/vla_height/states_controller_safe.txt`; the original recordings, offline generation scripts and generated reports are no longer shipped with the project. The VLA suite sets `hard_limit_tolerance_rad: 0`, and loading still checks the column format, monotonic timestamps, finite values, jumps between adjacent frames and joint limits; normally no runtime clamping should be reported. At the start of replay, it first sends the current position as a warm-up, then transitions smoothly to the first frame of the trajectory.

`response_status=success` only means signaling has accepted the command, not that the robot has reached the target. The final verdict rests on arrival, stability, error and the asynchronous notifications.
