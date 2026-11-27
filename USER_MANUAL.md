# DACH_SIM User Manual

**English** | [中文](USER_MANUAL_CN.md)

This manual is for users who want to run the `DACH_TRON2A` dual-arm simulation on their own machine and send Move/Servo commands through the SDK. The standard workflow is: set the robot SN model, start the C++ MuJoCo simulator, start the `Tron2_controller` controller, publish joystick mode-switch commands with `joystick_sim` (or use a real remote controller) to switch to `idle` and then to advanced developer mode, and finally run the SDK control or test scripts.

## 1. Before you start

Before the first run, make sure the host has the system runtime libraries that the prebuilt packages need (Ubuntu 20.04 is the reference):

```bash
sudo apt update
sudo apt install libglfw3 libglew2.1 libgl1 libwebsockets15
```

`libglfw3`, `libglew2.1` and `libgl1` are used by the MuJoCo simulator, and `libwebsockets15` by the controller's `signaling_node`. If any of them is missing, the program exits right at startup with `error while loading shared libraries`; see section 7. The full dependency list is in the "System dependencies" section of the root README.

Prepare four terminals, one each for:

1. The `Tron2_simulation_mujoco` C++ simulator.
2. The `Tron2_controller` controller.
3. The `joystick_sim` mode-switch script (publishes `/joystick` commands when you have no remote controller).
4. The `Tron2_arm_tests` SDK control scripts.

The startup order matters. The robot SN must be set before the controller starts. The controller depends on `/motor/state` published by the simulator, and SDK control depends on the controller having taken over and entered advanced developer mode.

Before starting the controller, run this in any terminal:

```bash
cd Tron2_controller
source install/local_setup.bash
setRobotSN DACH_TRON2A_001
```

`setRobotSN` lives in `Tron2_controller/install/bin/` and can be called directly after sourcing. The SN for local simulation is `DACH_TRON2A_001`; the program writes it to the default SN configuration location of the controller runtime package. If the SN is not set or is empty, the controller may not start with the correct model. You do not need to set it again on the same machine unless the SN changes.

Before running the SDK tests for the first time, install the Python dependencies:

```bash
cd Tron2_arm_tests
python3 -m pip install -r requirements.txt
```

If you have just cloned this repository, or the top-level `robot_description` is empty, initialize the robot model submodule first:

```bash
git submodule update --init --recursive
```

## 2. Start the MuJoCo simulator

In the first terminal:

```bash
cd Tron2_simulation_mujoco
./scripts/run_gui.sh
```

Without arguments, `run_gui.sh` loads this model by default:

```text
../robot_description/tron2a/DACH_TRON2A/xml/robot_grasper.xml
```

You can first check that the default model loads, without starting the simulation:

```bash
cd Tron2_simulation_mujoco
./scripts/run_headless.sh --check-model
```

If your environment has no display, use headless mode instead:

```bash
cd Tron2_simulation_mujoco
./scripts/run_headless.sh
```

To use another model, pass it to the C++ simulator with `--model`, or with `--config --robot`:

```bash
cd Tron2_simulation_mujoco
./scripts/run_headless.sh --model ../robot_description/tron2a/DACH_TRON2A/xml/robot_grasper.xml
./scripts/run_headless.sh --config config/models.yaml --robot DACH_TRON2B
```

The simulator package always uses the bundled MuJoCo 2.1 shared library. You do not need to install the Python `mujoco`, `numpy` or MROS Python packages.

## 3. Start the dual-arm controller

After running `setRobotSN DACH_TRON2A_001`, run this in the second terminal:

```bash
cd Tron2_controller
source install/local_setup.bash
install/run_manipulation_sim.sh
```

The equivalent lower-level launch command is:

```bash
cd Tron2_controller
source install/local_setup.bash
mroslaunch tron2_controllers/tron2a_manipulation_controllers_sim.launch
```

Note: after `source install/local_setup.bash`, `MROS_ETC_PATH` already points to `install/etc`, so the `mroslaunch` argument should be `tron2_controllers/...launch`, without the `install/etc/` prefix.

## 4. Switch controller modes

Without a real remote controller, publish the recorded `/joystick` button combinations in the third terminal:

```bash
cd joystick_sim
./pub.sh switch
```

`switch` first publishes `idle` (`L1 + X`, enters damping / idle), waits about 2 seconds by default, then publishes `develop` (`R1 + Right`, cycles the working mode to developer). You can also run the two steps separately:

```bash
./pub.sh idle      # same as L1 + X
./pub.sh develop   # same as R1 + D-pad Right
```

The alias for `idle` is `l1x`; the aliases for `develop` are `dev`, `r1right` and `r1-right`. Each step presses and then releases the buttons, so the controller can detect the edge.

Common options:

```text
--topic /joystick     topic name
--rate 20             publish rate in Hz
--hold 0.5            seconds to hold the buttons
--release 0.2         seconds to release the buttons
--gap 2.0             interval between the two steps of switch
--wait-sub 3.0        seconds to wait for a subscriber; publishes anyway on timeout
```

If no subscriber is detected, the script prints a warning but still publishes and exits with 0. After publishing, check the controller log in the second terminal; on success you should see mode-switch messages such as `L1+X damping`, `manipulation_damping controller starting` or `R1+RIGHT`.

This workspace only provides simulated joystick commands (the `./pub.sh` above); the local simulation setup does not cover connecting a real remote controller. The switch goes like this:

1. Run `./pub.sh idle` (`L1 + X`) to switch the controller to `idle` mode.
2. Check that the controller log shows `manipulation_damping controller starting`.
3. Run `./pub.sh develop` (`R1 + D-pad Right`) to enter advanced developer mode.

The controller's Move and Servo SDK services are only available after these steps. If the SDK later reports `developer_mode_required` or `fail_is_not_develop_mode`, you are usually not in advanced developer mode yet; go back to this step and switch again.

## 5. Run SDK control

In the fourth terminal, go to the SDK test directory:

```bash
cd Tron2_arm_tests
```

Once the simulator, the controller and advanced developer mode are all working, run the short live smoke test:

```bash
./scripts/run_all.sh
```

The fuller Move, Servo and VLA control cases can be run separately:

```bash
./scripts/run_move.sh
./scripts/run_servo.sh
./scripts/run_vla_servoj.sh
```

The dedicated live cases are long-running simulation cases and may only connect to the local simulation target `127.0.0.1`; `--yes` does not bypass this restriction. Running these live scripts connects to the controller and sends motion commands.

## 6. Signs of success

After starting everything in order, you should see the following:

1. The `Tron2_simulation_mujoco` C++ simulator is running and continuously publishing `/motor/state`.
2. `Tron2_controller` has started, and its WebSocket service is reachable at `127.0.0.1:5000`.
3. After publishing or pressing `L1 + X`, the controller terminal shows `manipulation_damping controller starting`.
4. After publishing or pressing `R1 + D-pad Right`, the SDK live preflight no longer returns `developer_mode_required` or `fail_is_not_develop_mode`.
5. The `Tron2_arm_tests` live commands generate `preflight_summary.json`; once the cases run, they also generate `cases_summary.csv` and `cases_summary.json`.

To quickly check the WebSocket port:

```bash
cd Tron2_arm_tests
python3 -c "import websocket; ws=websocket.create_connection('ws://127.0.0.1:5000', timeout=3); ws.close(); print('ok')"
```

## 7. Troubleshooting

`error while loading shared libraries` right at startup: the host is missing a system runtime library. If `tron2_mujoco_sim` reports `libglfw.so.3` or `libGLEW.so.2.1`, run `sudo apt install libglfw3 libglew2.1`; if `signaling_node` reports `libwebsockets.so.15`, run `sudo apt install libwebsockets15`. The dynamic linker only reports the first missing library, so after you install one it may report the next. Headless mode (`run_headless.sh`) also needs glfw / GLEW.

The controller fails to start or uses the wrong model: make sure you have run `setRobotSN DACH_TRON2A_001` and that the controller reads `DACH_TRON2A_001` as its SN.

Connection timeout: make sure `Tron2_controller` is running and that the WebSocket target is `127.0.0.1:5000`.

Not in advanced developer mode: first run `./pub.sh idle` (alias `l1x`) or press `L1 + X` to enter `idle`. After you see `manipulation_damping controller starting`, run `./pub.sh develop` (aliases `dev`, `r1right`, `r1-right`) or press `R1 + D-pad Right`. Without a remote controller you can also run `./pub.sh switch` once; by default it waits about 2 seconds between the two steps.

SDK live is rejected: if it reports `developer_mode_required` or `fail_is_not_develop_mode`, redo the joystick mode switch and run again.

A dedicated live case is rejected: make sure the target is the local loopback address.

Unstable state: wait for the simulator and controller to settle, then retry. The live preflight checks the joint state dimensions, finite values and velocity stability.

## 8. Safety notes

The WebSocket control protocol follows the official `tron2_env` and uses plain `ws://` with no authentication or TLS. This open-source workspace only keeps local loopback simulation; the target address should be `127.0.0.1`, and no configuration for real robots or on-site networks is provided.

`Tron2_simulation_mujoco` is only for local MuJoCo simulation; the robot XML and meshes come from the top-level `robot_description`.

Live SDK commands send motion commands. Even in simulation, have someone watch the controller and SDK terminals. This open-source workspace does not provide a workflow for connecting to a real robot.

This project does not implement a software emergency stop. Stopping the SDK process, closing the WebSocket or failing a test is not an emergency stop; if the robot moves unexpectedly, use the physical emergency stop or the robot's own safety mechanisms immediately.

If you see unexpected motion, controller errors or SDK failures during a run, stop the SDK process first, then check the simulator, the controller and the robot state. If needed, restart the simulator and the controller, enter advanced developer mode again, and resume from the short live smoke test.
