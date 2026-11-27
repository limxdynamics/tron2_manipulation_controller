# Tron2_simulation_mujoco

**English** | [中文](README_CN.md)

This is the C++ MuJoCo-MROS motor-level simulation package for DACH_SIM. It loads the MuJoCo XML model from the top-level
`robot_description`, subscribes to `/motor/cmd` and publishes
`/motor/state`, so you can test the dual-arm control chain together with `Tron2_controller` on your own machine.

This directory does not contain the high-level controller and does not provide the MoveJ, MoveP, ServoJ or ServoP SDK
interfaces; `Tron2_controller` provides those over WebSocket.

## Directory layout

```text
Tron2_simulation_mujoco/
├── README.md
├── README_CN.md
├── tron2_mujoco_sim
├── config/
│   └── models.yaml
├── lib/
│   ├── libmroslib.so
│   └── libmujoco210.so
└── scripts/
    ├── run_gui.sh
    └── run_headless.sh
```

The robot models live in the top-level `robot_description/`. If the model directory is empty after your first clone,
initialize the submodule from the repository root:

```bash
git submodule update --init --recursive
```

## Model check

```bash
cd Tron2_simulation_mujoco
./scripts/run_headless.sh --check-model
```

The startup scripts set the shared-library path and the MROS simulation environment variables that the C++ program needs. With
`--check-model`, the script only loads the default DACH_TRON2A model and checks the 16-axis mapping, without starting a continuous
simulation.

This package always uses MuJoCo 2.1; the shared library ships in this directory as `lib/libmujoco210.so`, so you do not need to
install the Python `mujoco`, `numpy` or MROS Python packages.

## System dependencies

This directory already ships `lib/libmujoco210.so` and `lib/libmroslib.so`, but the C++ simulator still needs the OpenGL/GLFW/GLEW runtime libraries from the system. On Ubuntu 20.04 / Debian-based distributions:

```bash
sudo apt update
sudo apt install libglfw3 libglew2.1 libgl1
```

`tron2_mujoco_sim` links directly against `libglfw.so.3`, `libGLEW.so.2.1` and `libGL.so.1`. `run_headless.sh` loads the same binary, so headless mode needs these libraries too. Full local testing also needs `libwebsockets.so.15` on the controller package side (which itself depends on the OpenSSL 1.1 runtime); see the system dependencies in the root README.

## Start the simulation with a window

```bash
cd Tron2_simulation_mujoco
./scripts/run_gui.sh
```

## Start the simulation without a window

```bash
cd Tron2_simulation_mujoco
./scripts/run_headless.sh
```

Without arguments, the script uses this model by default:

```text
../robot_description/tron2a/DACH_TRON2A/xml/robot_grasper.xml
```

The script resolves that path to an absolute path before passing it to the C++ simulator.

## Choose a model or options

You can name the XML explicitly with `--model`, or select it from the model config with `--config` and `--robot`:

```bash
./scripts/run_gui.sh --model ../robot_description/tron2a/DACH_TRON2A/xml/robot_grasper.xml
./scripts/run_headless.sh --config config/models.yaml --robot DACH_TRON2B
```

Common options:

```text
--model PATH              MuJoCo XML path, highest priority
--config PATH             model config file
--robot NAME              robot to select from the config file
--rate HZ                 simulation state publish rate, default 300
--render-rate HZ          GUI render rate, default 30
--cmd-timeout SEC         command timeout; <=0 keeps the last command, default 0
--realtime-factor VALUE   real-time factor, default 1.0
--motor-cmd-topic TOPIC   default /motor/cmd
--motor-state-topic TOPIC default /motor/state
--check-model             only load the model and check the 16-axis mapping
```

`run_gui.sh` and `run_headless.sh` automatically run `--check-model` once before the real start.
If the command itself includes `--check-model`, the script only runs the check and exits.

## MROS topics

The simulation bridge creates the MROS node `tron2_mujoco_sim`.

It subscribes to:

```text
/motor/cmd
```

It publishes:

```text
/motor/state
```

The message type of `/motor/cmd` is `controller_msgs/JointCmd`, and that of `/motor/state` is
`controller_msgs/JointState`. The wire order is fixed:

```text
7 left-arm axes + 7 right-arm axes + 2 head axes (pitch/yaw)
```

## Testing with the controller

Start `Tron2_controller` after the simulator. Switch the controller mode with `joystick_sim`:

```bash
cd ../joystick_sim
./pub.sh switch
```

See `USER_MANUAL.md` in the repository root for the full workflow.

## Safety

This project is only for local MuJoCo simulation. Live SDK commands send motion commands; even in simulation, have someone
watch the controller and SDK terminals.
