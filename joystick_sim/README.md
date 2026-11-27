# joystick_sim

**English** | [中文](README_CN.md)

Publishes two joystick button combinations to `/joystick`, so you can switch controller modes without a physical remote controller.

| Command | Combination | Buttons | Effect |
| --- | --- | --- | --- |
| `idle` | L1+X | `buttons[2]=1`, `buttons[4]=1` | Enters damping / idle |
| `develop` | R1+Right | `buttons[7]=1`, `buttons[15]=1` | Cycles the working mode (developer) |
| `switch` | idle, then develop | Same as above | 2 s between the two steps by default |

Aliases: `l1x` → idle; `dev` / `r1right` / `r1-right` → develop.

Each step presses and then releases the buttons, so `EventTriggler` can detect the edge.

## Usage

When the controller is running and reachable on the local MROS localhost bus:

```bash
./pub.sh idle
./pub.sh develop
./pub.sh switch
```

Common options:

```text
--topic /joystick     topic name
--rate 20             publish rate in Hz
--hold 0.5            seconds to hold the buttons
--release 0.2         seconds to release the buttons
--gap 2.0             interval between the two steps of switch
--wait-sub 3.0        seconds to wait for a subscriber; publishes anyway on timeout
```

Examples:

```bash
./pub.sh idle --hold 0.8 --wait-sub 1
./pub.sh develop --topic /joystick --rate 20
```

If no subscriber is detected, the script prints a warning but still publishes and exits with 0. On success, the controller log should show `L1+X damping` or `R1+RIGHT`.

## Runtime requirements

- `joystick_sim` and `lib/libmroslib.so` in the package directory
- `pub.sh` sets `LD_LIBRARY_PATH`, `MROS_LOCALHOST_ONLY=1`, `MROS_SIM_TIME=0` and `IS_SIM=1`
- It must be on the same MROS bus as the controller (127.0.0.1 by default)
