# Controller runtime package

**English** | [中文](README_INSTALL_NEW_CN.md)

This runtime package is prebuilt. Before starting it, make sure the host has the system runtime libraries installed (`signaling_node` needs `libwebsockets.so.15`). The install commands and platform requirements are in the "System dependencies" section of the root [README](../../README.md).

The robot SN model must be set before the controller starts. In the `Tron2_controller` directory, run:

```bash
source install/local_setup.bash
setRobotSN DACH_TRON2A_001
```

`setRobotSN` lives in `install/bin/` and can be called directly after sourcing. The SN for local simulation is `DACH_TRON2A_001`; the program writes it to the default SN configuration location of the controller runtime package. If the SN is not set or is empty, the controller may not start with the correct model. You do not need to set it again on the same machine unless the SN changes.

Then start the controller:

```bash
source install/local_setup.bash
mroslaunch tron2_controllers/tron2a_manipulation_controllers_sim.launch
```

A simpler way to start it:

```bash
install/run_manipulation_sim.sh
```

The controller runtime package may ship third-party shared libraries. Copyright attributions and the MROS/Fast DDS modification notice are in the root
[`NOTICE`](../../NOTICE), and the full license texts are in
[`THIRD_PARTY_NOTICES.md`](../../THIRD_PARTY_NOTICES.md).

Note: `mroslaunch` resolves relative paths against `MROS_ETC_PATH`. After sourcing
`install/local_setup.bash`, `MROS_ETC_PATH` already points to `install/etc`,
so the launch argument should be `tron2_controllers/...launch`, without the
`install/etc/` prefix.
