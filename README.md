# robot-dashboard

Desktop dashboard for the six-axis arm, written in Rust with nusb and egui.

```bash
cargo run                        # pick the device in the window
cargo run -- --sim               # start with the built-in simulator
cargo run -- --port /dev/ttys001 # use a serial port, e.g. the one of Gui/fake_arm.py
cargo test --workspace
```

Space and Escape always send STOP ALL.

## Layout

| Folder | Content |
|---|---|
| `usb_lib` | USB connection, firmware protocol, simulator |
| `joint_lib` | Units, joint state and move logic, torque calculation, lift test |
| `dashboard` | Window, 3D view, URDF loader |
| `urdf/robot_arm` | URDF and meshes, exported from the Fusion assembly |

Settings are stored in `dashboard_settings.json`, lift test results in `lift_tests/`.

## USB on macOS

macOS binds its own serial driver to the ST-LINK and to FTDI adapters, and nusb
cannot detach it. The dashboard tries nusb first. If the interface is busy, it
uses the matching `/dev/cu.*` port. The log shows which way was taken.

## Joint torques

The torques are calculated, not measured: from the masses in the URDF, the
payload, and the angles, speeds and accelerations of all joints. Friction and
cables are not included. The angles only fit if 0° is the upright pose of the 3D
model, so set the zero position first. *Preview* shows the torque needed to hold
any pose.

The masses come from the CAD volumes, with printed parts counted as solid. Weigh
the links and correct `<mass>` in the URDF for better values. The limits are under
*Drive settings*. Exceeding one only gives a warning.

For inverse kinematics, `joint_lib::dynamics::Dynamics::check` tests a pose or a
motion against the limits and names the joint that is overloaded.

## Another robot model

Drop a `.urdf` file onto the window, or replace `urdf/robot_arm/robot_arm.urdf`.
The first six movable joints are J1 to J6. If a joint turns the wrong way in the
3D view, change its direction under *Drive settings*. This does not affect the
motor.
