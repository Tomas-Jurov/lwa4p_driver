# lwa4p_canopen_driver

C++ `ros2_control` driver for the SCHUNK LWA 4P on ROS 2 Humble. It follows the
approach of [fzi-forschungszentrum-informatik/schunk_canopen_driver](https://github.com/fzi-forschungszentrum-informatik/schunk_canopen_driver)
(ROS 1, LGPL-3.0): CANopen **Interpolated Position mode with PDOs and SYNC**.
It uses SocketCAN and has no dependency on the FZI/ICL libraries.

Every 8 ms it sends one RPDO per joint (controlword, setpoint), then a SYNC, so
all joints act on the same instant. The TPDOs (status, motor current, position)
are read in the next cycle.

## Run

```bash
ros2 launch lwa4p_canopen_driver moveit.launch.xml                # driver + gripper + FTM + MoveIt + RViz
ros2 service call /lwa4p_driver/enable std_srvs/srv/Trigger       # brakes open; commutation search after a power loss
```

Only the arm driver changes: same `/arm_controller/follow_joint_trajectory`
action, `/joint_states` and `/lwa4p_driver/{enable,disable,reset}` services as
the Python driver. Never run both on `can0`.

```bash
ros2 launch lwa4p_canopen_driver bringup.launch.xml can_interface:=sim gripper:=false ftm:=false
```
runs simulated drives, with nothing connected. `LWA4P_SIM_FAULT=7:3` makes node 7
report undervoltage 3 s after it was enabled.

## Diagnostics

- `/joint_states` `effort` is the raw motor current (`0x6077`).
- On a fault, the log lists the emergency messages in order, with the time
  between them, so it shows which joint tripped **first**.
- `~/.ros/lwa4p_canopen_fault_*.csv`: last 10 s of setpoint, position, current
  and status of every joint, at 125 Hz. `~/dump` writes the same on request.

## Settings

`urdf/lwa4p_canopen.urdf.xacro`: `max_velocity_deg_s` (setpoint speed clamp),
`tracking_limit_deg` (trips above this), `limit_margin_deg`, `enable_settle_s`,
`interpolation_period_ms` (must match `update_rate` in `config/controllers.yaml`).

Not supported yet: the Python driver's velocity streaming (`~/stream_*`), which
the admittance hand-guiding uses.

Timing improves further with real-time priority: add `@realtime - rtprio 99` to
`/etc/security/limits.conf`, add yourself to group `realtime`, log in again.

License: LGPL-3.0 (derived from the FZI driver), see `LICENSE`.
