# Physical chassis command conversion

The navigation bridge consumes `/chassis/odom`: pose in `camera_init`, child
`base_link`, twist in `base_link`. `/cmd_vel_mpc` XY is in `camera_init`.
`odom_frame` and `chassis_frame` check these semantics. The fixed-world command
uses physical chassis yaw, irrespective of the large Yaw joint or raw LIO yaw.

The bridge rotates the child angular velocity into world axes and computes the
Euler heading derivative, including chassis tilt. Rotation prediction uses
`header.stamp` measurement age plus `rotate_latency` (default 0.02 s). Existing
command/odometry timeouts and behavior arbitration are unchanged. There is no
additional lidar lever-arm correction or addition of joint velocity to the
commanded angular velocity.

## Hardware-free capture

Build with `BUILD_TESTING=ON` and run in an isolated ROS domain:

```bash
ROS_DOMAIN_ID=229 ros2 launch ros2_libxr chassis_command_capture.launch.py
```

This executable injects the transport before constructing the bridge, so it
never opens USB or starts hardware threads. It subscribes to the real ROS
command/odometry interfaces and emits `/chassis/test/nav_packet`
(`std_msgs/msg/UInt8MultiArray`) every 10 ms. `data` is a complete 30-byte LibXR
packet, with the 13-byte `ChassisTarget` at offsets 16–28 (`<fffB`: vx, vy, wz,
speed-valid). This is the exact payload and packet codec used by the USB path.
The deterministic packet timestamp 123 is a capture fixture, not a hardware
measurement time. Use current odometry measurement stamps and publish commands
continuously to exercise the existing timeouts. The standard launch remains
the real USB bridge.

`tunnel_command_test` captures packets and checks stationary chassis with raw
LIO sweeps, chassis rotation, combined motion, fixed world +X direction,
nonzero measurement age and a tilted chassis whose angular rate lies on its
child Y axis. Existing tunnel/gyro/timeout tests run with the same new odometry
contract. The cross-package four-condition replay supplies the recovered
chassis state from synthetic LIO and joint feedback.
