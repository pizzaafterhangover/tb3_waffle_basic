# bringup

Our package for starting a TurtleBot3 and driving it from the keyboard on
**ROS 2 Lyrical Luth**.

## Where this package stands

Our own nodes drive the robot: `teleop` turns keys into `/cmd_vel`, and
`drive` talks to the OpenCR board over serial to move the wheels. The LiDAR
(COIN D4, also sold as LDS-03) runs through ROBOTIS' `coin_d4_driver`, kept
next to this package in `src/`.

```
bringup/
├── package.xml        manifest
├── CMakeLists.txt     builds drive and teleop, installs launch/ config/ urdf/
├── include/drive.hpp  drive node header
├── node/drive.cpp     /cmd_vel -> wheel speeds -> OpenCR over serial
├── node/teleop.cpp    keyboard -> /cmd_vel
├── launch/            launch files
├── config/            parameter files
└── urdf/              Waffle Pi model (URDF/ and mesh/), from ROBOTIS, Apache-2.0
```

## Quick start

Two machines: the **robot** (its onboard computer) and your **laptop**.

### 1. Same settings on both machines

They only talk to each other if these match. Put them in `~/.bashrc`:

```bash
source /opt/ros/lyrical/setup.bash
source ~/workspaces/ros_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID=30          # pick one number and use it everywhere
```

### 2. Build the workspace

```bash
cd ~/workspaces/ros_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

`rosdep` installs what our package needs, including `dynamixel_sdk` for the
OpenCR serial link. It asks for your sudo password.

### 3. Start the robot

On the robot:

```bash
ros2 launch bringup bringup.launch.py
```

Leave it running. You should see `connected to OpenCR on /dev/ttyACM0`.
If it can't open the port, the USB cable is loose, `robot.launch.py` is
already holding it, or your user isn't in the `dialout` group
(`sudo usermod -aG dialout $USER`, then log out and back in).

### 4. Drive it

On the laptop:

```bash
ros2 run bringup teleop
```

Keep that terminal focused: it only reads keys while it has focus.

| Key | Does |
|-----|------|
| `w` / `s` | more forward / more backward speed |
| `a` / `d` | turn more left / more right |
| space | stop |
| `q` or `Ctrl+C` | stop and quit |

Each press changes speed by a tenth of the max, so tap, don't hold. The max is
the Waffle Pi limit, 0.26 m/s and 1.82 rad/s. Lower it while testing:

```bash
ros2 run bringup teleop --ros-args -p max_linear:=0.1 -p max_angular:=0.8
```

It publishes `TwistStamped`, the type our `drive` node listens for.

## Is it working?

From the laptop:

```bash
ros2 topic list            # should include /cmd_vel and /wheel_cmd
ros2 topic echo /wheel_cmd # wheel speeds change as you press keys
```

**The laptop sees no robot topics:** check `ROS_DOMAIN_ID` on both machines,
then check they're on the same Wi-Fi.

**The topics are there but the robot won't move:** look at the launch
terminal on the robot. `OpenCR write ... failed` means the serial link
dropped; check the cable and that the OpenCR is powered.

## Without the real robot

Gazebo works for trying out teleop. Install or clone
`turtlebot3_simulations`, rebuild, then:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

Then run `ros2 run bringup teleop` in a second terminal.

## Next steps for this package

1. Fill in the maintainer and license fields in `package.xml`.
2. Publish `/joint_states` so the wheels show up in RViz.

## Our launch file

```bash
ros2 launch bringup bringup.launch.py
```

It starts `robot_state_publisher` with the Waffle Pi model in `urdf/`,
our `drive` node, which opens the OpenCR serial port, and the LiDAR driver,
which publishes `/scan` in the `base_scan` frame. For another LiDAR port, add
`lidar_port:=/dev/ttyUSB0`.
`teleop` is not in it: nodes started by `ros2 launch` can't read the keyboard.

**Don't run it alongside `turtlebot3_bringup robot.launch.py`.** Both open
the OpenCR and LiDAR serial ports and both start a `robot_state_publisher`; whichever
starts second fails or fights the first.
It's for the real robot only: in Gazebo there is no OpenCR, so `drive` exits
with `cannot open /dev/ttyACM0`.

## The drive node

```
/cmd_vel ──> drive ──serial (Dynamixel Protocol 2.0)──> OpenCR ──> wheel Dynamixels
               └──> /wheel_cmd (computed wheel speeds, for checking)
```

`drive` listens to `/cmd_vel` (`TwistStamped`) and works out how fast each
wheel has to spin:

```
left  = (v - w * wheel_separation / 2) / wheel_radius
right = (v + w * wheel_separation / 2) / wheel_radius
```

`v` is forward speed (m/s), `w` is turning speed (rad/s, left is positive).
If either wheel would pass `max_wheel_speed`, both are scaled down by the
same factor, so the robot slows down but keeps the same curve.

The stock OpenCR firmware takes body velocity, not wheel speeds, so `drive`
turns the (possibly scaled) wheel speeds back into `v` and `w` and writes
them to the OpenCR. The wheel speeds also go out on `/wheel_cmd` as a
`JointState` (`velocity` = `[left, right]` in rad/s) so you can check them.

What it writes to the OpenCR (ID 200):

| Address | What | When |
|---------|------|------|
| 149 | torque on (1) | at startup |
| 150-173 | 6 x int32, `v` and `w` in hundredths (cm/s, 0.01 rad/s) | every `/cmd_vel` |
| 19 | heartbeat counter | every 100 ms; the firmware stops the motors if it stops |

On exit it sends `v = w = 0` before closing the port. It also stops the robot
when `/cmd_vel` goes quiet for `cmd_timeout` seconds. That does not cover the
RC-100 joystick: the firmware adds the joystick speed itself.

It also reads the wheel ticks and the IMU heading back 50 times a second and
publishes `/odom` and the `odom -> base_footprint` TF. Distance comes from the
wheels and rotation from the IMU, because the wheels slip in turns.

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `port` | `/dev/ttyACM0` | OpenCR serial port |
| `baud_rate` | 1000000 | serial speed |
| `opencr_id` | 200 | OpenCR's Dynamixel ID |
| `wheel_separation` | 0.287 m | distance between the wheel centers (Waffle Pi) |
| `wheel_radius` | 0.033 m | wheel radius (Waffle Pi) |
| `max_wheel_speed` | 7.88 rad/s | cap per wheel (0.26 m/s / 0.033 m) |
| `cmd_timeout` | 0.5 s | stop after this long without `/cmd_vel` |
| `arm` | true | move the manipulator home at startup; `false` for a robot without the arm |
| `arm_home` | [0, -1.0, 0.7, 0.3] rad | home pose, joint1..joint4 (MoveIt's `home`) |
| `arm_lift_pitch` | -0.349 rad | tool angle (joint2+3+4) held on the way, 20° above level |
| `arm_rest` | [0, -2.05, 1.50, 0.62] rad | folded pose taken on exit, before the torque goes off |
| `arm_offsets` | [π/2, 0, 0, -0.733] rad | motor angle at each joint's zero (joint1 motor mounted turned 90°, joint4 horn one hole off); all 0 for an arm assembled as shipped |

### Arm at startup

**Clear the space around the arm before bringup: it moves for about 7 s.** Going
straight from folded to home makes the wrist hit the body, so `drive` moves in
three steps (same as LogiCat_ws): joint4 alone raises the tool to
`arm_lift_pitch`, joints 1-3 go home while joint4 keeps that tool angle, then
joint4 lowers to its home value. The other topics start after the arm is home.
On exit (Ctrl+C) the arm goes back through home, folds to `arm_rest` and then
releases its torque, so it does not drop.

Needs the `dynamixel_sdk` package: `rosdep install` in step 2 pulls it in,
or `sudo apt install ros-lyrical-dynamixel-sdk`.

Joint limits are in URDF angles (team calibration): joint1 ±1.52, joint2
-0.68π..1.57, joint3 -1.08..0.5π, joint4 -0.567..2.083 rad. Joint2's lower limit
stays at -0.68π because the arm settles at -2.09 without torque.

History (backup removed 2026-12-29): before 2026-12-28 the arm used the LogiCat_ws
xacro limits, no motor offsets (joint1 ended up turned 90°), LogiCat's home
[0, -0.446, -1.072, 1.985] (pushed joint4 into overload), and kept its torque on
exit without folding.
