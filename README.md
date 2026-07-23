# SERL Franka Controllers ROS 2

`serl_franka_controllers_ros2` provides a ROS 2 Cartesian impedance controller and a joint reset controller adapted to the `franka_ros2` interfaces in this workspace.

The package is intended for the current Humble-based Franka stack in `/home/ubuntu/franka_ros2_ws`. It no longer uses ROS 1, `dynamic_reconfigure`, or custom Jacobian messages.

## Controllers

### Cartesian impedance controller

This controller exposes:

- `~/equilibrium_pose` as `geometry_msgs/msg/PoseStamped`
- optional `~/franka_jacobian` as `std_msgs/msg/Float64MultiArray`
- runtime parameter updates through the standard ROS 2 `set_parameters` service

The control law follows the original SERL Cartesian impedance structure:

- Cartesian PD with optional integral term
- nullspace joint regulation
- torque-rate saturation
- translational and rotational reference clipping for safer online tracking

### Joint position controller

This controller interpolates from the current joint state to a configured target over `motion_duration` seconds. It is used by the PLD/SERL runtime for joint reset.

## Build

```bash
cd /home/ubuntu/franka_ros2_ws
source /opt/ros/humble/setup.bash

colcon build \
  --packages-select serl_franka_controllers_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \

source /home/ubuntu/franka_ros2_ws/install/setup.bash
```

## Launch

### Cartesian impedance

```bash
ros2 launch serl_franka_controllers_ros2 impedance.launch.py \
  robot_ip:=172.16.0.2 \
  robot_type:=fr3 \
  load_gripper:=false
```

Optional launch arguments:

- `namespace`
- `controllers_yaml`
- `controller_name`

### Joint reset

```bash
ros2 launch serl_franka_controllers_ros2 joint.launch.py \
  robot_ip:=172.16.0.2 \
  robot_type:=fr3 \
  load_gripper:=false
```

To override the reset target, edit `config/serl_franka_controllers.yaml` or pass an alternate `controllers_yaml`.

## Send commands

Publish a target pose:

```bash
ros2 topic pub --qos-reliability best_effort -r 10 \
  /cartesian_impedance_controller/equilibrium_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base'}, pose: {position: {x: 0.45, y: 0.0, z: 0.35}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}"
```

Update compliance parameters at runtime:

```bash
ros2 param set /cartesian_impedance_controller translational_stiffness 1200.0
ros2 param set /cartesian_impedance_controller translational_clip_x 0.01
```

Inspect the Jacobian stream:

```bash
ros2 param set /cartesian_impedance_controller publish_jacobian true
ros2 topic echo /cartesian_impedance_controller/franka_jacobian
```

## Python example

An updated ROS 2 example script is available at `test/test.py`:

```bash
cd /home/ubuntu/franka_ros2_ws
source /opt/ros/humble/setup.bash
source /home/ubuntu/franka_ros2_ws/install/setup.bash
python src/serl_franka_controllers_ros2/test/test.py --robot_ip=172.16.0.2
```

The script launches the impedance controller, publishes a few example poses, and updates controller parameters through the ROS 2 parameter service.

## Troubleshooting

### 1. `communication_constraints_violation`

Typical error:

```text
[ros2_control_node-2] [ERROR] [1784204650.214647700] [FrankaHardwareInterface]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
```

This reflex is usually triggered when the 1 kHz control connection misses its
communication deadline. Common causes include NIC packet coalescing, CPU
frequency scaling, CPU scheduling latency, and other traffic on the robot
network. Stop the controller and recover the robot from the Franka Desk before
starting it again.

The commands below change host-wide settings. Replace `eno1` with the Ethernet
interface connected directly to the robot. The interface can be found with:

```bash
ip route get 172.16.0.2
ping -c 4 172.16.0.2
```

The `dev` field printed by `ip route get` is the interface name. A wired,
dedicated robot connection is recommended; avoid Wi-Fi, USB Ethernet adapters,
VPN routing, and unrelated traffic on this interface.

#### Disable Generic Receive Offload (GRO)

GRO combines received packets and can add latency to the real-time control
stream. Disable it on the robot-facing interface:

```bash
sudo ethtool -K eno1 gro off
ethtool -k eno1 | grep generic-receive-offload
```

The expected result is:

```text
generic-receive-offload: off
```

This setting may be reset after a reboot or after the network connection is
recreated. If necessary, apply the command from the network manager's
post-connect hook or a systemd service after the interface is online.

#### Set the CPU frequency governor to `performance`

Install `cpupower`, select the performance governor, and verify it:

```bash
sudo apt update
sudo apt install -y linux-tools-common linux-tools-$(uname -r)
sudo cpupower frequency-set -g performance
cpupower frequency-info | grep "current policy"
```

To make the governor persistent on systems using `cpufrequtils`:

```bash
sudo apt install -y cpufrequtils
echo 'GOVERNOR="performance"' | sudo tee /etc/default/cpufrequtils
sudo systemctl disable --now ondemand
sudo systemctl enable --now cpufrequtils
```

The service names can differ between Ubuntu versions. If `ondemand.service`
does not exist, that command can be ignored; verify the active governor with
`cpupower frequency-info`.

#### Grant real-time and memory-lock permissions

Create a `realtime` group, add the current user to it, and configure PAM limits:

```bash
sudo groupadd --force realtime
sudo usermod -aG realtime "$USER"
sudo tee /etc/security/limits.d/99-realtime.conf >/dev/null <<'EOF'
@realtime soft rtprio 99
@realtime hard rtprio 99
@realtime soft memlock unlimited
@realtime hard memlock unlimited
EOF
```

Log out completely and log back in (or reboot) so that the new group membership
and limits take effect. Then verify:

```bash
id -nG | tr ' ' '\n' | grep '^realtime$'
ulimit -r
ulimit -l
```

`ulimit -r` should report `99`, and `ulimit -l` should report `unlimited`.

#### Optional: disable real-time runtime throttling

If deadline misses continue, real-time throttling can be disabled temporarily:

```bash
sudo sysctl -w kernel.sched_rt_runtime_us=-1
```

This is a system-wide setting: a runaway real-time process can make the host
unresponsive. Use it only on a dedicated robot-control machine. Restore the
default behavior by rebooting or with:

```bash
sudo sysctl -w kernel.sched_rt_runtime_us=950000
```

#### Pin the control process to a CPU

Choose an otherwise idle physical CPU core (CPU `1` is only an example), keep
other heavy workloads off that core, and start the process with `taskset`:

```bash
taskset -c 1 python3 src/serl_controller_ros2/scripts/franka_server.py \
  --robot_ip=172.16.0.2 \
  --robot_type=fr3
```

The `franka_server.py` command belongs to the companion SERL runtime repository;
adjust the path to match that workspace. When launching this ROS 2 package
directly, CPU affinity can instead be inherited by the launched processes:

```bash
taskset -c 1 ros2 launch serl_franka_controllers_ros2 impedance.launch.py \
  robot_ip:=172.16.0.2 \
  robot_type:=fr3 \
  load_gripper:=false
```

Confirm the affinity of a running process with:

```bash
taskset -cp "$(pgrep -n ros2_control_node)"
```

Apply and test one change at a time. If the error persists, check the Ethernet
cable and link status, confirm that the robot has a direct and stable wired
connection, close CPU- or network-intensive applications, and inspect the link
for packet drops:

```bash
ip -s link show dev eno1
ethtool eno1 | grep -E 'Speed:|Duplex:|Link detected:'
```

A stable full-duplex link with no increasing RX/TX error or drop counters is
expected. These host optimizations reduce timing jitter, but they do not fix an
unsafe command. Also check commanded pose/torque discontinuities, controller
gains, collision thresholds, and any other reflex reason reported by Franka
Desk or `libfranka`.
