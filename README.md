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
### 1. communication constraints violation
```sh
[ros2_control_node-2] [ERROR] [1784204650.214647700] [FrankaHardwareInterface]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
[ros2_control_node-2] [ERROR] [1784204650.214717766] [FrankaHardwareInterface]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]

# off gro
sudo ethtool -K eno1 gro off
# check
ethtool -k eno1 | grep generic-receive-offload
```

```sh
# switch cpu to performance
sudo apt update 
sudo apt install -y linux-tools-common linux-tools-$(uname -r)
sudo cpupower frequency-set -g performance
# forever switch
sudo apt install -y cpufrequtils
echo 'GOVERNOR="performance"' | sudo tee /etc/default/cpufrequtils
sudo systemctl disable ondemand
sudo systemctl enable --now cpufrequtils
```

```sh
vim /etc/security/limits.d/99-realtime.conf
# modify @realtime
@realtime soft memlock unlimited
@realtime hard memlock unlimited
```