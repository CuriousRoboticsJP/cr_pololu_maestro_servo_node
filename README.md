# cr_pololu_maestro_servo_node
[![CI](https://github.com/CuriousRoboticsJP/cr_pololu_maestro_servo_node/actions/workflows/ci.yml/badge.svg)](https://github.com/CuriousRoboticsJP/cr_pololu_maestro_servo_node/actions/workflows/ci.yml)

ROS 2 node that drives the Curious Robotics CR Hand through a Pololu Maestro
servo controller over USB.

## Requirements
* Ubuntu 24.04 with ROS 2 Jazzy
  (Ubuntu 22.04 with ROS 2 Humble also builds; CI checks both)
* libusb-1.0-0-dev (installed by rosdep below)

## Quick start
`cr_hand.repos` pulls this node, the message definitions
([cr_hand_interfaces](https://github.com/CuriousRoboticsJP/cr_hand_interfaces))
and the hand model
([CRHand_URDF_description](https://github.com/CuriousRoboticsJP/CRHand_URDF_description))
into one workspace.

```bash
sudo apt install -y python3-vcstool
mkdir -p ~/cr_hand_ws/src && cd ~/cr_hand_ws
curl -sSL https://raw.githubusercontent.com/CuriousRoboticsJP/cr_pololu_maestro_servo_node/main/cr_hand.repos | vcs import src
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Give your user access to the Maestro over USB (once per computer):

```bash
cd /tmp && tar -xzf ~/cr_hand_ws/src/cr_pololu_maestro_servo_node/install/maestro-linux-*.tar.gz
sudo cp /tmp/maestro-linux/99-pololu.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Run the node with the hand connected:

```bash
ros2 run cr_pololu_maestro_servo_node cr_servo_node
```

Send a command (each value is 0.0 to 1.0 of the servo range):

```bash
ros2 topic pub --once /hand_command cr_hand_interfaces/msg/HandCommand \
  "{palm_pos_cmd: 0.0, thumb_pos_cmd: 0.5, index_pos_cmd: 0.5, middle_pos_cmd: 0.5, ring_pos_cmd: 0.5, little_pos_cmd: 0.5}"
```

Cycle through the built-in test poses:

```bash
ros2 run cr_pololu_maestro_servo_node test_cr_servo_node
```

## Show the hand in RViz

`cr_hand.launch.py` starts the node, and shows the hand model from
[CRHand_URDF_description](https://github.com/CuriousRoboticsJP/CRHand_URDF_description)
in RViz in the same pose as the real hand:

```bash
ros2 launch cr_pololu_maestro_servo_node cr_hand.launch.py
```

Without a hand connected, add `use_device:=false`: the node then only
echoes the commands, so you can try the view with `/hand_command`.

How it works: besides `/hand_state`, the node publishes `actuator_states`
(`sensor_msgs/JointState`), the stroke of each actuator in m (0 - 0.020).
`cr_hand_coupling` of CRHand_URDF_description turns the strokes into the
angles of all joints on `joint_states`, using linkage tables measured on the
Fusion model. The 3 passive joints of the middle, ring and little fingers
stay at their spring rest positions (2, 4 and 6 deg), as the hand has no
sensor for them.

The strokes come from the commands, not from a sensor (the actuators report
no position), and the model moves at once while the actuators take a moment.

### Channels and calibration

`config/cr_hand_servo.yaml` sets which actuator is on each channel and the
pulse widths at stroke 0 mm and 20 mm. **These values are provisional and
not measured on a real hand yet:**

| Channel | HandCommand field | Actuator | Moves |
|---|---|---|---|
| 0 | `palm_pos_cmd` | `thumb_cm` | thumb base rotation (`Revolute 28`) |
| 1 | `thumb_pos_cmd` | `thumb_mcp` | thumb bend (`Revolute 27`) |
| 2 | `index_pos_cmd` | `index` | index MP and PIP |
| 3 | `middle_pos_cmd` | `middle` | middle MP and PIP |
| 4 | `ring_pos_cmd` | `ring` | ring MP and PIP |
| 5 | `little_pos_cmd` | `little` | little MP and PIP |

- Command 0.0 - 1.0 is sent as a 992 - 2000 microsecond pulse.
- Each actuator is taken to be at 0 mm (finger open) at 1000 microseconds
  and at 20 mm (finger closed) at 2000, linear in between (PQ12-R nominal).

To check them, send one channel at a time and compare the real finger with
the model. Change the values in the file, or use your own copy with
`params_file:=/path/to/my_hand.yaml`. Swap the two pulse widths of a channel
if that actuator moves the other way.

## Docker + WSL2 Usage
* WSL2 with Ubuntu 24.04
* USBIPD which can be found [here](https://github.com/dorssel/usbipd-win)
* Connect USB device instructions [here](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)

## Pololu Documentation
The documentation for the Pololu controllers is available [here](https://www.pololu.com/resources/documentation)

The utilities have been provided here with an install script. The package can be untarred and used locally.
```bash
cd ./install
sudo ./install_pololu_utils.sh
```
NOTE:
* The Pololu Utilities are unpackaged in the install folder under `maestro-linux`.
* The utilities are meant to be run locally on the host, not in the docker container!

## License
Apache License 2.0, see [LICENSE](LICENSE).
The Pololu Maestro software in `install/maestro-linux-*.tar.gz` is Pololu's
and is not covered by this license.
