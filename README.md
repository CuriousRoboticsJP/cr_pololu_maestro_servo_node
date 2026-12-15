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
