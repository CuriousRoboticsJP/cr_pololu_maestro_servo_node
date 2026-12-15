"""Send one hand command and check the joint angles the RViz model gets.

Expects cr_hand.launch.py running (use_device:=false is fine). Publishes a
HandCommand, then waits for /actuator_states and /joint_states with the
strokes and angles that the default config/cr_hand_servo.yaml and the
linkage tables of CRHand_URDF_description give for it.

Usage: python3 check_hand_view.py <timeout in s>
"""

import math
import sys
import time

from cr_hand_interfaces.msg import HandCommand
import rclpy
from sensor_msgs.msg import JointState

COMMAND = {
    'palm_pos_cmd': 1.0,     # thumb_cm 20 mm
    'thumb_pos_cmd': 0.25,   # thumb_mcp: 1244 us -> 4.88 mm
    'index_pos_cmd': 1.0,    # 20 mm
    'middle_pos_cmd': 0.5,   # 1496 us -> 9.92 mm
    'ring_pos_cmd': 0.0,     # 992 us -> 0 mm (below 1000 us)
    'little_pos_cmd': 0.0,
}

# actuator stroke [m]
STROKES = {
    'thumb_cm': 0.020, 'thumb_mcp': 0.00488, 'index': 0.020,
    'middle': 0.00992, 'ring': 0.0, 'little': 0.0,
}

# joint angle [deg], from the Fusion linkage tables (linear between 0.5 mm steps)
ANGLES = {
    'Revolute 28': 93.1225,   # thumb CM
    'Revolute 27': 46.0001,   # thumb MCP
    'Revolute 20': 90.0,      # index MP
    'Revolute 19': 90.0,      # index PIP
    'Revolute 22': 45.3438,   # middle MP
    'Revolute 21': 59.3457,   # middle PIP
    'Revolute 24': 0.0,       # ring MP
    'Revolute 23': 0.0,       # ring PIP
    'Revolute 26': 0.0,       # little MP
    'Revolute 25': 0.0,       # little PIP
    'Revolute 29': 2.0,       # passive joints at their spring rest positions
    'Revolute 30': 4.0,
    'Revolute 31': 6.0,
}


def mismatches(msg, expected, to_unit, tol):
    """List the expected names that are missing or off in a JointState."""
    got = dict(zip(msg.name, msg.position))
    bad = []
    for name, want in expected.items():
        if name not in got:
            bad.append(f'{name}: missing')
        elif abs(to_unit(got[name]) - want) > tol:
            bad.append(f'{name}: {to_unit(got[name]):.4f}, expected {want:.4f}')
    return bad


def main():
    timeout = float(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node('ci_check_hand_view')
    last = {}
    node.create_subscription(
        JointState, '/joint_states', lambda m: last.__setitem__('joints', m), 10)
    node.create_subscription(
        JointState, '/actuator_states', lambda m: last.__setitem__('strokes', m), 10)
    pub = node.create_publisher(HandCommand, '/hand_command', 10)
    cmd = HandCommand(**COMMAND)

    deadline = time.monotonic() + timeout
    next_send = 0.0
    problems = ['no messages yet']
    while time.monotonic() < deadline:
        if time.monotonic() >= next_send:
            pub.publish(cmd)
            next_send = time.monotonic() + 0.5
        rclpy.spin_once(node, timeout_sec=0.1)
        if 'joints' in last and 'strokes' in last:
            problems = (
                mismatches(last['strokes'], STROKES, lambda v: v, 1e-6)
                + mismatches(last['joints'], ANGLES, math.degrees, 0.05))
            if not problems:
                break
    node.destroy_node()
    rclpy.shutdown()

    if problems:
        print('The model does not match the command:')
        for p in problems:
            print('  ' + p)
        return 1
    print(f'actuator_states and joint_states match the command ({len(ANGLES)} joints)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
