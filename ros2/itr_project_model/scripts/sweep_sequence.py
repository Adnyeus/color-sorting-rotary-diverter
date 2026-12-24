#!/usr/bin/env python3
"""Spawn a box, sweep it to a target angle, return to 0. Repeats until Ctrl+C."""
import math
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

# name, colour (r g b), arm target in degrees
STEPS = [
    ('block_red', '0.85 0.25 0.25', 90),
    ('block_yellow', '0.95 0.75 0.10', 50),
    ('block_black', '0.08 0.08 0.08', 30),
]
BOX_ANGLE = 15.0   # degrees ahead of the sweep's start position
RADIUS = 0.12      # distance from the pivot to the sweep (m)
SIZE = 0.025       # box edge (m)
BOX_Z = 0.032      # just above the plate (m)
WORLD = 'itr_world'


def box_sdf(name, rgb):
    s = f'<box><size>{SIZE} {SIZE} {SIZE}</size></box>'
    return (
        f'<sdf version="1.8"><model name="{name}"><link name="link">'
        '<inertial><mass>0.05</mass><inertia>'
        '<ixx>5.2e-6</ixx><iyy>5.2e-6</iyy><izz>5.2e-6</izz>'
        '</inertia></inertial>'
        f'<collision name="c"><geometry>{s}</geometry></collision>'
        f'<visual name="v"><geometry>{s}</geometry><material>'
        f'<ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
        '</material></visual></link></model></sdf>'
    )


class SweepSequence(Node):
    def __init__(self):
        super().__init__('sweep_sequence')
        self.angle = None
        self.pub = self.create_publisher(Float64, '/arm_cmd', 10)
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)

    def on_state(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name == 'arm_joint':
                self.angle = pos

    def wait(self, seconds):
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def move_to(self, degrees):
        target = math.radians(degrees)
        self.get_logger().info(f'Moving arm to {degrees} deg')
        while rclpy.ok():
            self.pub.publish(Float64(data=target))
            self.wait(0.1)
            self.get_logger().info(f"  arm at {math.degrees(self.angle):.1f} deg", throttle_duration_sec=2.0)
            if self.angle is not None and abs(self.angle - target) < 0.01:
                return

    def spawn(self, name, rgb):
        a = math.radians(BOX_ANGLE)
        self.get_logger().info(f'Spawning {name}')
        subprocess.run([
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', WORLD, '-name', name,
            '-x', f'{RADIUS * math.cos(a):.4f}',
            '-y', f'{RADIUS * math.sin(a):.4f}',
            '-z', str(BOX_Z),
            '-string', box_sdf(name, rgb),
        ], check=False)

    def remove(self, name):
        subprocess.run([
            'gz', 'service', '-s', f'/world/{WORLD}/remove',
            '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', f'name: "{name}", type: MODEL',
        ], check=False, stdout=subprocess.DEVNULL)

    def run(self):
        self.get_logger().info('Waiting for the arm in Gazebo...')
        while rclpy.ok() and self.angle is None:
            self.wait(0.2)
        while rclpy.ok():
            self.move_to(0)
            for name, _, _ in STEPS:   # clear the last cycle's boxes
                self.remove(name)
            self.wait(1.0)
            for name, rgb, target in STEPS:
                self.spawn(name, rgb)
                self.wait(2.0)
                self.move_to(target)
                self.wait(1.0)
                self.move_to(0)
                self.wait(1.0)
            self.wait(3.0)


def main():
    rclpy.init()
    node = SweepSequence()
    try:
        node.run()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
