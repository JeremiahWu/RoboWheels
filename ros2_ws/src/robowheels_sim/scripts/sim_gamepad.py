#!/usr/bin/env python3
"""Map the Microntek gamepad to the GS130 simulation only."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

ARM_STOP_MARGIN = 0.05


class SimGamepad(Node):
    def __init__(self):
        super().__init__('sim_gamepad', automatically_declare_parameters_from_overrides=True)
        self.drive = self.create_publisher(Twist, '/cmd_vel', 1)
        self.arms = {}
        self.targets = {}
        self.arm_ranges = {}
        for side in ('left', 'right'):
            for joint in ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch', 'wrist_roll'):
                name = f'{side}_{joint}'
                param = f'arm.{name}'
                if not self.has_parameter(param):
                    continue
                lower, home, upper = self.get_parameter(param).value
                self.arms[name] = self.create_publisher(Float64, f'/sim/arms/{name}', 1)
                self.arm_ranges[name] = (lower + ARM_STOP_MARGIN, home, upper - ARM_STOP_MARGIN)
                self.targets[name] = home
        self.last_input = None
        self.driving = False
        self.create_subscription(Joy, '/joy', self.receive, qos_profile_sensor_data)
        self.create_timer(0.1, self.check_connection)

    def stop(self):
        if self.driving:
            self.drive.publish(Twist())
            self.driving = False

    def check_connection(self):
        if self.last_input is not None and time.monotonic() - self.last_input > 0.25:
            self.stop()
            self.last_input = None

    def receive(self, msg):
        if len(msg.buttons) < 10 or len(msg.axes) < 4 or not all(map(math.isfinite, msg.axes)):
            self.stop()
            return
        now = time.monotonic()
        dt = min(now - self.last_input, 0.08) if self.last_input is not None else 0.0
        self.last_input = now
        buttons = msg.buttons
        left, right, drive, reset = buttons[4], buttons[5], buttons[7], buttons[9]
        x, y = msg.axes[:2]
        if drive and not (left or right or reset):
            command = Twist()
            command.linear.x = 0.3 * y
            command.angular.z = 2.0 * x
            self.drive.publish(command)
            self.driving = True
        else:
            self.stop()

        # Some Microntek modes report the right stick as the four face
        # buttons. Prefer the analog stick, then the hat, then digital input.
        wrist, elbow = msg.axes[2:4]
        if not (wrist or elbow) and len(msg.axes) >= 6:
            wrist, elbow = msg.axes[4:6]
        if not (wrist or elbow):
            elbow = buttons[0] - buttons[2]  # up / down
            wrist = buttons[3] - buttons[1]  # left / right
        for side, selected in (('left', left), ('right', right)):
            if not (selected or reset):
                continue
            for joint, value in (('shoulder_pitch', y), ('shoulder_roll', x),
                                 ('elbow_pitch', elbow), ('wrist_roll', wrist)):
                name = f'{side}_{joint}'
                if name not in self.arms:
                    continue
                lower, home, upper = self.arm_ranges[name]
                target = self.targets[name] + 0.65 * dt * value
                self.targets[name] = home if reset else max(lower, min(upper, target))
                self.arms[name].publish(Float64(data=self.targets[name]))


def main():
    rclpy.init()
    node = SimGamepad()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
