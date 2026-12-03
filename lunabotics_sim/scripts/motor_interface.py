#!/usr/bin/env python3
"""Lightweight motor command interface for the lunabot Gazebo sim.

Publishes std_msgs/Float64 to the topics bridged in lunabot_sim.launch.py.
Subclass LunabotMotors (or create an instance inside your own node) and call
the set_* functions from your logic.

Conventions (ROS REP 103: x forward, y left, z up):
  wheels   : rad/s, positive = roll forward, all four wheels
  steering : rad,   positive = turn left, 0 = straight
  bucket   : rad,   0 = carry pose, -2.356 (-135 deg) = dump pose
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

WHEELS = ('front_left', 'front_right', 'rear_left', 'rear_right')
STEERS = ('front_left', 'front_right')

WHEEL_MAX_RADPS = 20.0                     # matches the URDF joint velocity limit
STEER_LIMIT_RAD = math.radians(90.0)       # software clamp, adjust to your hardware
BUCKET_MIN_RAD, BUCKET_MAX_RAD = -2.356194, 0.0   # matches the URDF joint limits


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


class LunabotMotors(Node):
    def __init__(self, node_name='lunabot_motors', robot='lunabot'):
        super().__init__(node_name)
        self._wheel_pubs = {
            w: self.create_publisher(Float64, f'/{robot}/wheel_{w}/cmd_vel', 10)
            for w in WHEELS
        }
        self._steer_pubs = {
            s: self.create_publisher(Float64, f'/{robot}/steer_{s}/cmd_pos', 10)
            for s in STEERS
        }
        self._bucket_pub = self.create_publisher(Float64, f'/{robot}/bucket/cmd_pos', 10)

    # ---------------- single-motor commands ----------------
    def set_wheel_velocity(self, wheel, radps):
        """wheel: 'front_left' | 'front_right' | 'rear_left' | 'rear_right'"""
        radps = _clamp(float(radps), -WHEEL_MAX_RADPS, WHEEL_MAX_RADPS)
        self._wheel_pubs[wheel].publish(Float64(data=radps))

    def set_steer_angle(self, side, angle_rad):
        """side: 'front_left' | 'front_right'. Holds the angle until changed."""
        angle_rad = _clamp(float(angle_rad), -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        self._steer_pubs[side].publish(Float64(data=angle_rad))

    def set_bucket_angle(self, angle_rad):
        angle_rad = _clamp(float(angle_rad), BUCKET_MIN_RAD, BUCKET_MAX_RAD)
        self._bucket_pub.publish(Float64(data=angle_rad))

    # ---------------- convenience groups ----------------
    def set_all_wheels(self, radps):
        for w in WHEELS:
            self.set_wheel_velocity(w, radps)

    def set_left_right_wheels(self, left_radps, right_radps):
        self.set_wheel_velocity('front_left', left_radps)
        self.set_wheel_velocity('rear_left', left_radps)
        self.set_wheel_velocity('front_right', right_radps)
        self.set_wheel_velocity('rear_right', right_radps)

    def set_both_steering(self, left_rad, right_rad=None):
        self.set_steer_angle('front_left', left_rad)
        self.set_steer_angle('front_right', left_rad if right_rad is None else right_rad)

    def stop_wheels(self):
        self.set_all_wheels(0.0)


def main():
    """Quick smoke test: steer slightly left, drive forward 3 s, stop."""
    rclpy.init()
    motors = LunabotMotors()
    try:
        motors.set_both_steering(0.2)
        motors.set_bucket_angle(0.0)
        end = motors.get_clock().now().nanoseconds + 3_000_000_000
        while rclpy.ok() and motors.get_clock().now().nanoseconds < end:
            motors.set_all_wheels(5.0)
            rclpy.spin_once(motors, timeout_sec=0.1)
    finally:
        motors.stop_wheels()
        rclpy.spin_once(motors, timeout_sec=0.1)
        motors.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
