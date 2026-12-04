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
import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

WHEELS = ('front_left', 'front_right', 'rear_left', 'rear_right')
STEERS = ('front_left', 'front_right')

WHEEL_MAX_RADPS = 20.0                     # matches the URDF joint velocity limit
STEER_LIMIT_RAD = math.radians(90.0)       # software clamp, adjust to your hardware
BUCKET_MIN_RAD, BUCKET_MAX_RAD = -2.356194, 0.0   # matches the URDF joint limits
WHEEL_RADIUS_M = 0.15 
WHEELBASE_M = 0.7983
FRONT_TRACK_M = 0.56 #update
BACK_TRACK_M = 0.56 #update with real values
CMD_TIMEOUT_S = 0.5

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
        self._last_cmd_time = self.get_clock().now()
        self.create_subscription(Twist, '/cmd_vel', self.twist_callback, 10)
        self.create_timer(0.1, self._watchdog)   # 10 Hz

    def twist_callback(self, msg: Twist):
        self.get_logger().info(f'cmd v={msg.linear.x:.3f} w={msg.angular.z:.3f}')
        self._last_cmd_time = self.get_clock().now()

        v = msg.linear.x          # forward speed, m/s
        w = msg.angular.z         # yaw rate, rad/s (+ = left)
        if abs(v) < 1e-3 and abs(w) < 1e-3:
            self._stop()       # zero the wheels only, leave the steering where it is
            return

        # keep steer angles reachable: |w| <= |v| * tan(delta_max) / L
        w = self._limit_omega(v,w)

        self.set_robot_twist(v, w, WHEELBASE_M, FRONT_TRACK_M, BACK_TRACK_M)
    
    def _limit_omega(self, v, w):
        limit = STEER_LIMIT_RAD * 0.95
        for sign in (-1.0, 1.0):
            vx = abs(v + sign * w * FRONT_TRACK_M / 2)
            angle = np.arctan2(abs(w) * WHEELBASE_M, vx)   # steer angle off straight, 0..90°
            if angle > limit:
                w *= limit / angle                          
        return float(w)

    def _stop(self):
        for w in WHEELS:
            self.set_wheel_velocity(w, 0.0)
            
    def _watchdog(self):
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if age > CMD_TIMEOUT_S:
            self._stop()

    # ---------------- single-motor commands ----------------
    def set_wheel_velocity(self, wheel, radps):
        """wheel: 'front_left' | 'front_right' | 'rear_left' | 'rear_right'"""
        radps = np.clip(float(radps), -WHEEL_MAX_RADPS, WHEEL_MAX_RADPS)
        self._wheel_pubs[wheel].publish(Float64(data=radps))

    def set_steer_angle(self, side, angle_rad):
        """side: 'front_left' | 'front_right'. Holds the angle until changed."""
        angle_rad = np.clip(float(angle_rad), -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        self._steer_pubs[side].publish(Float64(data=angle_rad))

    def set_bucket_angle(self, angle_rad):
        angle_rad = np.clip(float(angle_rad), BUCKET_MIN_RAD, BUCKET_MAX_RAD)
        self._bucket_pub.publish(Float64(data=angle_rad))

    # ------------ Calculations for individual wheels ----------------
    def set_robot_twist(self, velocity, angular_velocity, wheelbase, front_wheeltrack, back_wheeltrack, use_sim=True):
        """Params: 
            velocity: refers to the body velocity 
                of the rover
            angular_velocity: body angular velocity
            wheelbase: the wheelbase between two pairs of wheels
            wheeltrack: the wheeltrack between the front set of wheels.
            use_sim: optional, changes from publishing to gazebo topic 
                to direct information to motor drivers

            sets all the speeds of the wheels to their intended  
            """
        if not use_sim:
            self.get_logger().error('real hardware has not implemented yet.')
            raise NotImplementedError\
        
        
        v, w = velocity, angular_velocity
        vy = w * wheelbase

        # front wheels
        v_f_l, phi_left  = self._wheel_cmd(v - w * front_wheeltrack / 2, vy)
        v_f_r, phi_right = self._wheel_cmd(v + w * front_wheeltrack / 2, vy)

        #back wheels
        omega_b = angular_velocity*(back_wheeltrack/2)
        v_b_l = velocity - omega_b#back left
        v_b_r = velocity + omega_b #back right
        
        
        velocities = [v_f_l,v_f_r,v_b_l,v_b_r]
        for i in range(len(WHEELS)):
            self.set_wheel_velocity(WHEELS[i],velocities[i]/WHEEL_RADIUS_M)
        self.set_steer_angle('front_left',phi_left)
        self.set_steer_angle('front_right',phi_right)

    def _wheel_cmd(self, vx, vy):
        """Return (signed speed, steer angle) for a wheel with velocity vector (vx, vy)."""
        speed = np.hypot(vx, vy)
        if vx < 0:
            return -speed, np.arctan2(-vy, -vx)
        return speed, np.arctan2(vy, vx)

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LunabotMotors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._stop()
            rclpy.spin_once(node, timeout_sec=0.1)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
