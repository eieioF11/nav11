#!/usr/bin/env python3
"""Waypoint walker controller for simulated persons in person_follow_world.sdf.

Drives target_person along a closed loop weaving around obstacles (ideal for testing
obstacle-avoiding person following AND loop-closure SLAM while following a person),
and optionally pauses if the robot falls too far behind.
Also drives bystander_person along an independent crossing route to test multi-person tracking.
"""

import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class SimPersonWalker(Node):
    def __init__(self) -> None:
        super().__init__("sim_person_walker")

        self.declare_parameter("mode", "patrol")  # "patrol" or "stationary"
        self.declare_parameter("walk_speed", 0.36)
        self.declare_parameter("bystander_speed", 0.30)
        self.declare_parameter("wait_for_robot", True)
        self.declare_parameter("max_lead_distance", 4.5)
        self.declare_parameter("start_delay_sec", 3.0)

        self.mode = str(self.get_parameter("mode").value).strip().lower()
        self.walk_speed = float(self.get_parameter("walk_speed").value)
        self.bystander_speed = float(self.get_parameter("bystander_speed").value)
        self.wait_for_robot = bool(self.get_parameter("wait_for_robot").value)
        self.max_lead_distance = float(self.get_parameter("max_lead_distance").value)
        self.start_delay_sec = float(self.get_parameter("start_delay_sec").value)

        # Closed loop weaving around crates, pillars, and the central partition
        self.target_waypoints: List[Tuple[float, float]] = [
            (4.8, -1.6),
            (10.5, -1.8),
            (11.2, 2.2),
            (14.8, 5.6),
            (9.5, 6.2),
            (5.5, 5.8),
            (0.5, 5.8),
            (-0.4, 1.5),
            (2.6, 0.0),
        ]
        self.bystander_waypoints: List[Tuple[float, float]] = [
            (6.5, -4.2),
            (11.0, -4.5),
            (11.0, -6.5),
            (4.0, -6.5),
            (4.0, -4.2),
        ]
        self.target_wp_idx = 0
        self.bystander_wp_idx = 0

        self.target_pose: Optional[Tuple[float, float, float]] = None
        self.bystander_pose: Optional[Tuple[float, float, float]] = None
        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self._start_time_sec: Optional[float] = None

        self.target_cmd_pub = self.create_publisher(Twist, "/target_person/cmd_vel", 10)
        self.bystander_cmd_pub = self.create_publisher(Twist, "/bystander_person/cmd_vel", 10)

        self.create_subscription(Odometry, "/target_person/odom", self._on_target_odom, 10)
        self.create_subscription(Odometry, "/bystander_person/odom", self._on_bystander_odom, 10)
        self.create_subscription(Odometry, "/odom", self._on_robot_odom, 10)

        self.timer = self.create_timer(0.05, self._on_timer)
        self.get_logger().info(
            f"sim_person_walker ready (mode={self.mode}, speed={self.walk_speed:.2f} m/s, "
            f"wait_for_robot={self.wait_for_robot})"
        )

    def _on_target_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.target_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))

    def _on_bystander_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.bystander_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))

    def _on_robot_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.robot_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))

    @staticmethod
    def _drive_toward(
        pose: Tuple[float, float, float],
        waypoints: List[Tuple[float, float]],
        wp_idx: int,
        speed: float,
    ) -> Tuple[Twist, int]:
        x, y, yaw = pose
        wx, wy = waypoints[wp_idx]
        dist = math.hypot(wx - x, wy - y)
        if dist < 0.45:
            wp_idx = (wp_idx + 1) % len(waypoints)
            wx, wy = waypoints[wp_idx]
            dist = math.hypot(wx - x, wy - y)

        desired_yaw = math.atan2(wy - y, wx - x)
        err = _normalize_angle(desired_yaw - yaw)

        cmd = Twist()
        cmd.angular.z = max(-1.0, min(1.0, 1.8 * err))
        if abs(err) < 0.75:
            cmd.linear.x = speed * max(0.25, math.cos(err))
        else:
            cmd.linear.x = 0.0
        return cmd, wp_idx

    def _on_timer(self) -> None:
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if self._start_time_sec is None:
            self._start_time_sec = now_sec
        if (now_sec - self._start_time_sec) < self.start_delay_sec:
            return

        if self.mode != "patrol":
            self.target_cmd_pub.publish(Twist())
            self.bystander_cmd_pub.publish(Twist())
            return

        if self.target_pose is not None:
            paused = False
            if self.wait_for_robot and self.robot_pose is not None:
                d_robot = math.hypot(
                    self.target_pose[0] - self.robot_pose[0],
                    self.target_pose[1] - self.robot_pose[1],
                )
                if d_robot > self.max_lead_distance:
                    paused = True
            if paused:
                self.target_cmd_pub.publish(Twist())
            else:
                cmd, self.target_wp_idx = self._drive_toward(
                    self.target_pose, self.target_waypoints, self.target_wp_idx, self.walk_speed
                )
                self.target_cmd_pub.publish(cmd)

        if self.bystander_pose is not None:
            b_cmd, self.bystander_wp_idx = self._drive_toward(
                self.bystander_pose, self.bystander_waypoints, self.bystander_wp_idx, self.bystander_speed
            )
            self.bystander_cmd_pub.publish(b_cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimPersonWalker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.target_cmd_pub.publish(Twist())
        node.bystander_cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
