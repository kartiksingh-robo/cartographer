#!/usr/bin/env python3
# Copyright 2024 RoboticsClub IITDh. Apache-2.0
"""
coordination_node.py  –  SOI Cartographer Challenge
=====================================================
Central coordinator for inter-robot frontier assignment.

Design (frame-safe):
  • Each robot's frontiers are in its OWN robot_X/odom frame.
  • We only assign robot_X's OWN frontiers back to robot_X.
    (Cross-frame assignment would require an accurate relative transform.)
  • The coordinator picks the highest-scoring frontier for each robot
    from that robot's own list, favouring frontiers far from the
    OTHER robot's current position (translated by known spawn offset).
  • Spawn offsets: robot_1 at world (0,0), robot_2 at world (2,0).
    These match the challenge_bridge competition.launch.py arguments.

Input  : /robot_X/frontiers         [geometry_msgs/PoseArray]
         /robot_X/pose_estimate     [geometry_msgs/PoseWithCovarianceStamped]
Output : /robot_X/assigned_frontier [geometry_msgs/PoseStamped]
"""
from __future__ import annotations

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped

# Minimum world-frame distance between the two assigned goals
MIN_SEPARATION   = 1.5   # m
GOAL_REACHED_R   = 0.40  # m – treat goal as reached when robot is this close
# Weights for frontier scoring
W_INFO           = 2.0   # Information gain
W_DIST           = 1.0   # Distance penalty
W_REPULSION      = 5.0   # Repulsion from other robot's goal/pose

# Known spawn offsets (world frame) – needed for cross-robot distance calculation.
# robot_1 spawns at (0, 0), robot_2 spawns at (2, 0).
SPAWN: dict[str, tuple[float, float]] = {
    'robot_1': (0.0, 0.0),
    'robot_2': (2.0, 0.0),
}


def odom_to_world(robot_id: str, x: float, y: float) -> tuple[float, float]:
    """Convert robot_X/odom coordinates to world frame using spawn offset."""
    sx, sy = SPAWN[robot_id]
    return x + sx, y + sy


class CoordinationNode(Node):

    def __init__(self) -> None:
        super().__init__('coordination_node')
        self.get_logger().info('CoordinationNode starting...')

        # frontier lists: (x, y, info_gain) in robot_X/odom frame
        self._frontiers: dict[str, list[tuple[float, float, float]]] = {
            'robot_1': [], 'robot_2': [],
        }
        # current pose in robot_X/odom frame
        self._poses: dict[str, tuple[float, float]] = {
            'robot_1': (0.0, 0.0),
            'robot_2': (0.0, 0.0),
        }
        # currently assigned goal in robot_X/odom frame
        self._goals: dict[str, tuple[float, float] | None] = {
            'robot_1': None, 'robot_2': None,
        }

        for rid in ('robot_1', 'robot_2'):
            self.create_subscription(
                PoseArray, f'/{rid}/frontiers_pa',
                lambda msg, r=rid: self._frontier_cb(msg, r), 10)
            self.create_subscription(
                PoseWithCovarianceStamped, f'/{rid}/pose_estimate',
                lambda msg, r=rid: self._pose_cb(msg, r), 10)

        self._pubs: dict[str, rclpy.publisher.Publisher] = {
            rid: self.create_publisher(
                PoseStamped, f'/{rid}/assigned_frontier', 10)
            for rid in ('robot_1', 'robot_2')
        }

        self._last_assign_time = -100.0

    # ── callbacks ─────────────────────────────────────────────────────────────

    def _frontier_cb(self, msg: PoseArray, rid: str) -> None:
        self.get_logger().info(f"[coord debug] Received {len(msg.poses)} frontiers from {rid}")
        self._frontiers[rid] = [
            (p.position.x, p.position.y, p.position.z)
            for p in msg.poses
        ]
        
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_assign_time > 0.5:
            self._assign()
            self._last_assign_time = now

    def _pose_cb(self, msg: PoseWithCovarianceStamped, rid: str) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self._poses[rid] = (x, y)
        # auto-clear goal when robot is close enough
        goal = self._goals[rid]
        if goal is not None:
            if math.hypot(x - goal[0], y - goal[1]) < GOAL_REACHED_R:
                self._goals[rid] = None

    # ── assignment ────────────────────────────────────────────────────────────

    def _score(self, rid: str, fx: float, fy: float, info: float, other_goal_w: tuple[float, float] | None, other_pose_w: tuple[float, float]) -> float:
        """Score a frontier for robot `rid` (coordinates in rid's odom frame)."""
        px, py = self._poses[rid]
        dist = math.hypot(fx - px, fy - py) + 1e-6
        
        # Convert frontier to world frame for cross-robot repulsion
        fwx, fwy = odom_to_world(rid, fx, fy)
        
        repulsion = 0.0
        # Repel from other robot's current position
        dist_to_other = math.hypot(fwx - other_pose_w[0], fwy - other_pose_w[1])
        repulsion += 1.0 / (dist_to_other + 1.0)
        
        # Repel from other robot's goal
        if other_goal_w is not None:
            dist_to_other_goal = math.hypot(fwx - other_goal_w[0], fwy - other_goal_w[1])
            repulsion += 2.0 / (dist_to_other_goal + 1.0)
            
        return W_INFO * math.log1p(max(info, 0.0)) - W_DIST * dist - W_REPULSION * repulsion

    def _assign(self) -> None:
        """
        For each robot, pick the best frontier
        from its OWN list that is sufficiently far (in world frame) from
        the other robot's current goal. Continuously re-evaluates.
        """
        for rid in ('robot_1', 'robot_2'):
            my_frontiers = self._frontiers[rid]
            my_pose = self._poses[rid]
            
            self.get_logger().info(f"[coord debug] Evaluating {rid}: frontiers={len(my_frontiers)} pose={my_pose}")
            
            if not my_frontiers:
                continue

            other = 'robot_2' if rid == 'robot_1' else 'robot_1'
            other_goal_w: tuple[float, float] | None = None
            if self._goals[other] is not None:
                gx, gy = self._goals[other]
                other_goal_w = odom_to_world(other, gx, gy)
                
            other_pose = self._poses[other]
            other_pose_w = odom_to_world(other, other_pose[0], other_pose[1])

            # score and sort
            scored = sorted(
                [(-self._score(rid, fx, fy, info, other_goal_w, other_pose_w), fx, fy)
                 for fx, fy, info in my_frontiers]
            )

            # assign highest scoring frontier (soft penalty handles separation naturally)
            _, fx, fy = scored[0]
            self._goals[rid] = (fx, fy)
            self._publish(rid, fx, fy)
            self.get_logger().info(f'[coord] {rid} → ({fx:.2f},{fy:.2f})')

    def _publish(self, rid: str, fx: float, fy: float) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{rid}/odom'   # position is in robot's OWN odom frame
        msg.pose.position.x = fx
        msg.pose.position.y = fy
        msg.pose.orientation.w = 1.0
        self._pubs[rid].publish(msg)


# ─── entry point ──────────────────────────────────────────────────────────────

def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoordinationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
