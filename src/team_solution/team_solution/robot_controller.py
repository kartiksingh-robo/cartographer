#!/usr/bin/env python3
# Copyright 2024 RoboticsClub IITDh. Apache-2.0
"""
robot_controller.py  –  Low-Latency Event-Driven Architecture
=============================================================
Features:
- Event-Driven Planner (Interruptible Theta*)
- Persistent Inflation Layer (Zero-latency map updates)
- Lock-Free / Double Buffered Mapping
- 50Hz Asynchronous Control Loop
- Atomic Path Swapping
"""
from __future__ import annotations

import math
import numpy as np
import cv2
import heapq
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Twist, Pose, PoseArray, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

# ─── Constants ────────────────────────────────────────────────────────────────
MAP_RESOLUTION   = 0.10
MAP_INIT_SIZE    = 200
MAP_MAX_SIZE     = 800
MAP_EXPAND_STEP  = 100

SCAN_RANGE_MIN   = 0.55
SCAN_RANGE_MAX   = 8.00

V_MAX            = 0.45
V_MIN            = 0.10
OMEGA_MAX        = 1.50
KP_ANG           = 2.00
LOOKAHEAD_DIST   = 0.50
GOAL_REACHED     = 0.25

ROBOT_RADIUS     = 0.35
INFLATION_CELLS  = int(math.ceil(ROBOT_RADIUS / MAP_RESOLUTION))

STUCK_TIMEOUT    = 5.0
CONTROL_RATE     = 50.0   # Hz (every 0.02s)

MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

def normalise_angle(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi

class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        self.robot_id = self.get_namespace().strip('/') or 'robot'
        
        # ── Map State (Double Buffered / Lock Protected) ──
        self._map_lock = threading.Lock()
        self._map_size = MAP_INIT_SIZE
        self._origin_x = - (self._map_size * MAP_RESOLUTION) / 2.0
        self._origin_y = - (self._map_size * MAP_RESOLUTION) / 2.0
        self._grid = np.full((self._map_size, self._map_size), -1, dtype=np.int8)
        self._inflated_grid = np.zeros((self._map_size, self._map_size), dtype=np.uint8)
        
        # ── Robot State ──
        self._x = self._y = self._yaw = 0.0
        self._odom_ok = False
        self._last_moved_pos = (0.0, 0.0, 0.0)
        self._last_moved_time = 0.0
        
        # ── Navigation State ──
        self._path_lock = threading.Lock()
        self._goal = None
        self._path = []
        
        # ── Event-Driven Concurrency ──
        self._new_goal_event = threading.Event()
        self._cancel_plan_event = threading.Event()
        self._map_updated_event = threading.Event()
        self._planning_active = False
        
        # ── ROS Interfaces ──
        self._sub_odom = self.create_subscription(Odometry, 'odom', self._odom_callback, 10)
        self._sub_scan = self.create_subscription(LaserScan, 'scan', self._scan_callback, QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1))
        self._sub_assigned = self.create_subscription(PoseStamped, 'assigned_frontier', self._assigned_callback, 10)
        
        self._pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self._pub_map = self.create_publisher(OccupancyGrid, 'local_map', MAP_QOS)
        self._pub_frontiers_pa = self.create_publisher(PoseArray, 'frontiers_pa', 10)
        self._pub_pose = self.create_publisher(PoseWithCovarianceStamped, 'pose_estimate', 10)
        
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self._last_map_pub_time = 0.0
        
        # ── Threads & Timers ──
        self._frontier_thread = threading.Thread(target=self._frontier_worker, daemon=True)
        self._planner_thread = threading.Thread(target=self._planner_worker, daemon=True)
        
        self._frontier_thread.start()
        self._planner_thread.start()
        
        self.create_timer(1.0 / CONTROL_RATE, self._control_loop)
        self.get_logger().info(f"[{self.robot_id}] Event-Driven Architecture Started.")

    def _w2c(self, x: float, y: float, ox: float, oy: float) -> tuple[int, int]:
        c = int((x - ox) / MAP_RESOLUTION)
        r = int((y - oy) / MAP_RESOLUTION)
        return r, c

    def _c2w(self, r: int, c: int, ox: float, oy: float) -> tuple[float, float]:
        x = ox + (c + 0.5) * MAP_RESOLUTION
        y = oy + (r + 0.5) * MAP_RESOLUTION
        return x, y

    def _odom_callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._x = p.x
        self._y = p.y
        self._yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
        self._odom_ok = True
        
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = f'{self.robot_id}/odom'
        pose_msg.pose.pose = msg.pose.pose
        self._pub_pose.publish(pose_msg)
        
        t = TransformStamped()
        t.header.stamp = pose_msg.header.stamp
        t.header.frame_id = f'{self.robot_id}/odom'
        t.child_frame_id = f'{self.robot_id}/base_link'
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation = q
        self._tf_broadcaster.sendTransform(t)

    # ─── Goal Debouncing & Interruption ──────────────────────────────────────
    def _assigned_callback(self, msg: PoseStamped) -> None:
        nx, ny = msg.pose.position.x, msg.pose.position.y
        if self._goal and math.hypot(self._goal[0] - nx, self._goal[1] - ny) < 0.4:
            return  # Debounce: Do not interrupt planner for identical goals
            
        self.get_logger().info('GOAL ASSIGNED')
        self.get_logger().info(f'[{self.robot_id}] New Target Assigned: ({nx:.2f}, {ny:.2f})')
        self._goal = (nx, ny)
        self._cancel_plan_event.set()  # Instantly abort any active planning
        self._new_goal_event.set()     # Wake the planner thread

    # ─── Fast Incremental Mapping ────────────────────────────────────────────
    def _scan_callback(self, msg: LaserScan) -> None:
        self.get_logger().info('SCAN RECEIVED')
        if not self._odom_ok: return
        rx, ry, ryaw = self._x, self._y, self._yaw
        
        pts_w, hits_w = [], []
        max_d = 0.0
        
        for i, d in enumerate(msg.ranges):
            if not math.isfinite(d) or d > SCAN_RANGE_MAX:
                d = SCAN_RANGE_MAX
                is_hit = False
            elif d < SCAN_RANGE_MIN:
                continue
            else:
                is_hit = True
                
            ang = normalise_angle(ryaw + msg.angle_min + i * msg.angle_increment)
            ex = rx + d * math.cos(ang)
            ey = ry + d * math.sin(ang)
            pts_w.append((ex, ey))
            if is_hit: hits_w.append((ex, ey))
            max_d = max(max_d, d)
            
        if not pts_w: return
        
        updated = False
        with self._map_lock:
            # 1. Expand map if necessary
            for ex, ey in [(rx - max_d, ry - max_d), (rx + max_d, ry + max_d)]:
                r, c = self._w2c(ex, ey, self._origin_x, self._origin_y)
                self._expand_if_needed(r, c)
                
            # 2. Rasterize free space
            rr, rc = self._w2c(rx, ry, self._origin_x, self._origin_y)
            poly = [[rc, rr]] 
            for ex, ey in pts_w:
                er, ec = self._w2c(ex, ey, self._origin_x, self._origin_y)
                poly.append([ec, er])
            poly_np = np.array([poly], dtype=np.int32)
            cv2.fillPoly(self._grid, poly_np, 0)
            
            # 3. Persistent Inflation Layer Updates
            new_hits = []
            for ex, ey in hits_w:
                er, ec = self._w2c(ex, ey, self._origin_x, self._origin_y)
                if 0 <= er < self._map_size and 0 <= ec < self._map_size:
                    if self._grid[er, ec] != 100:
                        self._grid[er, ec] = 100
                        new_hits.append((er, ec))
            
            # Fast bounded circle draw (O(R^2) per point instead of O(N^2) global dilate)
            if new_hits:
                for r, c in new_hits:
                    cv2.circle(self._inflated_grid, (c, r), INFLATION_CELLS, 100, -1)
            updated = True
            
        if updated:
            self._map_updated_event.set()

    def _expand_if_needed(self, r: int, c: int) -> None:
        n = self._map_size
        if 0 <= r < n and 0 <= c < n: return
        if n >= MAP_MAX_SIZE: return
        new_n = min(n + 2 * MAP_EXPAND_STEP, MAP_MAX_SIZE)
        pad = (new_n - n) // 2
        
        new_grid = np.full((new_n, new_n), -1, dtype=np.int8)
        new_grid[pad:pad+n, pad:pad+n] = self._grid
        self._grid = new_grid
        
        new_inflated = np.zeros((new_n, new_n), dtype=np.uint8)
        new_inflated[pad:pad+n, pad:pad+n] = self._inflated_grid
        self._inflated_grid = new_inflated
        
        self._origin_x -= pad * MAP_RESOLUTION
        self._origin_y -= pad * MAP_RESOLUTION
        self._map_size = new_n

    # ─── Event-Driven Workers ────────────────────────────────────────────────
    def _frontier_worker(self) -> None:
        while rclpy.ok():
            self._map_updated_event.wait(0.1) # Max 10Hz throttle
            self._map_updated_event.clear()
            
            if not self._odom_ok: continue
            
            # Double-buffer atomic snapshot
            with self._map_lock:
                grid = self._grid.copy()
                inflated = self._inflated_grid.copy()
                msize = self._map_size
                ox, oy = self._origin_x, self._origin_y
                
            # OpenCV operations are completely outside the lock!
            free = (grid == 0).astype(np.uint8)
            unknown = (grid == -1).astype(np.uint8)
            self.get_logger().info('MAP UPDATED')
            free_cells = int(np.sum(free))
            unknown_cells = int(np.sum(unknown))
            self.get_logger().info(f'FREE CELLS: {free_cells}')
            self.get_logger().info(f'UNKNOWN CELLS: {unknown_cells}')
            
            kernel = np.ones((3,3), np.uint8)
            free_dilated = cv2.dilate(free, kernel)
            frontiers_mask = cv2.bitwise_and(free_dilated, unknown)
            
            frontiers_before = int(np.sum(frontiers_mask))
            self.get_logger().info(f'FRONTIERS BEFORE FILTER: {frontiers_before}')
            
            frontiers_mask[inflated == 100] = 0
            
            frontiers_after = int(np.sum(frontiers_mask))
            self.get_logger().info(f'FRONTIERS AFTER FILTER: {frontiers_after}')
            
            pts = np.column_stack(np.where(frontiers_mask > 0))
            raw_frontiers = [self._c2w(r, c, ox, oy) for r, c in pts]
            clusters = self._cluster_frontiers(raw_frontiers)
            
            self.get_logger().info(f'POSEARRAY SIZE: {len(clusters)}')
            
            pa = PoseArray()
            pa.header.frame_id = f'{self.robot_id}/odom'
            pa.header.stamp = self.get_clock().now().to_msg()
            for fx, fy, info in clusters:
                p = Pose()
                p.position.x = float(fx)
                p.position.y = float(fy)
                p.position.z = float(info) 
                p.orientation.w = 1.0
                pa.poses.append(p)
            self._pub_frontiers_pa.publish(pa)
            
            now = time.time()
            if now - self._last_map_pub_time > 0.1:
                msg = OccupancyGrid()
                msg.header.stamp = pa.header.stamp
                msg.header.frame_id = pa.header.frame_id
                msg.info.resolution = MAP_RESOLUTION
                msg.info.width = msize
                msg.info.height = msize
                msg.info.origin.position.x = float(ox)
                msg.info.origin.position.y = float(oy)
                msg.info.origin.orientation.w = 1.0
                msg.data = grid.flatten().tolist()
                self._pub_map.publish(msg)
                self._last_map_pub_time = now

    def _cluster_frontiers(self, raw: list[tuple[float, float]]) -> list[tuple[float, float, float]]:
        if not raw: return []
        clusters = []
        used = [False] * len(raw)
        for i, (x1, y1) in enumerate(raw):
            if used[i]: continue
            used[i] = True
            cx, cy, count = x1, y1, 1
            for j in range(i+1, len(raw)):
                if not used[j]:
                    x2, y2 = raw[j]
                    if math.hypot(x1-x2, y1-y2) < 0.60:
                        cx += x2; cy += y2; count += 1
                        used[j] = True
            clusters.append((cx/count, cy/count, float(count)))
        return clusters

    def _planner_worker(self) -> None:
        while rclpy.ok():
            self._new_goal_event.wait()
            self._new_goal_event.clear()
            self._cancel_plan_event.clear()
            
            goal = self._goal
            if not goal: continue
            
            self._planning_active = True
            try:
                # 1. Atomic Map Snapshot
                with self._map_lock:
                    cspace = self._grid.copy()
                    inflated = self._inflated_grid.copy()
                    cspace[inflated == 100] = 100
                    msize = self._map_size
                    ox, oy = self._origin_x, self._origin_y
                    rx, ry = self._x, self._y
                    
                # 2. Heavy Theta* runs completely unlocked
                path = self._run_theta_star(rx, ry, goal, cspace, msize, ox, oy)
                
                self.get_logger().info('PLANNER STARTED')
                self.get_logger().info(f'PATH LENGTH: {len(path)}')
                
                # 3. Atomic Swapping
                if path and not self._cancel_plan_event.is_set():
                    with self._path_lock:
                        self._path = path
            except Exception as e:
                self.get_logger().error(f"Theta* Planner crashed: {e}")
            finally:
                self._planning_active = False

    def _line_of_sight(self, r1: int, c1: int, r2: int, c2: int, cspace: np.ndarray) -> bool:
        """Bresenham ray-cast to verify continuous free space between nodes."""
        r, c = r1, c1
        dr = abs(r2 - r1)
        dc = abs(c2 - c1)
        sr = 1 if r1 < r2 else -1
        sc = 1 if c1 < c2 else -1
        err = dr - dc
        while r != r2 or c != c2:
            if cspace[r, c] != 0: return False
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r += sr
            if e2 < dr:
                err += dr
                c += sc
        return cspace[r, c] == 0

    def _run_theta_star(self, rx: float, ry: float, goal_w: tuple[float, float], cspace: np.ndarray, msize: int, ox: float, oy: float) -> list[tuple[float, float]]:
        sr, sc = self._w2c(rx, ry, ox, oy)
        gr, gc = self._w2c(goal_w[0], goal_w[1], ox, oy)
        
        sr, sc = max(0, min(msize - 1, sr)), max(0, min(msize - 1, sc))
        gr, gc = max(0, min(msize - 1, gr)), max(0, min(msize - 1, gc))
        
        # Shift goal to guaranteed free space if needed
        if cspace[gr, gc] != 0:
            found = False
            for rad in range(1, 15):
                for dr in range(-rad, rad+1):
                    for dc in range(-rad, rad+1):
                        nr, nc = gr+dr, gc+dc
                        if 0 <= nr < msize and 0 <= nc < msize:
                            if cspace[nr, nc] == 0:
                                gr, gc = nr, nc
                                found = True
                                break
                    if found: break
                if found: break
            if not found: return []

        # Shift start to guaranteed free space if needed
        if cspace[sr, sc] != 0:
            found = False
            for rad in range(1, 15):
                for dr in range(-rad, rad+1):
                    for dc in range(-rad, rad+1):
                        nr, nc = sr+dr, sc+dc
                        if 0 <= nr < msize and 0 <= nc < msize:
                            if cspace[nr, nc] == 0:
                                sr, sc = nr, nc
                                found = True
                                break
                    if found: break
                if found: break
            if not found: return []

        open_set = []
        heapq.heappush(open_set, (0, sr, sc))
        came_from = {}
        g_score = {(sr, sc): 0.0}
        
        iterations = 0
        while open_set:
            iterations += 1
            # Interruption check: Abort instantly if new goal assigned
            if iterations % 50 == 0 and self._cancel_plan_event.is_set():
                return []
                
            _, r, c = heapq.heappop(open_set)
            
            if r == gr and c == gc:
                path = []
                curr = (r, c)
                while curr in came_from:
                    path.append(self._c2w(curr[0], curr[1], ox, oy))
                    curr = came_from[curr]
                path.reverse()
                return path
                
            for dr, dc in [(-1,0), (1,0), (0,-1), (0,1), (-1,-1), (-1,1), (1,-1), (1,1)]:
                nr, nc = r+dr, c+dc
                if 0 <= nr < msize and 0 <= nc < msize:
                    if cspace[nr, nc] != 0: continue
                    
                    parent = came_from.get((r, c), (sr, sc))
                    # Theta* Any-Angle Logic
                    if self._line_of_sight(parent[0], parent[1], nr, nc, cspace):
                        cost = math.hypot(nr - parent[0], nc - parent[1])
                        tg = g_score[parent] + cost
                        p_node = parent
                    else:
                        cost = 1.414 if dr != 0 and dc != 0 else 1.0
                        tg = g_score[(r, c)] + cost
                        p_node = (r, c)
                        
                    if tg < g_score.get((nr, nc), float('inf')):
                        came_from[(nr, nc)] = p_node
                        g_score[(nr, nc)] = tg
                        f = tg + math.hypot(nr-gr, nc-gc)
                        heapq.heappush(open_set, (f, nr, nc))
        return []

    # ─── High-Frequency Control Loop (50Hz) ──────────────────────────────────
    def _control_loop(self) -> None:
        if not self._odom_ok: return
        cmd = Twist()
        now = self.get_clock().now().nanoseconds / 1e9
        
        if self._last_moved_time == 0.0:
            self._last_moved_time = now
            self._last_moved_pos = (self._x, self._y, self._yaw)

        # ── Stuck detection ──
        m_xy = math.hypot(self._x - self._last_moved_pos[0], self._y - self._last_moved_pos[1])
        m_yaw = abs(normalise_angle(self._yaw - self._last_moved_pos[2]))
        
        if m_xy > 0.05 or m_yaw > 0.15:
            self._last_moved_pos = (self._x, self._y, self._yaw)
            self._last_moved_time = now
        elif now - self._last_moved_time > STUCK_TIMEOUT and self._goal:
            self.get_logger().warn(f'[{self.robot_id}] Stuck. Executing recovery spin.')
            self._goal = None
            with self._path_lock:
                self._path = []
            self._last_moved_time = now
            self._cancel_plan_event.set()
            cmd.angular.z = OMEGA_MAX
            self._pub_cmd.publish(cmd)
            return

        with self._path_lock:
            local_path = list(self._path)

        if not local_path:
            self._pub_cmd.publish(cmd)
            return

        dist_to_goal = math.hypot(self._goal[0] - self._x, self._goal[1] - self._y) if self._goal else float('inf')
        if dist_to_goal < GOAL_REACHED:
            self._goal = None
            with self._path_lock:
                self._path = []
            self._pub_cmd.publish(cmd)
            return

        min_d, c_idx = float('inf'), 0
        for i, (wx, wy) in enumerate(local_path):
            d = math.hypot(wx - self._x, wy - self._y)
            if d < min_d:
                min_d = d
                c_idx = i
                
        target = local_path[-1]
        for i in range(c_idx, len(local_path)):
            wx, wy = local_path[i]
            if math.hypot(wx - self._x, wy - self._y) >= LOOKAHEAD_DIST:
                target = (wx, wy)
                break
                
        # ── Dynamic Replanning (Event-Driven) ──
        with self._map_lock:
            tr, tc = self._w2c(target[0], target[1], self._origin_x, self._origin_y)
            if 0 <= tr < self._map_size and 0 <= tc < self._map_size:
                if self._inflated_grid[tr, tc] == 100 or self._grid[tr, tc] == -1:
                    # Target blocked by new obstacle or unknown! Trigger replan!
                    if not self._planning_active and self._goal:
                        self._new_goal_event.set()
                        
        tx, ty = target
        err = normalise_angle(math.atan2(ty - self._y, tx - self._x) - self._yaw)
        
        omega = max(-OMEGA_MAX, min(OMEGA_MAX, KP_ANG * err))
        if abs(err) > math.pi / 4.0:
            v = 0.0
        else:
            v = max(V_MIN, V_MAX * math.exp(-3.0 * abs(err)))
            
        cmd.linear.x = float(v)
        cmd.angular.z = float(omega)
        
        self.get_logger().info(f'LOOKAHEAD: {target}')
        self.get_logger().info(f'CMD_VEL: v={v:.2f}, w={omega:.2f}')
        
        self._pub_cmd.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
