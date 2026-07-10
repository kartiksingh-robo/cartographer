#!/usr/bin/env python3
# Copyright 2024 RoboticsClub IITDh. Apache-2.0
"""
map_merger_node.py  –  SOI Cartographer Challenge
==================================================
Merges local occupancy grids from both robots into /global_map.

Alignment pipeline
------------------
1. Primary  – FFT 2-D cross-correlation of binary obstacle layers.
   Correct formula derivation:
     Feature at world pos W seen by robot_1 → img1 pixel (r1, c1)
     Same feature seen by robot_2           → img2 pixel (r2, c2)
     FFT correlation peak (pr, pc) means img2 shifted by (+pr, +pc) aligns to img1.
     World offset of robot_2 odom frame:
       spawn2_x = map1.origin.x + pc * res - map2.origin.x
       spawn2_y = map1.origin.y + pr * res - map2.origin.y
     The paint function adds world_offset to map's own origin, giving:
       world_x_of_map2_cell = map2.origin.x + world_offset2_x + col*res
                            = map2.origin.x + (map1.origin.x + pc*res - map2.origin.x) + col*res
                            = map1.origin.x + pc*res + col*res  ✓

2. Fallback – use known spawn offsets:
     robot_1 odom at world (0, 0), robot_2 odom at world (2, 0).
   This is always used until FFT confidence becomes high enough.

Output: /global_map [nav_msgs/OccupancyGrid] at 0.10 m/cell, frame_id="map"
"""
from __future__ import annotations

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import tf2_ros

# ─── tunables ─────────────────────────────────────────────────────────────────
MAP_RESOLUTION         = 0.10     # must match robot_controller.py
GLOBAL_MAP_SIDE        = 400      # cells  → 40 m × 40 m world canvas
GLOBAL_ORIGIN_X        = -20.0    # world x of canvas cell (0,0)
GLOBAL_ORIGIN_Y        = -20.0    # world y of canvas cell (0,0)

# Known spawn positions (world frame) – robot_X odom origin in world
SPAWN_X = {'robot_1': 0.0, 'robot_2': 2.0}
SPAWN_Y = {'robot_1': 0.0, 'robot_2': 0.0}

CORR_CONF_THRESH       = 6.0      # peak-to-mean ratio for FFT acceptance
MIN_OBSTACLES_FOR_FFT  = 20       # obstacle cells needed before FFT attempt
PUBLISH_RATE           = 1.0      # Hz

MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class MapMergerNode(Node):

    def __init__(self) -> None:
        super().__init__('map_merger_node')
        self.get_logger().info('MapMergerNode starting...')

        self._maps: dict[str, OccupancyGrid | None] = {
            'robot_1': None, 'robot_2': None}

        # Best FFT-derived world offset for robot_2 (cached when confident)
        self._fft_offset2: tuple[float, float] | None = None
        self._fft_confidence: float = 0.0

        for rid in ('robot_1', 'robot_2'):
            self.create_subscription(
                OccupancyGrid, f'/{rid}/local_map',
                lambda msg, r=rid: self._map_cb(msg, r),
                MAP_QOS)

        self._pub = self.create_publisher(
            OccupancyGrid, '/global_map', MAP_QOS)

        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self._last_pub_time = -100.0
        
        self.create_timer(0.02, self._tf_timer_cb)  # 50 Hz TF broadcast

    def _tf_timer_cb(self) -> None:
        off1_x, off1_y = SPAWN_X['robot_1'], SPAWN_Y['robot_1']
        off2_x, off2_y = SPAWN_X['robot_2'], SPAWN_Y['robot_2']
        if self._fft_offset2 is not None:
            off2_x, off2_y = self._fft_offset2

        now = self.get_clock().now().to_msg()
        for rid, off_x, off_y in [('robot_1', off1_x, off1_y), ('robot_2', off2_x, off2_y)]:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'global_map'
            t.child_frame_id = f'{rid}/odom'
            t.transform.translation.x = float(off_x)
            t.transform.translation.y = float(off_y)
            t.transform.translation.z = 0.0
            t.transform.rotation.w = 1.0
            self._tf_broadcaster.sendTransform(t)

    # ── callbacks ─────────────────────────────────────────────────────────────

    def _map_cb(self, msg: OccupancyGrid, rid: str) -> None:
        self._maps[rid] = msg
        
        # Event-driven publishing (throttle to 0.5 sim seconds)
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_pub_time > 0.5:
            self._publish()
            self._last_pub_time = now

    # ── helpers ───────────────────────────────────────────────────────────────

    @staticmethod
    def _to_numpy(grid: OccupancyGrid) -> np.ndarray:
        """OccupancyGrid → int8 numpy array (height × width)."""
        return np.array(grid.data, dtype=np.int8).reshape(
            (grid.info.height, grid.info.width))

    # ── FFT alignment ─────────────────────────────────────────────────────────

    def _fft_align(
        self, m1: OccupancyGrid, m2: OccupancyGrid
    ) -> tuple[float, float, float]:
        """
        Returns (world_offset2_x, world_offset2_y, confidence).
        world_offset2 is the world-frame position of robot_2's odom origin,
        derived from the FFT cross-correlation peak.
        """
        a1 = self._to_numpy(m1).astype(np.float32)
        a2 = self._to_numpy(m2).astype(np.float32)

        bin1 = (a1 == 100).astype(np.float32)
        bin2 = (a2 == 100).astype(np.float32)

        if bin1.sum() < MIN_OBSTACLES_FOR_FFT or bin2.sum() < MIN_OBSTACLES_FOR_FFT:
            return 0.0, 0.0, 0.0

        # Zero-pad both to same size
        h = max(bin1.shape[0], bin2.shape[0])
        w = max(bin1.shape[1], bin2.shape[1])
        p1 = np.zeros((h, w), np.float32)
        p2 = np.zeros((h, w), np.float32)
        p1[:bin1.shape[0], :bin1.shape[1]] = bin1
        p2[:bin2.shape[0], :bin2.shape[1]] = bin2

        # FFT cross-correlation
        corr = np.fft.ifft2(np.fft.fft2(p1) * np.conj(np.fft.fft2(p2))).real

        # Peak location
        pr, pc = np.unravel_index(np.argmax(corr), corr.shape)

        # Wrap-around → signed shift
        if pr > h // 2:
            pr -= h
        if pc > w // 2:
            pc -= w

        confidence = corr[int(pr % h), int(pc % w)] / (np.mean(np.abs(corr)) + 1e-9)

        # Convert pixel shift to world offset of robot_2's odom origin.
        # Derivation (see module docstring):
        #   spawn2_x = map1.origin.x + pc * res - map2.origin.x
        res = m1.info.resolution
        ox1 = m1.info.origin.position.x
        oy1 = m1.info.origin.position.y
        ox2 = m2.info.origin.position.x
        oy2 = m2.info.origin.position.y

        spawn2_x = ox1 + pc * res - ox2
        spawn2_y = oy1 + pr * res - oy2

        return spawn2_x, spawn2_y, float(confidence)

    # ── painting ──────────────────────────────────────────────────────────────

    def _paint(
        self,
        canvas: np.ndarray,
        local_map: OccupancyGrid,
        world_offset_x: float,
        world_offset_y: float,
    ) -> None:
        """
        Paint a local OccupancyGrid onto the global canvas using vectorised numpy.
        world_offset is the world-frame position of the robot's odom origin.
        """
        local = self._to_numpy(local_map)
        res   = local_map.info.resolution
        lh, lw = local.shape

        # World position of the local map's (0,0) cell (bottom-left)
        ox = local_map.info.origin.position.x + world_offset_x
        oy = local_map.info.origin.position.y + world_offset_y

        # Destination pixel in the global canvas for the local map's (0,0)
        gc0 = int(round((ox - GLOBAL_ORIGIN_X) / MAP_RESOLUTION))
        gr0 = int(round((oy - GLOBAL_ORIGIN_Y) / MAP_RESOLUTION))

        if abs(res / MAP_RESOLUTION - 1.0) < 0.01:
            # Same resolution – direct copy with clipping
            gc1 = gc0 + lw
            gr1 = gr0 + lh

            lc0 = max(0, -gc0);      gc0c = max(0, gc0)
            lr0 = max(0, -gr0);      gr0c = max(0, gr0)
            gc1c = min(GLOBAL_MAP_SIDE, gc1)
            gr1c = min(GLOBAL_MAP_SIDE, gr1)
            lc1 = lc0 + (gc1c - gc0c)
            lr1 = lr0 + (gr1c - gr0c)

            if gr1c <= gr0c or gc1c <= gc0c:
                return

            src = local[lr0:lr1, lc0:lc1]
            dst = canvas[gr0c:gr1c, gc0c:gc1c]

            # Merge rule: occupied > free > unknown
            dst[dst == -1] = 0          # convert destination unknown → free (will be overwritten)
            occ_mask  = (src == 100)
            free_mask = (src == 0)
            unk_dst   = (canvas[gr0c:gr1c, gc0c:gc1c] == -1)

            # Reload dst (may have changed above)
            dst = canvas[gr0c:gr1c, gc0c:gc1c]
            # Reset our "unk→0" shortcut
            canvas[gr0c:gr1c, gc0c:gc1c] = np.where(unk_dst, -1, dst)

            # Now apply proper merge
            dst2 = canvas[gr0c:gr1c, gc0c:gc1c]
            result = dst2.copy()
            result[(dst2 == -1) & free_mask] = 0
            result[(dst2 != 100) & occ_mask] = 100
            result[(dst2 == -1) & (src == -1)] = -1
            canvas[gr0c:gr1c, gc0c:gc1c] = result
        else:
            # Different resolution – cell-by-cell fallback (slow, rarely triggered)
            n = GLOBAL_MAP_SIDE
            for lr in range(lh):
                for lc in range(lw):
                    val = local[lr, lc]
                    if val == -1:
                        continue
                    wx = ox + (lc + 0.5) * res
                    wy = oy + (lr + 0.5) * res
                    gc = int((wx - GLOBAL_ORIGIN_X) / MAP_RESOLUTION)
                    gr = int((wy - GLOBAL_ORIGIN_Y) / MAP_RESOLUTION)
                    if 0 <= gr < n and 0 <= gc < n:
                        cur = canvas[gr, gc]
                        if cur == -1 or (val == 100):
                            canvas[gr, gc] = val

    # ── main publish loop ─────────────────────────────────────────────────────

    def _publish(self) -> None:
        m1 = self._maps['robot_1']
        m2 = self._maps['robot_2']

        if m1 is None and m2 is None:
            return

        canvas = np.full((GLOBAL_MAP_SIDE, GLOBAL_MAP_SIDE), -1, dtype=np.int8)

        # Robot_1 odom = world frame (spawn at 0,0)
        off1_x, off1_y = SPAWN_X['robot_1'], SPAWN_Y['robot_1']

        # Robot_2 odom offset: try FFT, else known spawn
        off2_x, off2_y = SPAWN_X['robot_2'], SPAWN_Y['robot_2']

        if m1 is not None and m2 is not None:
            try:
                sx2, sy2, conf = self._fft_align(m1, m2)
                self._fft_confidence = conf
                if conf >= CORR_CONF_THRESH:
                    off2_x, off2_y = sx2, sy2
                    self._fft_offset2 = (sx2, sy2)
                    self.get_logger().debug(
                        f'FFT alignment: offset2=({sx2:.2f},{sy2:.2f}) conf={conf:.1f}')
                elif self._fft_offset2 is not None:
                    # use last good FFT estimate
                    off2_x, off2_y = self._fft_offset2
            except Exception as e:
                self.get_logger().warn(f'FFT alignment error: {e}')

        if m1 is not None:
            self._paint(canvas, m1, off1_x, off1_y)
        if m2 is not None:
            self._paint(canvas, m2, off2_x, off2_y)

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'global_map'
        msg.info.resolution = MAP_RESOLUTION
        msg.info.width  = GLOBAL_MAP_SIDE
        msg.info.height = GLOBAL_MAP_SIDE
        msg.info.origin.position.x = GLOBAL_ORIGIN_X
        msg.info.origin.position.y = GLOBAL_ORIGIN_Y
        msg.info.origin.orientation.w = 1.0
        msg.data = canvas.flatten().tolist()
        self._pub.publish(msg)


# ─── entry point ──────────────────────────────────────────────────────────────

def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapMergerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
