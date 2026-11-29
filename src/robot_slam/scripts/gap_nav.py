#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# gap_nav.py — 窄口感知路由模块 (纯算法, 仅依赖 numpy, 无 ROS)
#
# 语义: 规划一条"尽量绕开窄口"的路线。
#   - 通道宽度 passage(格) = min( 东西向净宽, 南北向净宽 )
#       "净宽" = 该格沿该轴向、两侧到最近障碍的距离之和 (封顶 cap_m)
#       关键性质: 被"两侧夹住"的空间才算窄; 贴单面墙的开阔区不算窄口。
#       0.40m 窄道内部 → 0.40; 贴在墙边但另一侧开阔 → 很宽。
#   - plan() 两轮搜索:
#       ① 严格轮: 只允许 passage ≥ hard 的格 (起/终点"口袋"内豁免)
#                 → 只要存在"全程宽敞"的路线, 一定找到它 (最短宽路)
#       ② 放宽轮: 允许任何可通行格, 但越窄代价越高 (~ (hard/p)^2)
#                 → "万不得已"时选出"最不窄"的路线
#   - 因此: 有宽路必绕; 所有路都含窄口时才穿窄道。
#
# 坐标系: 行 0 = 图像顶 = 最大 y (PGM/OccupancyGrid 翻转后一致)。

import heapq
import math
import numpy as np

_NEG_INF = -1


def _runlen(bad, axis):
    """沿 axis 正方向回看: 每格到"上一个 bad 格"的格距 (bad 格自身 = 0)。"""
    n = bad.shape[axis]
    shape = [1, 1]
    shape[axis] = n
    idx = np.arange(n, dtype=np.float32).reshape(shape)
    pos = np.where(bad, idx, np.float32(_NEG_INF))
    last = np.maximum.accumulate(pos, axis=axis)
    return np.where(bad, np.float32(0), idx - last)


def fields_from_costmap(data, width, height, resolution, blocked_cost=50,
                        unknown_as_blocked=True, cap_m=6.0):
    """OccupancyGrid → (blocked, passage)。

    blocked: bool 2D (row0=top, 最大 y);
    passage: float32 2D (米) = min(东西向净宽, 南北向净宽), 封顶 cap_m。
    """
    try:
        arr = np.frombuffer(data, dtype=np.int8)
    except Exception:
        arr = np.asarray(data, dtype=np.int8)
    arr = arr.reshape(height, width)[::-1, :]
    blocked = arr >= blocked_cost
    if unknown_as_blocked:
        blocked = blocked | (arr < 0)
    res = float(resolution)
    dl = _runlen(blocked, 1)                             # 向左(西)
    dr = _runlen(blocked[:, ::-1], 1)[:, ::-1]           # 向右(东)
    du = _runlen(blocked, 0)                             # 向上(北)
    dd = _runlen(blocked[::-1, :], 0)[::-1, :]           # 向下(南)
    cap_cells = np.float32(cap_m / res)
    run_x = np.minimum(dl + dr - 1.0, cap_cells)
    run_y = np.minimum(du + dd - 1.0, cap_cells)
    passage = np.minimum(run_x, run_y) * np.float32(res)
    passage[blocked] = 0.0
    return blocked, passage.astype(np.float32)


def dilate(blocked, cells):
    """障碍图方形膨胀 cells 格 (搜索图的安全余量)。"""
    if cells <= 0:
        return blocked.astype(bool).copy()
    src = blocked.astype(bool)
    b = src.copy()
    for s in range(1, int(cells) + 1):
        b[s:, :] |= src[:-s, :]
        b[:-s, :] |= src[s:, :]
        b[:, s:] |= src[:, :-s]
        b[:, :-s] |= src[:, s:]
    return b


def _dp_simplify(pts, tol):
    """Douglas-Peucker 折线简化 (迭代版)。"""
    if len(pts) <= 2:
        return list(pts)
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i0, i1 = stack.pop()
        if i1 <= i0 + 1:
            continue
        x0, y0 = pts[i0]
        x1, y1 = pts[i1]
        dx, dy = x1 - x0, y1 - y0
        seg = math.hypot(dx, dy)
        dmax, imax = -1.0, -1
        for i in range(i0 + 1, i1):
            px, py = pts[i]
            if seg < 1e-9:
                d = math.hypot(px - x0, py - y0)
            else:
                d = abs(dy * px - dx * py + x1 * y0 - y1 * x0) / seg
            if d > dmax:
                dmax, imax = d, i
        if dmax > tol and imax > 0:
            keep[imax] = True
            stack.append((i0, imax))
            stack.append((imax, i1))
    return [p for p, k in zip(pts, keep) if k]


class GapRouter(object):
    def __init__(self, blocked, passage, resolution, origin_x, origin_y,
                 penalty_weight=5.0, soft_floor_fraction=0.5):
        self.blocked = blocked                 # 搜索图 (已膨胀)
        self.passage = passage                 # 通道宽度场 (按原始障碍评估)
        self.h, self.w = blocked.shape
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.penalty_weight = float(penalty_weight)
        self.soft_floor_fraction = float(soft_floor_fraction)
        self.last_tier = 0                     # 上次 plan 命中的轮次 (1=宽路, 2=万不得已)

    # ---------- 坐标 ----------
    def to_grid(self, x, y):
        col = int(round((x - self.ox) / self.res))
        row = self.h - 1 - int(round((y - self.oy) / self.res))
        return row, col

    def to_world(self, row, col):
        return (self.ox + col * self.res,
                self.oy + (self.h - 1 - row) * self.res)

    def in_bounds(self, r, c):
        return 0 <= r < self.h and 0 <= c < self.w

    def width_at_xy(self, x, y):
        r, c = self.to_grid(x, y)
        if not self.in_bounds(r, c):
            return 0.0
        return float(self.passage[r, c])

    # ---------- 路径宽度评估 ----------
    def path_min_width(self, pts, stride=0.04, exclude_pts=None):
        """折线路径沿途的最窄通道宽度 (m), 按 stride 米插值采样。

        exclude_pts: [(x,y,r), ...] 排除距这些点 r 内的采样
        (起终点"口袋"不是路线问题, 不参与比较)。
        """
        if not pts:
            return 0.0
        if len(pts) == 1:
            seq = [pts[0]]
        else:
            seq = []
            step = max(self.res, stride)
            for i in range(len(pts) - 1):
                x0, y0 = pts[i]
                x1, y1 = pts[i + 1]
                d = math.hypot(x1 - x0, y1 - y0)
                n = max(1, int(d / step))
                for k in range(n):
                    t = float(k) / n
                    seq.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
            seq.append(pts[-1])
        mw = float('inf')
        for (x, y) in seq:
            if exclude_pts:
                skip = False
                for (ex, ey, er) in exclude_pts:
                    dx = x - ex
                    dy = y - ey
                    if dx * dx + dy * dy < er * er:
                        skip = True
                        break
                if skip:
                    continue
            r, c = self.to_grid(x, y)
            if self.in_bounds(r, c):
                w = float(self.passage[r, c])
                if w < mw:
                    mw = w
        return 0.0 if mw == float('inf') else mw

    # ---------- 搜索 ----------
    def _soft_cost(self, r, c, hard):
        """放宽轮的单步代价: 越窄越贵 (连续单调)。hard/p 的平方 × 权重。"""
        p = float(self.passage[r, c])
        floor = max(0.10, hard * self.soft_floor_fraction)
        if p < floor:
            p = floor
        return 1.0 + self.penalty_weight * (hard * hard) / (p * p)

    def _nearest_free(self, r, c, max_ring):
        """(r,c) 若被膨胀图占据, 向外环找最近的可通行格。找不到返回 None。"""
        if self.in_bounds(r, c) and not self.blocked[r, c]:
            return (r, c)
        for ring in range(1, max_ring + 1):
            best = None
            for dr in range(-ring, ring + 1):
                for dc in range(-ring, ring + 1):
                    if max(abs(dr), abs(dc)) != ring:
                        continue
                    nr, nc = r + dr, c + dc
                    if not self.in_bounds(nr, nc) or self.blocked[nr, nc]:
                        continue
                    d2 = dr * dr + dc * dc
                    if best is None or d2 < best[0]:
                        best = (d2, nr, nc)
            if best is not None:
                return (best[1], best[2])
        return None

    def plan(self, start_xy, goal_xy, hard, pocket_r=0.50, max_nodes=400000):
        """两轮 A*。返回 (route_xy, dense_xy) 或 None。

        route_xy: 简化后的途经点 (执行用); dense_xy: 全程逐格点 (宽度评估用)。
        """
        sr, sc = self.to_grid(start_xy[0], start_xy[1])
        gr, gc = self.to_grid(goal_xy[0], goal_xy[1])
        if not (self.in_bounds(sr, sc) and self.in_bounds(gr, gc)):
            return None
        s2 = self._nearest_free(sr, sc, max(1, int(0.60 / self.res)))
        g2 = self._nearest_free(gr, gc, max(1, int(0.30 / self.res)))
        if s2 is None or g2 is None:
            return None
        sr, sc = s2
        gr, gc = g2
        pr = int(pocket_r / self.res)
        pr2 = pr * pr

        def in_pocket(r, c):
            dr = r - sr
            dc = c - sc
            if dr * dr + dc * dc <= pr2:
                return True
            dr = r - gr
            dc = c - gc
            return dr * dr + dc * dc <= pr2

        DIRS = ((0, 1, 1.0), (0, -1, 1.0), (1, 0, 1.0), (-1, 0, 1.0),
                (1, 1, 1.41421356), (1, -1, 1.41421356),
                (-1, 1, 1.41421356), (-1, -1, 1.41421356))

        def search(strict):
            def heur(r, c):
                dr = abs(r - gr)
                dc = abs(c - gc)
                return (max(dr, dc) + 0.41421356 * min(dr, dc)) * self.res
            dist = {(sr, sc): 0.0}
            prev = {}
            pq = [(heur(sr, sc), 0.0, sr, sc)]
            nodes = 0
            while pq:
                f, d, r, c = heapq.heappop(pq)
                if d > dist.get((r, c), float('inf')) + 1e-9:
                    continue
                if r == gr and c == gc:
                    path = []
                    cur = (r, c)
                    while cur != (sr, sc):
                        path.append(cur)
                        cur = prev[cur]
                    path.append((sr, sc))
                    path.reverse()
                    return path
                nodes += 1
                if nodes > max_nodes:
                    return None
                for dr, dc, step in DIRS:
                    nr, nc = r + dr, c + dc
                    if not self.in_bounds(nr, nc) or self.blocked[nr, nc]:
                        continue
                    if dr != 0 and dc != 0:
                        if self.blocked[r + dr, c] or self.blocked[r, c + dc]:
                            continue
                    if strict:
                        if self.passage[nr, nc] < hard and not in_pocket(nr, nc):
                            continue
                        scost = 1.0
                    else:
                        scost = self._soft_cost(nr, nc, hard)
                    nd = d + step * scost * self.res
                    key = (nr, nc)
                    if nd < dist.get(key, float('inf')) - 1e-9:
                        dist[key] = nd
                        prev[key] = (r, c)
                        heapq.heappush(pq, (nd + heur(nr, nc), nd, nr, nc))
            return None

        path = search(True)
        self.last_tier = 1
        if path is None:
            path = search(False)
            self.last_tier = 2
        if path is None:
            self.last_tier = 0
            return None
        dense = [self.to_world(r, c) for (r, c) in path]
        sparse = _dp_simplify(dense, tol=0.08)
        if len(sparse) < 2:
            sparse = [dense[0], dense[-1]]
        return sparse, dense
