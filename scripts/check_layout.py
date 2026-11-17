#!/usr/bin/env python3
"""Sanity-check config/layout.yaml without starting Gazebo.

Checks (2D, top view):
  1. the robot start pose is free,
  2. every gauge view pose is free AND reachable from the start (blocked gauges should be NOT reachable),
  3. every worker path stays clear of obstacles,
  4. prints how much of the free space is connected to the start.

Usage:  python3 scripts/check_layout.py
"""
import math
import os
import sys
from collections import deque

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = 0.05


def load():
    with open(os.path.join(PKG, "config", "layout.yaml")) as fh:
        return yaml.safe_load(fh)


def obstacles(layout):
    """Return list of ('rect', cx, cy, hx, hy, yaw) / ('circle', cx, cy, r)."""
    obs = []
    t = layout["wall_thickness"]
    for w in layout["walls"]:
        dx, dy = w["x2"] - w["x1"], w["y2"] - w["y1"]
        length = math.hypot(dx, dy) + t
        obs.append(("rect", (w["x1"] + w["x2"]) / 2, (w["y1"] + w["y2"]) / 2,
                    length / 2, t / 2, math.atan2(dy, dx)))
    for b in layout["boxes"]:
        obs.append(("rect", b["x"], b["y"], b["sx"] / 2, b["sy"] / 2, 0.0))
    for c in layout["cylinders"]:
        obs.append(("circle", c["x"], c["y"], c["r"]))
    return obs


def hit(obs, x, y, margin):
    for o in obs:
        if o[0] == "circle":
            if math.hypot(x - o[1], y - o[2]) <= o[3] + margin:
                return True
        else:
            _, cx, cy, hx, hy, yaw = o
            dx, dy = x - cx, y - cy
            lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
            ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
            ex = max(abs(lx) - hx, 0.0)
            ey = max(abs(ly) - hy, 0.0)
            if math.hypot(ex, ey) <= margin:
                return True
    return False


def main():
    layout = load()
    obs = obstacles(layout)
    margin = layout["robot"]["inflate_radius"]
    xs = [w[k] for w in layout["walls"] for k in ("x1", "x2")]
    ys = [w[k] for w in layout["walls"] for k in ("y1", "y2")]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    nx, ny = int((x1 - x0) / RES) + 1, int((y1 - y0) / RES) + 1

    free = [[not hit(obs, x0 + i * RES, y0 + j * RES, margin) for j in range(ny)] for i in range(nx)]

    def cell(x, y):
        return int(round((x - x0) / RES)), int(round((y - y0) / RES))

    ok = True
    s = layout["robot"]["start"]
    si, sj = cell(s["x"], s["y"])
    if not free[si][sj]:
        print("FAIL  robot start pose is not free")
        return 1

    seen = [[False] * ny for _ in range(nx)]
    seen[si][sj] = True
    dq = deque([(si, sj)])
    while dq:
        i, j = dq.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < nx and 0 <= b < ny and free[a][b] and not seen[a][b]:
                seen[a][b] = True
                dq.append((a, b))
    total_free = sum(sum(1 for v in col if v) for col in free)
    reach = sum(sum(1 for v in col if v) for col in seen)
    print(f"free space reachable from start: {reach}/{total_free} cells ({100.0 * reach / total_free:.1f}%)")

    vd = layout["view_distance"]
    for g in layout["gauges"]:
        f = math.radians(g["facing"])
        vx, vy = g["x"] + math.cos(f) * vd, g["y"] + math.sin(f) * vd
        i, j = cell(vx, vy)
        inside = 0 <= i < nx and 0 <= j < ny
        is_free = inside and free[i][j]
        reachable = is_free and seen[i][j]
        blocked = bool(g.get("blocked", False))
        if blocked:
            status = "OK  " if not reachable else "WARN"
            msg = "blocked gauge: view pose is NOT reachable (as intended)" if not reachable else \
                  "marked blocked but the view pose IS reachable - move the occluder"
            ok = ok and not reachable
        else:
            status = "OK  " if reachable else "FAIL"
            msg = "view pose reachable" if reachable else \
                  ("view pose is inside an obstacle margin" if not is_free else "view pose free but not connected to start")
            ok = ok and reachable
        print(f"{status}  {g['id']}  view=({vx:.2f},{vy:.2f})  {msg}")

    for w in layout["workers"]:
        bad = False
        for (ax, ay), (bx, by) in zip(w["path"][:-1], w["path"][1:]):
            n = max(2, int(math.hypot(bx - ax, by - ay) / 0.1))
            for k in range(n + 1):
                px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
                if hit(obs, px, py, 0.22 + 0.05):
                    bad = True
        print(f"{'FAIL' if bad else 'OK  '}  {w['name']} path {'touches an obstacle' if bad else 'is clear'}")
        ok = ok and not bad


    # pipes are visual only: they must not cross the lidar plane (0.19 m) and nothing below 1.5 m may float in free space
    for pipe in layout.get("pipes", []):
        bad = []
        for (x, y, z) in pipe["points"]:
            if z < 0.5:
                bad.append(f"({x},{y},{z}) lower than 0.5 m")
            elif z < 1.5 and not hit(obs, x, y, 0.1):
                bad.append(f"({x},{y},{z}) below 1.5 m but not standing on equipment")
        print(f"{'FAIL' if bad else 'OK  '}  pipe {pipe['name']} " + ("; ".join(bad) if bad else "heights are safe"))
        ok = ok and not bad

    print("RESULT:", "ALL GOOD" if ok else "PROBLEMS FOUND - edit config/layout.yaml and re-run")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
