#!/usr/bin/env python3
"""Drive the scripted workers back and forth along their paths (open loop, repeatable).

Reads config/layout.yaml (parameter `layout_file`). For every worker it publishes
geometry_msgs/Twist on /<name>/cmd_vel at 20 Hz. The bridge forwards that to Gazebo's
VelocityControl plugin on the worker model.

Schedule per worker: walk path[0] -> path[1] -> ... -> path[-1], pause, walk back, pause, repeat.
Time comes from the (simulation) clock, so the motion is identical on every run.
"""
import math

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Schedule:
    def __init__(self, path, speed, pause_s):
        pts = [tuple(p) for p in path]
        legs = list(zip(pts[:-1], pts[1:]))
        legs += [(b, a) for (a, b) in reversed(legs)]      # way back
        self.segments = []                                 # (duration, vx, vy)
        n = len(pts) - 1
        for k, (a, b) in enumerate(legs):
            dx, dy = b[0] - a[0], b[1] - a[1]
            d = math.hypot(dx, dy)
            dur = d / speed if speed > 0 else 0.0
            self.segments.append((dur, speed * dx / d, speed * dy / d))
            if k == n - 1 or k == 2 * n - 1:               # pause at each end
                self.segments.append((pause_s, 0.0, 0.0))
        self.cycle = sum(s[0] for s in self.segments)

    def velocity(self, t):
        if self.cycle <= 0.0:
            return 0.0, 0.0
        t = t % self.cycle
        for dur, vx, vy in self.segments:
            if t < dur:
                return vx, vy
            t -= dur
        return 0.0, 0.0


class WorkerMover(Node):
    def __init__(self):
        super().__init__("worker_mover")
        self.declare_parameter("layout_file", "")
        path = self.get_parameter("layout_file").value
        with open(path) as fh:
            layout = yaml.safe_load(fh)
        self.workers = []
        for w in layout.get("workers", []):
            pub = self.create_publisher(Twist, f"/{w['name']}/cmd_vel", 10)
            sched = Schedule(w["path"], w["speed"], w.get("pause_s", 0.0))
            self.workers.append((w["name"], pub, sched))
            self.get_logger().info(f"{w['name']}: cycle {sched.cycle:.1f} s")
        self.t0 = None
        self.create_timer(0.05, self.tick)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        for _, pub, sched in self.workers:
            vx, vy = sched.velocity(t)
            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            pub.publish(msg)


def main():
    rclpy.init()
    node = WorkerMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
