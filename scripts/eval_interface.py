#!/usr/bin/env python3
"""Evaluation interface of the simulation: ground truth + collision log.

Publishes (all in the world frame, which equals the map frame if SLAM starts at the robot start pose):
  /ground_truth/robot_pose     geometry_msgs/PoseStamped   true robot pose
  /ground_truth/worker1_pose   geometry_msgs/PoseStamped   true worker poses
  /ground_truth/worker2_pose
  /eval/min_worker_distance    std_msgs/Float32            centre-to-centre distance robot <-> nearest worker [m]
  /eval/collision_count        std_msgs/Int32              number of collision EVENTS so far (latched)

Also appends every collision event to  <log_dir>/collisions.csv  (default ~/gauge_eval/collisions.csv).
Restarting the simulation resets the count. Evaluation maths (reading error, success rate, ...) is NOT done here:
this node only provides the true values.
"""
import csv
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Float32, Int32
from tf2_msgs.msg import TFMessage

from eval_logic import CollisionCounter, pick_transform, yaw_from_quaternion

MODELS = ["robot", "worker1", "worker2"]


class EvalInterface(Node):
    def __init__(self):
        super().__init__("eval_interface")
        self.declare_parameter("log_dir", "~/gauge_eval")
        self.declare_parameter("event_gap_s", 1.0)

        self.counter = CollisionCounter(self.get_parameter("event_gap_s").value)
        self.positions = {}          # model -> (x, y)
        self.robot_pose = None       # (x, y, yaw)

        self.pose_pubs = {}
        for m in MODELS:
            self.pose_pubs[m] = self.create_publisher(PoseStamped, f"/ground_truth/{m}_pose", 10)
            self.create_subscription(TFMessage, f"/model/{m}/pose",
                                     lambda msg, m=m: self.on_pose(m, msg), 10)
        self.dist_pub = self.create_publisher(Float32, "/eval/min_worker_distance", 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.count_pub = self.create_publisher(Int32, "/eval/collision_count", latched)
        self.count_pub.publish(Int32(data=0))
        self.create_subscription(Contacts, "/robot/contacts", self.on_contacts, 10)

        log_dir = os.path.expanduser(self.get_parameter("log_dir").value)
        os.makedirs(log_dir, exist_ok=True)
        self.csv_path = os.path.join(log_dir, "collisions.csv")
        new_file = not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0
        self.csv_file = open(self.csv_path, "a", newline="")
        self.csv = csv.writer(self.csv_file)
        if new_file:
            self.csv.writerow(["sim_time_s", "event_no", "obstacle", "robot_x", "robot_y", "robot_yaw"])
        self.csv.writerow(["# simulation (re)started", "", "", "", "", ""])
        self.csv_file.flush()
        self.get_logger().info(f"eval_interface ready, collision log: {self.csv_path}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, model, msg):
        pairs = [(t.child_frame_id, t) for t in msg.transforms]
        tf = pick_transform(pairs, model)
        if tf is None:
            return
        tr, q = tf.transform.translation, tf.transform.rotation
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "world"
        out.pose.position.x, out.pose.position.y, out.pose.position.z = tr.x, tr.y, tr.z
        out.pose.orientation = q
        self.pose_pubs[model].publish(out)

        self.positions[model] = (tr.x, tr.y)
        if model == "robot":
            self.robot_pose = (tr.x, tr.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        workers = [p for k, p in self.positions.items() if k.startswith("worker")]
        if "robot" in self.positions and workers:
            rx, ry = self.positions["robot"]
            self.dist_pub.publish(Float32(data=float(min(math.hypot(rx - x, ry - y) for x, y in workers))))

    def on_contacts(self, msg):
        pairs = [(c.collision1.name, c.collision2.name) for c in msg.contacts]
        obstacle = self.counter.update(pairs, self.now_s())
        if obstacle is None:
            return
        n = self.counter.count
        self.count_pub.publish(Int32(data=n))
        rx, ry, ryaw = self.robot_pose if self.robot_pose else (float("nan"),) * 3
        self.csv.writerow([f"{self.now_s():.2f}", n, obstacle, f"{rx:.3f}", f"{ry:.3f}", f"{ryaw:.3f}"])
        self.csv_file.flush()
        self.get_logger().warn(f"COLLISION #{n} with {obstacle}")


def main():
    rclpy.init()
    node = EvalInterface()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.csv_file.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
