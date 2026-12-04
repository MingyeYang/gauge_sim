"""Unit tests for scripts/eval_logic.py (pure Python, no ROS or Gazebo needed).

Run from the package root:   python3 -m unittest discover -s tests -v
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts"))

from eval_logic import CollisionCounter, obstacle_name, pick_transform, yaw_from_quaternion  # noqa: E402

WALL = "wall_south::link::collision"
BODY = "robot::base_link::body_collision"
GROUND = "ground_plane::link::collision"


class ObstacleName(unittest.TestCase):
    def test_wall_contact_returns_wall(self):
        self.assertEqual(obstacle_name(BODY, WALL), WALL)
        self.assertEqual(obstacle_name(WALL, BODY), WALL)

    def test_floor_contact_is_ignored(self):
        self.assertIsNone(obstacle_name(BODY, GROUND))

    def test_self_contact_is_ignored(self):
        self.assertIsNone(obstacle_name(BODY, BODY))

    def test_empty_names(self):
        self.assertIsNone(obstacle_name("", ""))


class Counter(unittest.TestCase):
    def test_continuous_push_is_one_event(self):
        c = CollisionCounter(gap_s=1.0)
        started = [c.update([(BODY, WALL)], t * 0.033) for t in range(150)]   # about 5 s of contact
        self.assertEqual(c.count, 1)
        self.assertEqual(started[0], WALL)
        self.assertTrue(all(s is None for s in started[1:]))

    def test_two_separate_touches_are_two_events(self):
        c = CollisionCounter(gap_s=1.0)
        c.update([(BODY, WALL)], 0.0)
        c.update([(BODY, WALL)], 0.5)
        c.update([(BODY, "shelf_1::link::collision")], 3.0)
        self.assertEqual(c.count, 2)

    def test_floor_only_never_counts(self):
        c = CollisionCounter()
        for t in range(100):
            c.update([(BODY, GROUND)], t * 0.1)
        self.assertEqual(c.count, 0)

    def test_gap_boundary(self):
        c = CollisionCounter(gap_s=1.0)
        c.update([(BODY, WALL)], 0.0)
        c.update([(BODY, WALL)], 1.0)    # exactly gap_s: still the same event
        self.assertEqual(c.count, 1)
        c.update([(BODY, WALL)], 2.5)    # more than gap_s after the last contact
        self.assertEqual(c.count, 2)


class Geometry(unittest.TestCase):
    def test_yaw_from_quaternion(self):
        s = math.sqrt(0.5)
        self.assertAlmostEqual(yaw_from_quaternion(0, 0, 0, 1), 0.0)
        self.assertAlmostEqual(yaw_from_quaternion(0, 0, s, s), math.pi / 2)
        self.assertAlmostEqual(yaw_from_quaternion(0, 0, -s, s), -math.pi / 2)
        self.assertAlmostEqual(abs(yaw_from_quaternion(0, 0, 1, 0)), math.pi)

    def test_pick_transform(self):
        tfs = [("worker1", "A"), ("robot", "B")]
        self.assertEqual(pick_transform(tfs, "robot"), "B")
        self.assertEqual(pick_transform([("x::robot", "C")], "robot"), "C")
        self.assertEqual(pick_transform([("only", "D")], "robot"), "D")
        self.assertIsNone(pick_transform(tfs, "worker9"))


if __name__ == "__main__":
    unittest.main()
