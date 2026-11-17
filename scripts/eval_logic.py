"""Pure-Python helpers for eval_interface.py (no ROS imports, so they can be unit-tested anywhere)."""
import math

ROBOT_COLLISION_TAG = "body_collision"   # the only robot collision that the contact sensor watches
IGNORE_TAGS = ("ground_plane",)          # contacts with these are not collisions


def obstacle_name(name1, name2):
    """Given the two collision names of one contact, return the obstacle's name, or None
    if this contact is not a collision (floor contact, or no robot body involved)."""
    names = [n for n in (name1, name2) if n]
    if not names:
        return None
    if any(tag in n for n in names for tag in IGNORE_TAGS):
        return None
    others = [n for n in names if ROBOT_COLLISION_TAG not in n]
    if not others:                       # robot touching itself: not a collision
        return None
    return others[0]


class CollisionCounter:
    """Turns a stream of contact messages into discrete collision EVENTS.

    A new event starts when an obstacle contact appears after at least `gap_s` seconds
    without any obstacle contact. Pushing against a wall for 5 s is therefore ONE event.
    """

    def __init__(self, gap_s=1.0):
        self.gap_s = gap_s
        self.count = 0
        self.last_contact = None

    def update(self, pairs, now):
        """pairs: iterable of (collision1_name, collision2_name); now: time in seconds.
        Returns the obstacle name if this message STARTED a new event, else None."""
        obstacle = None
        for n1, n2 in pairs:
            obstacle = obstacle_name(n1, n2)
            if obstacle:
                break
        if obstacle is None:
            return None
        is_new = self.last_contact is None or (now - self.last_contact) > self.gap_s
        self.last_contact = now
        if is_new:
            self.count += 1
            return obstacle
        return None


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pick_transform(transforms, model):
    """Select the pose of `model` from a list of (child_frame_id, transform) pairs."""
    for child, tf in transforms:
        if child == model or child.endswith("::" + model):
            return tf
    if len(transforms) == 1:             # PosePublisher on one model publishes just that pose
        return transforms[0][1]
    return None
