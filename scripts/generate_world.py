#!/usr/bin/env python3
"""Generate the plant world from config/layout.yaml.

Outputs (all inside this package, in the source tree):
  worlds/plant.sdf                      world with robot + gauges + moving workers
  worlds/plant_no_workers.sdf           same without workers (use this for mapping)
  models/gauge_assets/textures/Gxx.png  one dial picture per gauge (needle drawn at the reading)
  config/gauges_gt.yaml                 ground truth: gauge poses, readings, view poses, breach flags
  config/bridge.yaml                    ros_gz_bridge configuration (robot topics + worker commands)

Usage:  python3 scripts/generate_world.py            (run from anywhere)
"""
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
LAYOUT = os.path.join(PKG, "config", "layout.yaml")

GAUGE_SIZE = 0.30     # dial plate edge (m)
GAUGE_THICK = 0.03


def r4(v):
    return f"{v:.4f}".rstrip("0").rstrip(".") if "." in f"{v:.4f}" else f"{v:.4f}"


# ----------------------------------------------------------------------------- dial pictures
def reading_to_angle(reading, cfg):
    """Needle angle in degrees (math convention, counter-clockwise from +x of the picture)."""
    return cfg["dial_start_deg"] - cfg["dial_sweep_deg"] * reading / cfg["full_scale"]


def make_dial(path, gid, reading, cfg):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Wedge
    from PIL import Image, ImageOps

    fs = cfg["full_scale"]
    start = cfg["dial_start_deg"]
    sweep = cfg["dial_sweep_deg"]
    thr = cfg["threshold"]

    fig = plt.figure(figsize=(5.12, 5.12), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-1, 1)
    ax.set_ylim(-1, 1)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.patch.set_facecolor("#2b2b2b")

    ax.add_patch(Circle((0, 0), 0.97, fc="#f4f4ee", ec="#111111", lw=6))
    # red zone from threshold to full scale
    a_thr = start - sweep * thr / fs
    a_end = start - sweep
    ax.add_patch(Wedge((0, 0), 0.90, a_end, a_thr, width=0.07, fc="#cc2222", ec="none"))

    minor = fs / 50.0
    major = fs / 10.0
    n_minor = int(round(fs / minor))
    for i in range(n_minor + 1):
        v = i * minor
        ang = math.radians(start - sweep * v / fs)
        is_major = abs((v / major) - round(v / major)) < 1e-6
        r_in = 0.66 if is_major else 0.74
        r_out = 0.80
        lw = 3.5 if is_major else 1.5
        ax.plot([r_in * math.cos(ang), r_out * math.cos(ang)],
                [r_in * math.sin(ang), r_out * math.sin(ang)], color="#111111", lw=lw)
        if is_major:
            ax.text(0.52 * math.cos(ang), 0.52 * math.sin(ang), f"{int(round(v))}",
                    ha="center", va="center", fontsize=15, color="#111111", fontweight="bold")

    ax.text(0, -0.62, gid, ha="center", va="center", fontsize=15, color="#111111")
    ax.text(0, -0.80, "bar", ha="center", va="center", fontsize=13, color="#333333")

    ang = math.radians(reading_to_angle(reading, cfg))
    tail = 0.14
    tip = 0.64
    ax.plot([-tail * math.cos(ang), tip * math.cos(ang)],
            [-tail * math.sin(ang), tip * math.sin(ang)], color="#0a0a0a", lw=6,
            solid_capstyle="round")
    ax.add_patch(Circle((0, 0), 0.07, fc="#0a0a0a", ec="none"))

    fig.savefig(path, dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)

    img = Image.open(path).convert("RGB")
    if cfg.get("dial_flip_h"):
        img = ImageOps.mirror(img)
    if cfg.get("dial_flip_v"):
        img = ImageOps.flip(img)
    img.save(path)


# ----------------------------------------------------------------------------- SDF pieces
def material(color):
    r, g, b = color
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular></material>")


def box_model(name, x, y, zc, sx, sy, sz, yaw, color):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{r4(x)} {r4(y)} {r4(zc)} 0 0 {r4(yaw)}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{r4(sx)} {r4(sy)} {r4(sz)}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{r4(sx)} {r4(sy)} {r4(sz)}</size></box></geometry>{material(color)}</visual>
      </link>
    </model>
"""


def cylinder_model(name, x, y, r, h, color):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{r4(x)} {r4(y)} {r4(h / 2)} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><cylinder><radius>{r4(r)}</radius><length>{r4(h)}</length></cylinder></geometry></collision>
        <visual name="visual"><geometry><cylinder><radius>{r4(r)}</radius><length>{r4(h)}</length></cylinder></geometry>{material(color)}</visual>
      </link>
    </model>
"""


def wall_model(w, t, h):
    dx, dy = w["x2"] - w["x1"], w["y2"] - w["y1"]
    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    cx, cy = (w["x1"] + w["x2"]) / 2.0, (w["y1"] + w["y2"]) / 2.0
    return box_model(w["name"], cx, cy, h / 2.0, length + t, t, h, yaw, [0.78, 0.78, 0.76])


def gauge_model(g):
    f = math.radians(g["facing"])
    px = g["x"] + math.cos(f) * GAUGE_THICK / 2.0
    py = g["y"] + math.sin(f) * GAUGE_THICK / 2.0
    gid = g["id"]
    return f"""    <model name="gauge_{gid}">
      <static>true</static>
      <pose>{r4(px)} {r4(py)} {r4(g['z'])} 0 0 {r4(f)}</pose>
      <link name="link">
        <visual name="bezel">
          <pose>-0.005 0 0 0 0 0</pose>
          <geometry><box><size>0.02 {r4(GAUGE_SIZE + 0.04)} {r4(GAUGE_SIZE + 0.04)}</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <visual name="dial">
          <geometry><box><size>{GAUGE_THICK} {GAUGE_SIZE} {GAUGE_SIZE}</size></box></geometry>
          <material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
            <pbr><metal>
              <albedo_map>model://gauge_assets/textures/{gid}.png</albedo_map>
              <metalness>0.0</metalness><roughness>1.0</roughness>
            </metal></pbr>
          </material>
        </visual>
      </link>
    </model>
"""


def worker_model(w):
    x0, y0 = w["path"][0]
    name = w["name"]
    r, h, m = 0.22, 1.2, 60.0
    ixx = m * (3 * r * r + h * h) / 12.0
    izz = m * r * r / 2.0
    return f"""    <model name="{name}">
      <pose>{r4(x0)} {r4(y0)} {r4(h / 2 + 0.02)} 0 0 0</pose>
      <link name="body">
        <!-- velocity-driven: no gravity and 2 cm above the floor, so there is no cylinder/floor contact
             (that contact was unstable and threw the worker into the air) -->
        <gravity>false</gravity>
        <inertial>
          <mass>{m}</mass>
          <inertia><ixx>{r4(ixx)}</ixx><iyy>{r4(ixx)}</iyy><izz>{r4(izz)}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="collision"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="body_visual"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>0.95 0.45 0.05 1</ambient><diffuse>0.95 0.45 0.05 1</diffuse></material></visual>
        <visual name="head_visual"><pose>0 0 {r4(h / 2 + 0.12)} 0 0 0</pose><geometry><sphere><radius>0.12</radius></sphere></geometry>
          <material><ambient>0.9 0.75 0.6 1</ambient><diffuse>0.9 0.75 0.6 1</diffuse></material></visual>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/{name}/cmd_vel</topic>
      </plugin>
      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_link_pose>false</publish_link_pose>
        <publish_visual_pose>false</publish_visual_pose>
        <publish_collision_pose>false</publish_collision_pose>
        <publish_sensor_pose>false</publish_sensor_pose>
        <publish_nested_model_pose>false</publish_nested_model_pose>
        <publish_model_pose>true</publish_model_pose>
        <use_pose_vector_msg>true</use_pose_vector_msg>
        <static_publisher>false</static_publisher>
        <update_frequency>20</update_frequency>
      </plugin>
    </model>
"""



# ----------------------------------------------------------------------------- industrial details (visual only)
def _cyl_visual(name, centre, rpy, radius, length, color):
    x, y, z = centre
    r_, p_, y_ = rpy
    return (f'        <visual name="{name}"><pose>{r4(x)} {r4(y)} {r4(z)} {r4(r_)} {r4(p_)} {r4(y_)}</pose>'
            f'<geometry><cylinder><radius>{r4(radius)}</radius><length>{r4(length)}</length></cylinder></geometry>'
            f'{material(color)}</visual>\n')


def _sphere_visual(name, centre, radius, color):
    x, y, z = centre
    return (f'        <visual name="{name}"><pose>{r4(x)} {r4(y)} {r4(z)} 0 0 0</pose>'
            f'<geometry><sphere><radius>{r4(radius)}</radius></sphere></geometry>{material(color)}</visual>\n')


def _box_visual(name, centre, yaw, size, color):
    x, y, z = centre
    return (f'        <visual name="{name}"><pose>{r4(x)} {r4(y)} {r4(z)} 0 0 {r4(yaw)}</pose>'
            f'<geometry><box><size>{r4(size[0])} {r4(size[1])} {r4(size[2])}</size></box></geometry>'
            f'{material(color)}</visual>\n')


def _axis_rpy(p0, p1):
    """Length and roll/pitch/yaw that turn a z-axis cylinder into one running from p0 to p1."""
    dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    return length, (0.0, math.acos(max(-1.0, min(1.0, dz / length))), math.atan2(dy, dx))


def details_model(layout):
    """One static model with only visuals: pipes, flanges, brackets, valves and floor safety lines."""
    steel = [0.45, 0.47, 0.50]
    every = float(layout.get("pipe_flange_every", 3.0))
    v = []
    for pipe in layout.get("pipes", []):
        n, r, col = pipe["name"], pipe["radius"], pipe["color"]
        pts = pipe["points"]
        for k, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
            length, rpy = _axis_rpy(a, b)
            mid = [(a[i] + b[i]) / 2.0 for i in range(3)]
            v.append(_cyl_visual(f"{n}_seg{k}", mid, rpy, r, length, col))
            # flange rings at both ends and every `every` metres in between
            count = max(1, int(length / every))
            ts = sorted({0.0, 1.0} | {i / count for i in range(1, count)})
            for i, t in enumerate(ts):
                c = [a[j] + (b[j] - a[j]) * t for j in range(3)]
                v.append(_cyl_visual(f"{n}_seg{k}_flange{i}", c, rpy, r * 1.45, 0.05, steel))
                br = pipe.get("bracket")
                if br and 0.0 < t < 1.0:
                    d = br["dir"]
                    L = br["length"]
                    v.append(_box_visual(f"{n}_seg{k}_bracket{i}",
                                         [c[0] + d[0] * L / 2.0, c[1] + d[1] * L / 2.0, c[2]],
                                         math.atan2(d[1], d[0]), [L, 0.05, 0.07], steel))
        for k, pt in enumerate(pts[1:-1]):   # smooth elbows
            v.append(_sphere_visual(f"{n}_elbow{k}", pt, r, col))
    red = [0.78, 0.10, 0.10]
    for k, vl in enumerate(layout.get("valves", [])):
        x, y, z, r = vl["x"], vl["y"], vl["z"], vl["r"]
        v.append(_cyl_visual(f"valve{k}_stem", [x, y, z - r - 0.11], (0, 0, 0), 0.015, 0.22, steel))
        v.append(_cyl_visual(f"valve{k}_wheel", [x, y, z - r - 0.235], (0, 0, 0), 0.10, 0.03, red))
        v.append(_cyl_visual(f"valve{k}_body", [x, y, z], (0, 0, 0), r * 1.3, 0.14, steel))
    for k, m in enumerate(layout.get("floor_marks", [])):
        dx, dy = m["x2"] - m["x1"], m["y2"] - m["y1"]
        v.append(_box_visual(f"floor_mark{k}", [(m["x1"] + m["x2"]) / 2.0, (m["y1"] + m["y2"]) / 2.0, 0.002],
                             math.atan2(dy, dx), [math.hypot(dx, dy) + m["width"], m["width"], 0.004], m["color"]))
    return ('    <model name="industrial_details">\n      <static>true</static>\n      <link name="link">\n'
            + "".join(v) + '      </link>\n    </model>\n')


def world_sdf(layout, with_workers):
    t = layout["wall_thickness"]
    h = layout["wall_height"]
    rb = layout["robot"]["start"]
    out = []
    out.append(f"""<?xml version="1.0" ?>
<!-- GENERATED by scripts/generate_world.py from config/layout.yaml - do not edit by hand -->
<sdf version="1.9">
  <world name="{layout['plant_name']}">
    <physics name="default_physics" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.75 0.82 0.90 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.4 0.3 -1.0</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material></visual>
      </link>
    </model>

    <include>
      <uri>model://robot</uri>
      <name>robot</name>
      <pose>{r4(rb['x'])} {r4(rb['y'])} {r4(rb['z'])} 0 0 {r4(math.radians(rb['yaw_deg']))}</pose>
    </include>

""")
    for w in layout["walls"]:
        out.append(wall_model(w, t, h))
    for b in layout["boxes"]:
        out.append(box_model(b["name"], b["x"], b["y"], b["sz"] / 2.0, b["sx"], b["sy"], b["sz"], 0.0, b["color"]))
    for c in layout["cylinders"]:
        out.append(cylinder_model(c["name"], c["x"], c["y"], c["r"], c["h"], c["color"]))
    for g in layout["gauges"]:
        out.append(gauge_model(g))
    out.append(details_model(layout))
    if with_workers:
        for w in layout["workers"]:
            out.append(worker_model(w))
    out.append("  </world>\n</sdf>\n")
    return "".join(out)


# ----------------------------------------------------------------------------- yaml outputs
def ground_truth(layout):
    thr = layout["threshold"]
    vd = layout["view_distance"]
    gt = {
        "note": "GENERATED by scripts/generate_world.py. World frame == map frame if SLAM starts at the robot start pose with yaw 0.",
        "threshold": thr,
        "full_scale": layout["full_scale"],
        "dial_formula": {
            "needle_angle_deg_math": "dial_start_deg - dial_sweep_deg * reading / full_scale   (CCW from +x of the dial picture, picture as seen from the front)",
            "reading_from_angle": "reading = (dial_start_deg - needle_angle_deg) / dial_sweep_deg * full_scale   (use angle mod 360 in [dial_start_deg - dial_sweep_deg, dial_start_deg])",
            "dial_start_deg": layout["dial_start_deg"],
            "dial_sweep_deg": layout["dial_sweep_deg"],
        },
        "robot_start": layout["robot"]["start"],
        "gauges": {},
        "workers": {w["name"]: {"path": w["path"], "speed": w["speed"], "pause_s": w["pause_s"]}
                    for w in layout["workers"]},
    }
    for g in layout["gauges"]:
        f = math.radians(g["facing"])
        gt["gauges"][g["id"]] = {
            "position": {"x": g["x"], "y": g["y"], "z": g["z"]},
            "facing_deg": g["facing"],
            "reading": g["reading"],
            "breach": bool(g["reading"] > thr),
            "blocked": bool(g.get("blocked", False)),
            "view_pose": {
                "x": round(g["x"] + math.cos(f) * vd, 4),
                "y": round(g["y"] + math.sin(f) * vd, 4),
                "yaw_deg": ((g["facing"] + 180 + 180) % 360) - 180,
            },
        }
    return gt


def bridge_yaml(layout):
    def entry(ros, gz, rtype, gtype, direction):
        return {"ros_topic_name": ros, "gz_topic_name": gz, "ros_type_name": rtype,
                "gz_type_name": gtype, "direction": direction}
    e = [
        entry("/clock", "/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock", "GZ_TO_ROS"),
        entry("/scan", "/scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS"),
        entry("/odom", "/odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry", "GZ_TO_ROS"),
        entry("/imu", "/imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
        entry("/camera/image_raw", "/camera/image_raw", "sensor_msgs/msg/Image", "gz.msgs.Image", "GZ_TO_ROS"),
        entry("/camera/camera_info", "/camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo", "GZ_TO_ROS"),
        entry("/tf", "/tf", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V", "GZ_TO_ROS"),
        entry("/cmd_vel", "/cmd_vel", "geometry_msgs/msg/Twist", "gz.msgs.Twist", "ROS_TO_GZ"),
    ]
    for w in layout["workers"]:
        e.append(entry(f"/{w['name']}/cmd_vel", f"/{w['name']}/cmd_vel",
                       "geometry_msgs/msg/Twist", "gz.msgs.Twist", "ROS_TO_GZ"))
    # evaluation interface: true poses and robot body contacts (read by scripts/eval_interface.py)
    for m in ["robot"] + [w["name"] for w in layout["workers"]]:
        e.append(entry(f"/model/{m}/pose", f"/model/{m}/pose",
                       "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V", "GZ_TO_ROS"))
    # Gazebo publishes the contact sensor ONLY on its default topic (the <topic> tag is ignored for contact
    # sensors), so listen there and expose it to ROS under the short name /robot/contacts.
    gz_contact = f"/world/{layout['plant_name']}/model/robot/link/base_link/sensor/bumper/contact"
    e.append(entry("/robot/contacts", gz_contact,
                   "ros_gz_interfaces/msg/Contacts", "gz.msgs.Contacts", "GZ_TO_ROS"))
    return e


def main():
    with open(LAYOUT) as fh:
        layout = yaml.safe_load(fh)

    tex_dir = os.path.join(PKG, "models", "gauge_assets", "textures")
    os.makedirs(tex_dir, exist_ok=True)
    os.makedirs(os.path.join(PKG, "worlds"), exist_ok=True)

    for g in layout["gauges"]:
        make_dial(os.path.join(tex_dir, f"{g['id']}.png"), g["id"], g["reading"], layout)
        print(f"dial  {g['id']}  reading={g['reading']}")

    for name, ww in (("plant.sdf", True), ("plant_no_workers.sdf", False)):
        path = os.path.join(PKG, "worlds", name)
        with open(path, "w") as fh:
            fh.write(world_sdf(layout, ww))
        print("world", path)

    with open(os.path.join(PKG, "config", "gauges_gt.yaml"), "w") as fh:
        yaml.safe_dump(ground_truth(layout), fh, sort_keys=False)
    with open(os.path.join(PKG, "config", "bridge.yaml"), "w") as fh:
        yaml.safe_dump(bridge_yaml(layout), fh, sort_keys=False)
    print("wrote config/gauges_gt.yaml and config/bridge.yaml")


if __name__ == "__main__":
    sys.exit(main())
