# gauge_sim - plant simulation for the Group 19 gauge inspection robot

Gazebo Harmonic + ROS 2 Jazzy. Provides: the plant world, a temporary robot, scripted moving workers,
8 analog gauges, and the ground truth needed for evaluation.

## Run

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch gauge_sim sim.launch.py                  # with moving workers
ros2 launch gauge_sim sim.launch.py workers:=false   # no workers (use this while building the map)
ros2 launch gauge_sim sim.launch.py rviz:=true       # also open RViz2
ros2 run teleop_twist_keyboard teleop_twist_keyboard # drive the robot
bash ~/ros2_ws/src/gauge_sim/tools/selfcheck.sh      # PASS/FAIL check of topics and TF
```

## Interface (agreed defaults - tell the simulation owner before changing anything)

| Topic | Type | Direction |
|---|---|---|
| `/clock` | rosgraph_msgs/Clock | sim -> ROS (use `use_sim_time:=true` everywhere) |
| `/scan` | sensor_msgs/LaserScan | 2D lidar, 360 samples, 0.12-12 m, 10 Hz, frame `base_scan` |
| `/odom` | nav_msgs/Odometry | wheel odometry, `odom` -> `base_link` |
| `/imu` | sensor_msgs/Imu | 50 Hz, frame `imu_link` |
| `/camera/image_raw` | sensor_msgs/Image | 640x480, 15 Hz, FOV 60 deg, frame `camera_optical_frame` |
| `/camera/camera_info` | sensor_msgs/CameraInfo | |
| `/cmd_vel` | geometry_msgs/Twist | ROS -> sim |
| `/tf` | tf2_msgs/TFMessage | `odom -> base_link` from the sim (wheel odometry) |
| `/tf_static` | | `base_link -> base_scan, camera_link, imu_link`; `camera_link -> camera_optical_frame` |

Frames: `map` (created by SLAM/localisation) -> `odom` -> `base_link` -> sensors.
The simulation does NOT publish `map`. It does not use `base_footprint`.

## Evaluation interface (ground truth + collisions)

Started automatically by the launch file (`scripts/eval_interface.py`). The sim only provides the TRUE values;
reading error / success rate etc. are computed by the evaluation scripts, not here.

| Topic | Type | Meaning |
|---|---|---|
| `/ground_truth/robot_pose` | geometry_msgs/PoseStamped | true robot pose, frame `world` (= `map` if SLAM starts at the robot start pose) |
| `/ground_truth/worker1_pose`, `/ground_truth/worker2_pose` | PoseStamped | true worker poses |
| `/eval/min_worker_distance` | std_msgs/Float32 | centre-to-centre distance robot - nearest worker (m) |
| `/eval/collision_count` | std_msgs/Int32 | collision EVENTS so far (latched; pushing on a wall for 5 s = 1 event) |

Every event is also appended to `~/gauge_eval/collisions.csv` (sim time, obstacle, robot pose).
Restarting the simulation resets the count. Only the robot BODY counts (the bumper sensor in `models/robot/model.sdf`).
If you swap the robot model, keep: a collision named `body_collision`, the `bumper` sensor on `/robot/contacts`,
and the PosePublisher plugin (publishes `/model/robot/pose`). The bumper publishes on Gazebo's default sensor topic; `bridge.yaml` maps it to `/robot/contacts` (names robot / base_link / bumper must stay).

## World

* World origin = robot start pose (0, 0, yaw 0). If SLAM starts there, map frame = world frame.
* 8 gauges G01-G08, 0.30 m dial plates on walls, centre height 0.35-0.55 m, 0-100 bar, one shared threshold 70.
  G07 sits behind a shelf and is intentionally unreachable (tests the "blocked gauge" retry logic).
  G03 (68) and G06 (72) are close to the threshold.
* Workers `worker1`, `worker2`: cylinders (0.44 m diameter, 1.2 m tall) that walk fixed paths, repeatable run to run.
* Ground truth: `config/gauges_gt.yaml` (gauge world position, facing, real reading, breach flag, blocked flag,
  and `view_pose` = where the robot should stand to look at it).

## Dial formula (for the gauge reading code)

The needle is drawn into the dial picture with:

```
needle_angle_deg = 225 - 270 * reading / 100        # math convention: CCW from +x of the picture, front view
reading          = (225 - needle_angle_deg) / 270 * 100
```
So 0 is at lower-left (225 deg), 50 at the top (90 deg), 100 at lower-right (-45 deg). The red band marks 70-100.

## Change the layout

Edit `config/layout.yaml`, then:

```bash
cd ~/ros2_ws/src/gauge_sim
python3 scripts/generate_world.py     # rewrites worlds/, textures, gauges_gt.yaml, bridge.yaml
python3 scripts/check_layout.py       # are all gauge view poses reachable? are worker paths clear?
```
`colcon build --symlink-install` is only needed the first time and when files are added/removed.

## Switch to the course robot model later

Replace `models/robot/model.sdf` (keep the model name `robot`) and keep these Gazebo topics:
`/cmd_vel /odom /tf /scan /imu /camera/image_raw`, and the frame names above. Nothing else needs to change.

## Layout of the package

```
config/   layout.yaml (edit)  bridge.yaml, gauges_gt.yaml (generated)
launch/   sim.launch.py
models/   robot/  gauge_assets/textures/ (generated)
rviz/     sim.rviz
scripts/  generate_world.py  check_layout.py  worker_mover.py  eval_interface.py  eval_logic.py
tools/    selfcheck.sh  install_deps.sh
worlds/   plant.sdf  plant_no_workers.sdf (generated)
```

## Industrial details (pipes, valves, floor lines)

Defined in `config/layout.yaml` (`pipes`, `valves`, `floor_marks`, plus the `cabinet_1`, `pump_skid_1`, `pump_motor_1`
equipment) and drawn by `generate_world.py` into one static model `industrial_details`.
They are VISUAL ONLY (no collision), so they never change physics or navigation: every pipe is overhead
(z >= 1.5 m, above the robot) or stands on equipment, and nothing crosses the lidar scan plane (0.19 m).
The camera at gauge view poses (looks at z < 0.7 m) does not see them. `check_layout.py` verifies the heights.
Colour code: yellow = gas, green = water, blue = compressed air, grey = steam, red = hand valves.
