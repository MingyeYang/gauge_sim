#!/usr/bin/env bash
# Self-check of the running simulation.
#   1) terminal A:  ros2 launch gauge_sim sim.launch.py
#   2) terminal B:  source ~/ros2_ws/install/setup.bash && bash ~/ros2_ws/src/gauge_sim/tools/selfcheck.sh
# Add --drive to also check that /cmd_vel moves the robot (it drives forward about 0.4 m, then stops).

pass=0
fail=0
ok()  { echo "PASS  $1"; pass=$((pass + 1)); }
bad() { echo "FAIL  $1"; fail=$((fail + 1)); }

check_data() {   # topic
  if timeout 20 ros2 topic echo --once "$1" > /dev/null 2>&1; then ok "$1 delivers data"; else bad "$1 delivers NO data within 20 s"; fi
}

rate() {         # topic
  local r
  r=$(timeout 10 ros2 topic hz "$1" 2>&1 | grep "average rate" | tail -1 | awk '{print $3}')
  if [ -n "$r" ]; then echo "      rate of $1: $r Hz"; else echo "      rate of $1: (not measured)"; fi
}

echo "== topics =="
for t in /clock /scan /odom /imu /camera/image_raw /camera/camera_info; do
  check_data "$t"
done

echo "== rates =="
for t in /scan /imu /camera/image_raw /odom; do rate "$t"; done

echo "== tf =="
if timeout 20 ros2 topic echo --once /tf 2> /dev/null | grep -q "base_link"; then ok "/tf contains odom -> base_link"; else bad "/tf has no base_link transform"; fi
tfs=$(timeout 8 ros2 topic echo --qos-durability transient_local --qos-reliability reliable /tf_static 2> /dev/null)
for f in base_scan camera_link camera_optical_frame imu_link; do
  if echo "$tfs" | grep -q "$f"; then ok "/tf_static contains $f"; else bad "/tf_static has no $f"; fi
done

echo "== evaluation interface =="
if ros2 node list 2> /dev/null | grep -q eval_interface; then ok "eval_interface node is running"; else bad "eval_interface node is not running"; fi
check_data /ground_truth/robot_pose
check_data /eval/collision_count

echo "== workers =="
if ros2 node list 2> /dev/null | grep -q worker_mover; then ok "worker_mover node is running"; else echo "INFO  worker_mover not running (fine if you started with workers:=false)"; fi

if [ "$1" == "--drive" ]; then
  echo "== drive test =="
  x0=$(timeout 10 ros2 topic echo --once --field pose.pose.position.x /odom 2> /dev/null | head -1)
  timeout 4 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null 2>&1
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1
  x1=$(timeout 10 ros2 topic echo --once --field pose.pose.position.x /odom 2> /dev/null | head -1)
  if [ -n "$x0" ] && [ -n "$x1" ] && awk "BEGIN{exit !(($x1) - ($x0) > 0.1)}"; then ok "robot moved forward (odom x $x0 -> $x1)"; else bad "robot did not move (odom x '$x0' -> '$x1')"; fi
fi

echo
echo "RESULT: $pass passed, $fail failed"
[ "$fail" -eq 0 ]
