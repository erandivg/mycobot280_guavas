#!/usr/bin/env bash
# Regresa los cubos a su pose inicial (la de worlds/cell.sdf), abre el gripper y lleva el
# brazo a home. Con la simulación corriendo:  bash tools/reset_cubes.sh
set -e
W=mycobot_cell
place() {  # nombre x y yaw
  local qz qw
  qz=$(python3 -c "import math; print(math.sin($4/2))")
  qw=$(python3 -c "import math; print(math.cos($4/2))")
  gz service -s /world/$W/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: '$1', position: {x: $2, y: $3, z: 0.3635}, orientation: {z: $qz, w: $qw}" >/dev/null
}
ros2 topic pub --once /mycobot/gripper/cmd_pos std_msgs/msg/Float64 "{data: 0.1}" >/dev/null
ros2 topic pub --once /arm_group_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint2_to_joint1, joint3_to_joint2, joint4_to_joint3, joint5_to_joint4, joint6_to_joint5, joint6output_to_joint6],
    points: [{positions: [0.3029, -0.3744, -0.9560, -0.2482, 0.0024, 0.3029], time_from_start: {sec: 2}}]}" >/dev/null
sleep 3
place cubo_rojo 0.17 0.05 0.3
place cubo_azul 0.20 -0.03 -0.2
place cubo_amarillo 0.14 -0.09 0.1
echo "cubos en su pose inicial, brazo en home"
