# my_robot_motion_planning

Pose-to-pose motion planning demo for the SO101 (5-DOF arm + gripper) with MoveIt 2 (Jazzy).

## Run

```bash
cd ~/so101_ws && colcon build && source install/setup.bash

# Terminal 1: MoveIt + fake ros2_control hardware + RViz
ros2 launch my_robot_moveit_config demo.launch.py

# Terminal 2: the demo
ros2 launch my_robot_motion_planning pose_to_pose_demo.launch.py
```

Sequence: `home` → open gripper → pose A → close gripper → pose B → open gripper → `home`.
Each step is planned by OMPL (RRTConnect by default) and executed through `arm_controller` /
`gripper_controller`.

## Changing the poses

Edit `config/demo_params.yaml` (then rebuild, or pass your own file with `params_file:=...`):

- `joints_a` / `joints_b`: joint configs; pose A/B are their tcp poses (always reachable).
- `pose_a` / `pose_b`: `[x, y, z, roll, pitch, yaw]` in `world`; overrides the joint configs.
- `planner_id`, `planning_time`, `velocity_scaling`, `acceleration_scaling`, `loop`.

## Why the node solves IK itself

The arm has 5 joints, so it cannot reach an arbitrary 6-D pose (position + full orientation).
MoveIt's built-in pose-goal sampler needs exact 6-D IK and fails on such arms, so the node:

1. solves exact IK (KDL) for the requested pose; if that works, plans to it;
2. otherwise searches for the closest reachable pose (damped least squares, position first,
   orientation as close as possible), logs how far off it is, and plans to that
   (aborts if the position is more than 10 mm away).
