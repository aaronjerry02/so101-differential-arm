# SO101 Differential Arm

A 6-DoF robotic arm based on the open-source [SO-101](https://github.com/TheRobotStudio/SO-ARM100), modified so that **4 of the 6 joints use differential (bevel-gear) mechanisms**. This keeps the full range of motion while cutting down the number of joint assemblies.

![SO101 differential arm](docs/arm.png)

## What's in this project

- **Mechanical design:** the differential joints, holders, shafts and a new end effector, designed in SolidWorks and shared as STEP files.
- **Robot model:** a URDF with meshes exported from the CAD assembly, so the arm can be viewed and simulated in ROS 2.
- **Motion planning:** a MoveIt 2 configuration for the arm and gripper, using OMPL planners and a simulated controller setup so everything runs without hardware.
- **Demo:** a pick-and-place style demo that moves the arm between poses and opens and closes the gripper.

## CAD model

| Side view | Front view |
|:---:|:---:|
| ![Side view of the arm assembly](docs/cad/assembly_side.png) | ![Front view of the arm assembly](docs/cad/assembly_front.png) |

### Differential joints

| Base differential | Wrist differential and gripper |
|:---:|:---:|
| ![Close-up of the two servos and bevel gears at the base](docs/cad/base_differential.png) | ![Close-up of the wrist bevel gears and geared gripper](docs/cad/wrist_gripper.png) |

## Differential gear system

<p align="center">
  <img src="docs/cad/differential_gears.png" alt="Three bevel gears meshed around a cross shaft" width="500">
</p>

Each differential is made of three meshed bevel gears on a cross-shaped shaft. The two opposite gears are the inputs and the middle gear is the output, which gives two degrees of freedom in one compact joint:

| Input gears turn | Output motion |
|------------------|---------------|
| In the same direction, at equal speed | The output tilts about the input axis (pitch) |
| In opposite directions, at equal speed | The output spins about its own axis (roll) |

Unequal input speeds combine the two motions.

## End effector

The two gripper jaws are geared together, so they open and close symmetrically.

![End effector opening and closing](docs/cad/gripper_open_close.gif)

## Demo

![Pose-to-pose demo in RViz](docs/demo.gif)

The arm in MoveIt 2, ready to plan:

![Arm in MoveIt](docs/moveit.png)

## Repository layout

| Path | Contents |
|------|----------|
| `cad/assembly/` | Full arm assembly (STEP) |
| `cad/custom_parts/` | Parts designed for the differential joints and end effector (STEP) |
| `cad/upstream_SO101/` | Unmodified parts from the original SO-101 (Base, Upper arm, Under arm) |
| `ros2/src/my_robot_description/` | URDF, meshes and RViz setup |
| `ros2/src/my_robot_moveit_config/` | MoveIt 2 configuration and launch files |
| `ros2/src/my_robot_motion_planning/` | Pose-to-pose demo node |
| `docs/` | Images and documentation |

## Getting started

Tested with ROS 2 Jazzy and MoveIt 2.

```bash
# Put the packages in a workspace and build
mkdir -p ~/so101_ws/src
cp -r ros2/src/* ~/so101_ws/src/
cd ~/so101_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

View the robot model:

```bash
ros2 launch my_robot_description display.launch.py
```

Run MoveIt with simulated hardware, then the demo in a second terminal:

```bash
ros2 launch my_robot_moveit_config demo.launch.py
ros2 launch my_robot_motion_planning pose_to_pose_demo.launch.py
```

The demo poses and planner settings can be changed in `ros2/src/my_robot_motion_planning/config/demo_params.yaml`. See that package's README for more.

## Credits and attribution

This project is a derivative work of **SO-ARM100 / SO-101** by **TheRobotStudio** and **Hugging Face**, released under the Apache License 2.0:
https://github.com/TheRobotStudio/SO-ARM100

- **From the original SO-101:** Base, Upper arm and Under arm (in `cad/upstream_SO101/`).
- **Designed for this project:** the differential joint mechanisms, holders, shafts, end effector and the ROS 2 / MoveIt setup.

This project is not affiliated with or endorsed by TheRobotStudio or Hugging Face.

## Author

Aaron Jerry

## License

Licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).

## Third-party parts

Servo motors, bevel gears, fasteners and other commercial components are not distributed here. Buy them from their manufacturers and see their own terms.
