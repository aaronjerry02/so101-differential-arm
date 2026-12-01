# SO101 Differential Arm

A 6-DoF robotic arm based on the open-source [SO-101](https://github.com/TheRobotStudio/SO-ARM100) design, modified so that **4 of the 6 joints use differential (bevel-gear) mechanisms**. This keeps full 6 DoF while reducing the number of joint assemblies.

![SO101 differential arm](docs/arm.png)

## Repository layout

| Path | Contents |
|------|----------|
| `cad/assembly/` | Full arm assembly as a STEP file (opens in any CAD software) |
| `cad/custom_parts/` | Parts designed for the differential joints and end effector (STEP) |
| `cad/upstream_SO101/` | Unmodified parts from the original SO-101 (Base, Upper arm, Under arm) |
| `description/` | URDF, meshes, launch and config files exported from SolidWorks |
| `ros2/` | _Coming soon: ROS 2 forward and inverse kinematics_ |
| `docs/` | Images and documentation |

## Credits and attribution

This project is a derivative work of **SO-ARM100 / SO-101** by **TheRobotStudio** and **Hugging Face**, released under the Apache License 2.0:
https://github.com/TheRobotStudio/SO-ARM100

- **From the original SO-101:** Base, Upper arm and Under arm (in `cad/upstream_SO101/`).
- **Designed for this project:** the differential joint mechanisms, holders, shafts and the end effector.

This project is not affiliated with or endorsed by TheRobotStudio or Hugging Face.

## Author

Aaron Jerry, with contributors listed on the [Contributors page](../../graphs/contributors).

## License

Licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).

## Third-party parts

Servo motors, bevel gears, fasteners and other commercial components are not distributed here. Buy them from their manufacturers and see their own terms.

