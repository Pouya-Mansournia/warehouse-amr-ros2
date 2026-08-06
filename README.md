# AMR-ROS-DG

A two-wheel differential-drive autonomous mobile robot (AMR) with four free-swiveling
caster wheels — SolidWorks CAD, SW2URDF export, and a ROS 2 robot-description package.

![AMR product render](docs/renders/amr-product-render-front-angle.jpg)

## Project layout

```
AMR-ROS/
├── cad-source/          live SolidWorks assembly + parts — the CAD source of truth
├── ros2-package/
│   └── amr_ros_dg/      ROS 2 (ament_cmake) robot-description package — start here
├── docs/                product renders + SolidWorks/exporter reference screenshots
└── archive/             superseded backups (original SW zip, duplicate raw exports)
```

Each folder has its own `README.md` with more detail. **`ros2-package/amr_ros_dg/`
is the main deliverable** — a working, RViz-validated ROS 2 package built from CAD data
with no invented mass/inertia/joint values.

## Status

- [x] SolidWorks assembly modeled, kinematics reviewed (rigid-body grouping, joint types/axes)
- [x] SW2URDF export, audited (mesh isolation, units, mass/inertia, duplicate names)
- [x] Migrated to ROS 2 (`ament_cmake`), cleaned into parametric Xacro
- [x] Validated in RViz2 (correct scale, correct TF tree, correct kinematics)
- [x] `ros2_control` (drive wheels, velocity interface) + Gazebo Sim + `diff_drive_controller`
- [x] WASD keyboard teleop
- [ ] LiDAR/IMU sensors in the description
- [ ] Nav2 / SLAM (future phase)

## Quick start

```bash
bash "ros2-package/amr_ros_dg/run_in_wsl.sh"          # RViz, no simulation
bash "ros2-package/amr_ros_dg/run_gazebo_in_wsl.sh"    # Gazebo Sim, drivable
```

See `ros2-package/amr_ros_dg/README.md` for manual build steps, package details, and
teleop controls.

## Robot summary

- Base: rigid chassis + top/bottom plates (single `base_link`)
- Drive: 2x direct-drive wheels (motor+gearbox fixed to chassis, output shaft/wheel
  rotates), differential-drive layout, wheels roughly centered on the robot
- Support: 4x free-swiveling caster wheels (front-left/right, back-left/right)
- Sensing (physical, not yet in the URDF): LiDAR + IMU + control board on the top plate
