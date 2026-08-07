# warehouse-amr-ros2

A two-wheel differential-drive autonomous mobile robot (AMR), modeled from a real
SolidWorks CAD assembly and simulated in ROS 2 (Jazzy) + Gazebo Sim (Harmonic) — from a
single-robot teleop platform up to a multi-robot warehouse fleet running independent
SLAM Toolbox + Nav2 stacks per robot.

![AMR product render](docs/renders/amr-product-render-front-angle.jpg)

## What's in here

- **A CAD-accurate robot description.** Every mass, center-of-mass, inertia tensor, and
  joint origin in the URDF/Xacro is taken verbatim from the SolidWorks mass-properties
  export — nothing invented or guessed. See `ros2-package/amr_ros_dg/README.md` for the
  full CAD → URDF migration history (three export passes, what broke, what's kept).
- **Single-robot Gazebo simulation** with `ros2_control` + `diff_drive_controller`, a WASD
  teleop node, and a browser-based control dashboard (live camera feeds, ultrasonic
  radar, drive control).
- **A multi-robot warehouse fleet simulation** — N robots, each running its own SLAM
  Toolbox + Nav2 (planner/controller/costmaps), independently navigating between random
  input/output stations with station-level reservation and per-robot collision avoidance.
  No shared map, no centralized planner — coordination is limited to "don't double-book a
  station."

## Project layout

```
warehouse-amr-ros2/
├── cad-source/          live SolidWorks assembly + parts — the CAD source of truth
├── ros2-package/
│   └── amr_ros_dg/      the ROS 2 (ament_cmake) package — start here for everything
│       ├── README.md            full package reference (sensors, structure, both sims)
│       ├── QUICKSTART.md        fastest path to a running multi-robot fleet
│       └── TROUBLESHOOTING.md   every real bug hit building the fleet sim, symptom -> fix
├── docs/                product renders + SolidWorks/exporter reference screenshots
└── archive/              superseded backups (original SW zip, duplicate raw exports)
```

## Quick start

Single robot, teleop-driven, in RViz or Gazebo:

```bash
bash "ros2-package/amr_ros_dg/run_in_wsl.sh"          # RViz, no simulation
bash "ros2-package/amr_ros_dg/run_gazebo_in_wsl.sh"    # Gazebo Sim, drivable
```

Multi-robot warehouse fleet (see `ros2-package/amr_ros_dg/QUICKSTART.md` for the full
walkthrough, including the web dashboard and performance tuning for WSL2):

```bash
ros2 launch amr_ros_dg fleet.launch.py num_robots:=3
```

**If something isn't working, check `ros2-package/amr_ros_dg/TROUBLESHOOTING.md` first**
— it documents every bug already found while building the fleet simulation (namespacing,
TF, Nav2 lifecycle, `cmd_vel` topic/type mismatches, costmap sizing, WSL2 performance),
with the actual root cause and fix for each, not just the symptom.

## Status

**Robot description (CAD → ROS 2)**
- [x] SolidWorks assembly modeled, kinematics reviewed (rigid-body grouping, joint types/axes)
- [x] SW2URDF export, audited (mesh isolation, units, mass/inertia, duplicate names)
- [x] Migrated to ROS 2 (`ament_cmake`), cleaned into parametric Xacro
- [x] Validated in RViz2 (correct scale, correct TF tree, correct kinematics)

**Single-robot simulation**
- [x] `ros2_control` (drive wheels, velocity interface) + Gazebo Sim + `diff_drive_controller`
- [x] WASD keyboard teleop
- [x] D435i + floor cameras, 12x ultrasonic ring, browser control dashboard
- [ ] IMU in the description / sensor fusion for odometry

**Multi-robot warehouse fleet**
- [x] Per-robot SLAM Toolbox + Nav2 (planner, controller, costmaps), namespaced
- [x] Random pickup/dropoff task assignment with station-level reservation
- [x] Per-robot lidar-based local costmap collision avoidance (no inter-robot coordination beyond reservation)
- [x] Multi-robot web dashboard (switch which robot's camera/lidar/telemetry you're viewing live)
- [x] Performance tuning for WSL2 (`headless`/`enable_cameras` launch args, documented in TROUBLESHOOTING.md)
- [ ] Performance-tested at high robot counts (15-20) — architecture supports it, not yet verified

## Robot summary

- Base: rigid chassis + top/bottom plates (single `base_link`)
- Drive: 2x direct-drive wheels (motor+gearbox fixed to chassis, output shaft/wheel
  rotates), differential-drive layout, wheels roughly centered on the robot
- Support: 4x free-swiveling caster wheels (front-left/right, back-left/right) — tip-over
  support only, not a traction point (see the package README for the physics reasoning)
- Sensing: D435i front camera, downward floor/barcode camera, 12x ultrasonic ring, and a
  120deg forward-facing 2D lidar (the sensor SLAM Toolbox/Nav2 actually consume)
