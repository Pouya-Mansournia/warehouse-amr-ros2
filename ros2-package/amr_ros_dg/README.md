# amr_ros_dg

ROS 2 robot-description package for **AMR-ROS-DG**, a two-wheel differential-drive
autonomous mobile robot (AMR) with four free-swiveling caster wheels, generated from
a SolidWorks assembly via the SW2URDF exporter and migrated from the original ROS 1
(catkin) export to ROS 2 (`ament_cmake`).

![AMR product render](../../docs/renders/amr-product-render-front-angle.jpg)

## What this package provides

- A cleaned, parametric **Xacro** description (`urdf/amr_ros_dg.urdf.xacro`) with every
  mass, center-of-mass, inertia tensor, and joint origin taken verbatim from the
  SolidWorks mass-properties export — nothing is invented or guessed.
- Correctly scaled, per-part **meshes** (`meshes/*.STL`), in meters, each centered on
  its own link's coordinate system.
- A ROS 2 **launch file** (`launch/display.launch.py`) that starts
  `robot_state_publisher`, `joint_state_publisher_gui`, and `rviz2`.
- A saved **RViz2 config** (`rviz/amr_ros_dg.rviz`).
- A **Gazebo Sim (Harmonic) launch file** (`launch/gazebo.launch.py`) with `ros2_control`
  wired to the two drive wheels via `gz_ros2_control` + `diff_drive_controller`.
- A **WASD keyboard teleop node** (`scripts/wasd_teleop.py`) to drive the robot.
- A **web control dashboard** (`scripts/web_dashboard.py`) — live camera feeds, an
  ultrasonic radar view, wheel telemetry, and drive control with adjustable speed limits,
  all in one browser page (see "Web dashboard" below).
- The full **ROS 1 original export and every intermediate broken mesh attempt**,
  kept under `legacy/` for traceability (see `legacy/README.md`).

## Sensors (added on top of the CAD, not exported from SolidWorks)

None of these exist in the original assembly, so there's no CAD coordinate system to
pull exact numbers from - placements are estimated from the chassis envelope and marked
in the xacro with the exact assumption made. **Confirm/correct in RViz before trusting
them for anything beyond a first look** (`ros2 launch amr_ros_dg display.launch.py`).

| Link | Type | Mount | Placement basis |
|---|---|---|---|
| `d435i_link` | Intel RealSense D435i (90x25x25mm, real spec) | Front, fixed, forward-facing | Flush with front face (x=+0.397m), height estimated (z=-0.05m) |
| `floor_camera_link` | Downward barcode/floor camera (generic placeholder box) | Underside, fixed, straight down | 8cm above floor, as given - floor computed from wheel joint z minus wheel radius |
| `ultrasonic_1..12_link` | Ultrasonic ring (generic placeholder cylinders) | Perimeter, fixed, 30 deg apart, radial | Ellipse fit at 92% of chassis half-extents, height estimated (z=-0.15m) |

Everything estimated is called out as such directly in `urdf/amr_ros_dg.urdf.xacro`
(search for "ESTIMATE"). The one assumption that most needs visual confirmation is
`front_sign` - whether +X is actually the robot's front; flip it to `-1` in the xacro
if the D435i turns out to be facing the back in RViz.

All three now have real gz-sim sensor plugins wired up (see "Viewing sensor data in
Gazebo" below) - the two cameras publish `sensor_msgs/msg/Image`, and each ultrasonic is
a single-sample `gpu_lidar` (gz sim has no dedicated ultrasonic sensor type) publishing
`sensor_msgs/msg/LaserScan` with one range reading. Resolutions/FOVs/ranges are simulation
defaults, not real hardware specs (no ultrasonic/floor-camera hardware has been chosen
yet) - only the D435i's FOV is a public spec value.

## Robot structure

Two direct-drive wheels are mounted straight to the chassis (motor+gearbox housing is
fixed, only the output shaft/wheel rotates). Four passive casters (front-left,
front-right, back-left, back-right) each have two joints: a swivel joint (continuous,
about Z) and a rolling joint (continuous, about the wheel's local rolling axis).

```
base_link
  |-- left_wheel_joint   (continuous, axis 0 1 0)   -> left_wheel
  |-- right_wheel_joint  (continuous, axis 0 1 0)   -> right_wheel
  |-- caster_f_l_joint   (continuous, axis 0 0 1)   -> caster_f_l
  |     `-- caster_wheel_f_l_joint (continuous)     -> caster_wheel_f_l
  |-- caster_f_r_joint -> caster_f_r -> caster_wheel_f_r_joint -> caster_wheel_f_r
  |-- caster_b_r_joint -> caster_b_r -> caster_wheel_b_r_joint -> caster_wheel_b_r
  `-- caster_b_l_joint -> caster_b_l -> caster_wheel_b_l_joint -> caster_wheel_b_l
```

11 links, 10 joints, single root (`base_link`) — verified against the exporter's own
CSV/URDF output.

## Package layout

```
amr_ros_dg/
├── package.xml, CMakeLists.txt   ROS 2 (ament_cmake) package definition
├── run_in_wsl.sh                 one-shot build+launch script for WSL/Ubuntu (RViz)
├── run_gazebo_in_wsl.sh          one-shot build+launch script for Gazebo Sim + ros2_control
├── urdf/
│   └── amr_ros_dg.urdf.xacro     the robot description (source of truth), now includes
│                                  <ros2_control> + <gazebo><plugin> blocks for Gazebo
├── meshes/                       11 STL files, one per link, in meters
├── launch/
│   ├── display.launch.py         robot_state_publisher + joint_state_publisher_gui + rviz2
│   └── gazebo.launch.py          Gazebo Sim + robot spawn + controller_manager spawners
├── rviz/
│   └── amr_ros_dg.rviz           saved RViz2 view (Fixed Frame = base_link)
├── worlds/
│   └── amr_test_world.sdf        Gazebo world used by gazebo.launch.py (ground plane, sun,
│                                  Sensors system plugin for the camera/lidar sensors)
├── config/
│   ├── joint_names_amr_ros_dg.yaml       joint name list (legacy, from the SW export)
│   └── amr_ros_dg_controllers.yaml       ros2_control: joint_state_broadcaster + diff_drive_controller
├── scripts/
│   ├── wasd_teleop.py             WASD + space keyboard teleop (publishes TwistStamped)
│   └── web_dashboard.py           Flask control dashboard (cameras, ultrasonic, drive)
├── web/
│   └── dashboard.html            the dashboard's page (self-contained, no external deps)
├── textures/                     empty, reserved by the SolidWorks exporter
└── legacy/                       full history of every export attempt (see below)
```

## Build & run (WSL / Ubuntu 24.04, ROS 2 Jazzy)

The fastest path is the bundled script — it installs ROS 2 if missing, copies the
package into a colcon workspace, builds it, and launches RViz2:

```bash
bash "/mnt/c/Users/<you>/OneDrive/Desktop/AMR-ROS/ros2-package/amr_ros_dg/run_in_wsl.sh"
```

Or manually:

```bash
mkdir -p ~/ros2_ws/src
cp -r "/mnt/c/Users/<you>/OneDrive/Desktop/AMR-ROS/ros2-package/amr_ros_dg" ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select amr_ros_dg --symlink-install
source install/setup.bash
ros2 launch amr_ros_dg display.launch.py
```

This opens RViz2 with the robot model loaded and a `joint_state_publisher_gui` window
for manually driving each wheel/caster joint to sanity-check the kinematics.

## Driving the robot in Gazebo (Gazebo Sim / ros2_control)

Terminal 1 — build and launch the simulation:

```bash
bash "/mnt/c/Users/<you>/OneDrive/Desktop/AMR-ROS/ros2-package/amr_ros_dg/run_gazebo_in_wsl.sh"
```

This spawns the robot in Gazebo Sim ("Harmonic", the Gazebo that ships with ROS 2
Jazzy — not classic Gazebo) and starts `joint_state_broadcaster` +
`diff_drive_controller` via `gz_ros2_control`.

Terminal 2 — drive it:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run amr_ros_dg wasd_teleop.py
```

```
  w : forward       s : backward
  a : turn left      d : turn right
  space : stop        q : quit
```

Each keypress sets a persistent velocity (like `teleop_twist_keyboard`) that keeps
being published until you press another key — press `space` any time to stop
immediately.

### Viewing sensor data in Gazebo

The world loaded by `gazebo.launch.py` is `worlds/amr_test_world.sdf`, not ros_gz_sim's
bundled `empty.sdf` — camera/lidar rendering needs the world to load gz-sim's `Sensors`
system plugin, which `empty.sdf` doesn't include. `launch/gazebo.launch.py` also brings
up a `ros_gz_bridge parameter_bridge` for every sensor topic automatically, so as soon as
Gazebo is up these are live ROS 2 topics:

```bash
ros2 topic list | grep -E 'camera|ultrasonic'
```

- **D435i camera** — `ros2 run rqt_image_view rqt_image_view /camera/d435i` (or add an
  Image display on that topic in RViz2)
- **Floor camera** — same, topic `/camera/floor`
- **Ultrasonic ring** — 12 topics `/ultrasonic_1/scan` .. `/ultrasonic_12/scan`
  (`sensor_msgs/msg/LaserScan` with a single range reading each, since gz sim has no
  dedicated ultrasonic sensor type):
  ```bash
  ros2 topic echo /ultrasonic_1/scan --field ranges
  ```

### Web dashboard

A single-page control dashboard combining both camera feeds, a live ultrasonic radar
view, wheel telemetry, and drive control (keyboard or on-screen D-pad, with speed-limit
sliders) — the visual/remote equivalent of `wasd_teleop.py`. Run it in a third terminal
once Gazebo is up:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run amr_ros_dg web_dashboard.py
```

Then open **http://localhost:8080** in a browser (WSL2 forwards the port to Windows
automatically, so this works from a Windows browser too). Drive with `W`/`A`/`S`/`D` or
the on-screen buttons, `Space` to stop, and the two sliders cap linear/angular speed as a
percentage of the limits already in `config/amr_ros_dg_controllers.yaml`
(`linear.x.max_velocity` / `angular.z.max_velocity`) — not new numbers.

Pure HTTP polling under the hood (no websockets/socketio dependency): the browser polls
`/api/state` for telemetry and re-requests `/api/camera/<name>` on an `<img>` tag for a
motion-JPEG-style feed, and POSTs `/api/cmd` at 10Hz while a direction is held — a
watchdog on the node zeroes the published velocity if that POST stream stops for more
than 0.5s (browser tab closed, network drop), so a lost connection can't leave the robot
creeping.

### What's actuated vs. passive

Only `left_wheel_joint` and `right_wheel_joint` are in the `<ros2_control>` block
(velocity command interface — no PID gains needed at this layer, since a velocity
interface is driven directly by `gz_ros2_control`). All four casters are left out of
`<ros2_control>` entirely; they roll and swivel passively under contact physics, using
the damping/friction values already in the URDF from CAD.

### Gazebo physics: caster wheels are tip-over support, not a traction point

The drive wheels alone provide traction (`mu=1.0`). The four casters are a **tip-over/
pitch backstop, not a permanent contact point** — their collision geometry sits ~0.5mm
above the drive-wheel contact plane on purpose, so a caster only touches the ground once
the chassis pitches or rolls enough to close that gap, the same way a shopping cart's
casters barely load until you lean it. This was necessary because a rigid physics
solver with no suspension modeled is sensitive to sub-millimeter contact-height
differences between wheels; letting all 6 wheels share one contact plane meant the very
light casters could end up bearing the chassis's weight instead of the drive wheels
(the "wheels spin, chassis doesn't move" symptom during initial Gazebo testing). See the
`GAZEBO PHYSICS NOTES` block at the top of `urdf/amr_ros_dg.urdf.xacro` for the full
history and numbers.

### Numbers used, and where they came from

- `wheel_separation: 0.579 m` and `wheel_radius: 0.075 m` in
  `config/amr_ros_dg_controllers.yaml` are measured directly from the CAD data
  (wheel joint Y-origins and wheel mesh diameter) — not invented.
- The wheel velocity/effort bounds (±30 rad/s, 20 N·m) reuse the limits already in the
  URDF from the SolidWorks export.
- Teleop speed (0.3 m/s linear, 0.8 rad/s angular) and the controller's
  `max_velocity`/`max_acceleration` limits are **operating defaults for testing**, not
  CAD-derived — raise them once real motor torque/RPM and gear ratio are known.
- No PID gains, motor torque curve, gear ratio, or encoder resolution have been
  invented anywhere in this phase, per the project's own rule of not fabricating
  mechanical/electrical values that should come from the actual hardware spec.

## Mesh/unit history (why `legacy/` exists)

The SolidWorks STL export needed three passes to get right:

1. **First export** — every link's STL accidentally contained the *entire assembly*
   (the exporter failed to isolate each component before saving), so every link
   rendered the whole robot on top of itself in RViz.
2. **Second export** — components were correctly isolated, but `base_link.STL` was
   exported outside its own coordinate system (offset ~80cm from where it should be),
   and all meshes came out in millimeters instead of meters. A `scale="0.001 0.001 0.001"`
   workaround was used temporarily; that mesh set is kept at
   `legacy/broken_export_2_mm_scale_bad_baselink_origin/`.
3. **Third export (current)** — a full assembly re-export produced correctly isolated,
   correctly scaled (meters), correctly centered meshes for all 11 links. One CSV glitch
   in this pass (`caster_b_l` mass/inertia read back as all zeros) was caught and is
   **not** used — `caster_b_l` in the xacro keeps its valid values from the first export.

See `legacy/README.md` for the full breakdown of what's kept and why.

## Known limitations / next steps

- No sensors yet (LiDAR/IMU physically exist on the robot but aren't in the URDF/SDF) -
  needed before SLAM/Nav2 is possible.
- `diff_drive_controller` odometry is wheel-only (no IMU fusion) - fine for teleop
  testing, not accurate enough for autonomous navigation yet.
- The two caster-wheel rolling axes (`caster_wheel_f_l_joint`, `caster_wheel_b_l_joint`)
  are slightly off-axis from pure X (a few degrees) — this reflects the actual CAD
  mate geometry (caster trail offset) and was not simplified/rounded.
- Package name follows ROS 2 / REP 144 convention (`amr_ros_dg`, lowercase +
  underscores); the robot's marketing/CAD name (`AMR-ROS-DG`) is kept in prose and
  file/folder names outside the package itself.
