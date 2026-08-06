# cad-source/

The live SolidWorks source files for the AMR-ROS-DG assembly. This is the active CAD
source — edit these files when the mechanical design changes, then re-export via the
SW2URDF Exporter add-in to regenerate `ros2-package/amr_ros_dg/urdf/` and `meshes/`.

```
cad-source/
├── AMR-ROS.SLDASM       top-level assembly
├── AMR-ROS.STEP         neutral-format export of the assembly (for sharing/CAM/etc.)
├── Base.SLDPRT          chassis part
├── Wheel.SLDPRT         drive wheel part (used for both left_wheel and right_wheel)
├── caster.SLDPRT        caster housing part (used for all 4 caster corners)
└── caster_wheel.SLDPRT  caster roller part (used for all 4 caster corners)
```

## Re-exporting to URDF

Use the SW2URDF Exporter add-in from `AMR-ROS.SLDASM`:

1. Confirm every component's assigned **Coordinate System** is still correct (see
   `../docs/screenshots/solidworks-assembly-coordinate-systems-overview.jpg` for the
   reference layout — 11 coordinate systems, one per link).
2. Export **URDF and meshes** together, not URDF-only, so mesh geometry and joint
   origins stay in sync.
3. Copy the exported `meshes/*.STL` and note any changed joint origins from the
   exported CSV into `ros2-package/amr_ros_dg/urdf/amr_ros_dg.urdf.xacro` — the xacro
   is hand-maintained (uses macros to avoid repeating the 4 identical caster corners),
   so a raw re-export should never be copied in wholesale without checking it against
   the existing values first.

See `ros2-package/amr_ros_dg/README.md` ("Mesh/unit history") for two real export
pitfalls hit during development: components not properly isolated per STL, and STL
units coming out in millimeters instead of meters.
