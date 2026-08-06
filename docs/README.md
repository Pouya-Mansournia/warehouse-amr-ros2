# docs/

Reference images for the AMR-ROS-DG project.

```
docs/
├── renders/          polished product renders (marketing / presentation use)
│   ├── amr-product-render-front-angle.jpg          hero shot, 3/4 front angle
│   ├── amr-product-render-control-panel-detail.jpg close-up of the front control panel
│   └── amr-fleet-render-closeup.png                multiple units in a row, LED ring detail
│
└── screenshots/      working reference captures from SolidWorks / the SW2URDF exporter
    ├── solidworks-assembly-coordinate-systems-overview.jpg
    │     top-down view of the full assembly with all 11 named Coordinate Systems
    │     and Axes overlaid — the ground truth for every joint origin in the URDF
    ├── solidworks-coordinate-system-triad-reference.png
    │     plain XYZ triad, for orientation reference
    ├── sw2urdf-exporter-01-link-tree.png
    │     the exporter's Link tree panel (base_link -> wheels/casters)
    ├── sw2urdf-exporter-02-joint-properties.png
    │     the "Configure Joint Properties" page (shown for left_wheel_joint)
    └── sw2urdf-exporter-03-link-properties.png
          the "Configure Link Properties" page (mass/inertia/mesh/color for left_wheel)
```

The screenshots exist mainly to cross-check numbers in
`ros2-package/amr_ros_dg/urdf/amr_ros_dg.urdf.xacro` against what SolidWorks actually
reported at export time.
