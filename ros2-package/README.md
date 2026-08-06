# ros2-package/

The ROS 2 workspace-ready package for the AMR-ROS-DG robot.

```
ros2-package/
└── amr_ros_dg/     ROS 2 (ament_cmake) robot-description package — see its own README.md
```

Currently a single package. If this project grows (e.g. a separate `amr_ros_dg_bringup`
or `amr_ros_dg_gazebo` package for the simulation/ros2_control phase), it belongs
alongside `amr_ros_dg/` at this level, so `ros2-package/` can be pointed at directly as
a colcon workspace `src/` folder.
