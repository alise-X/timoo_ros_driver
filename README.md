# Timoo ROS 驱动 0.1.8

驱动和 `third_party/TimooLidarDriverSDK` 随工作空间提供。默认启用 ROS 2，`package.xml` 使用 ROS 2 清单。

加载 ROS 2 环境后，在工作空间根目录构建：

```bash
colcon build --packages-select timoo_ros_driver
source install/setup.bash
```

启动单雷达：

```bash
ros2 launch timoo_ros_driver timoo_ros2.launch.py
```

启动多雷达：

```bash
ros2 launch timoo_ros_driver multi_lidar_ros2.launch.py
```

查看点云时，可以用 `rviz2 -f timoo` 启动 RViz。
