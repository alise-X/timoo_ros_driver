# timoo  ROS驱动

#### 1代码获取方式
```bash 
# 拉取主仓库代码
git clone http://192.168.9.120/timoo-software/timoo_ros_driver.git
# 进入工作目录
cd timoo_ros_driver
# 初始化并拉取子模块代码
git submodule init  
git submodule update 

```
#### 2操作方式
```bash 
##############################################################################
# ROS1操作方式
修改CMakeLists.txt如下两行代码
# 原代码
option(USE_ROS1 "Build with ROS1 (catkin)" ON)
option(USE_ROS2 "Build with ROS2 (ament)" ON)

将 USE_ROS1改为ON USE_ROS2改为OFF，如下所示
# 修改后
option(USE_ROS1 "Build with ROS1 (catkin)" ON)
option(USE_ROS2 "Build with ROS2 (ament)" OFF)
# 重命名package.xml文件
将package.xml.ros1改名为 package.xml
# 编译
catkin_make
# 加载环境
source devel/setup.bash
# 启动驱动 (单雷达驱动)
roslaunch timoo_ros_driver timoo_ros1.launch
# 启动驱动 (3雷达驱动)
roslaunch timoo_ros_driver multi_lidar_ros1.launch
# 启动rviz
rviz -f timoo
###############################################################################

##############################################################################
# ROS2操作方式
修改CMakeLists.txt如下两行代码
# 原代码
option(USE_ROS1 "Build with ROS1 (catkin)" ON)
option(USE_ROS2 "Build with ROS2 (ament)" ON)

将 USE_ROS1改为OFF USE_ROS2改为ON，如下所示
# 修改后
option(USE_ROS1 "Build with ROS1 (catkin)" OFF)
option(USE_ROS2 "Build with ROS2 (ament)" ON)
# 重命名package.xml文件
将package.xml.ros2改名为 package.xml
# 编译
colcon build
# 加载环境
source install/setup.bash
# 启动驱动 (单雷达驱动)
ros2 launch timoo_ros_driver timoo_ros2.launch.py
# 启动驱动 (3雷达驱动)
ros2 launch timoo_ros_driver multi_lidar_ros2.launch.py
# 启动rviz
rviz2 -f timoo
###############################################################################

```
