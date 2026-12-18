# ROS2 导航仿真作业
## 功能
基于 Nav2 + Point-LIO 实现机器人在仿真场景中的定位与导航。

## 环境
- ROS2
- Gazebo 仿真
- Nav2
- small_gicp / point_lio 点云定位

## 文件说明
- `launch/`：启动文件（仿真、定位、导航、rviz 配置）
- `map/`：2D 栅格地图 pgm + yaml
- `rviz/`：RViz 配置文件
- `package.xml`：功能包依赖声明

## 重要说明
点云地图 `rmuc_2025.pcd` 文件大小约 115 MB，超出 GitHub 单文件上传限制，**没有提交到本仓库**。
运行前，请自行从原项目获取该点云文件，放到路径：
`pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd`

## 启动命令
```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False
