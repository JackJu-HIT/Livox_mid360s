# Livox MID-360S ROS 2 节点

本包使用 Livox SDK 2 接收 MID-360S 点云和 IMU，并通过 ROS 2 发布：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/livox/lidar` | `livox_mid360s_interface/msg/CustomMsg` | Livox 自定义点云，保留逐点时间、反射率、tag 和 line |
| `/livox/lidar/pointcloud2` | `sensor_msgs/msg/PointCloud2` | RViz2 可直接显示的点云 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | IMU 数据 |

## 1. 前置条件

- Ubuntu + ROS 2 Jazzy
- 已构建 Livox SDK 2，并且本包中存在 `lib/liblivox_lidar_sdk_static.a`
- MID-360S 与主机通过以太网连接，主机网卡 IP、雷达 IP 与配置文件一致
- 已安装 `rviz2`（通常由 `ros-jazzy-rviz2` 提供）

当前配置文件为 `src/mid360s_config_juchunyu.json`，其中雷达 IP 是 `192.168.1.103`、主机 IP 是 `192.168.1.50`。如果你的网卡或雷达使用其他 IP，请先修改配置文件中的 `lidar_ip` 和 `host_ip`。可用下面的命令查看主机 IPv4 地址：

```bash
ip -br -4 addr
```

主机连接雷达的网卡应与雷达处于同一网段；配置里的 `host_ip` 必须是该网卡的地址。

## 2. 编译

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Laser_mid/Livox_mid360s
colcon build --packages-select livox_mid360s_interface
```

每个新终端都要加载 ROS 和本工作空间：

```bash
source /opt/ros/jazzy/setup.bash
source ~/Laser_mid/Livox_mid360s/install/setup.bash
unset ROS_LOCALHOST_ONLY ROS_DOMAIN_ID
```

如果改过消息定义、CMake 或遇到旧构建缓存问题，可清理后重新编译：

```bash
cd ~/Laser_mid/Livox_mid360s
rm -rf build install log
source /opt/ros/jazzy/setup.bash
colcon build --packages-select livox_mid360s_interface
```

## 3. 启动驱动

在**终端 1**执行。驱动会一直运行并发布点云和 IMU：

```bash
source /opt/ros/jazzy/setup.bash
source ~/Laser_mid/Livox_mid360s/install/setup.bash
unset ROS_LOCALHOST_ONLY ROS_DOMAIN_ID

ros2 run livox_mid360s_interface main \
  --ros-args -p config_path:=/home/juchunyu/Laser_mid/Livox_mid360s/src/mid360s_config_juchunyu.json
```

看到 `Livox SDK2 initialized` 和 `Publishing CustomMsg ...` 后，节点已启动。退出时在该终端按 `Ctrl+C`。

## 4. 查看和可视化点云

在**终端 2**加载环境并重启 ROS 2 daemon，避免 CLI 使用旧的发现缓存：

```bash
source /opt/ros/jazzy/setup.bash
source ~/Laser_mid/Livox_mid360s/install/setup.bash
unset ROS_LOCALHOST_ONLY ROS_DOMAIN_ID

ros2 daemon stop
ros2 daemon start
ros2 topic list -t
```

检查 PointCloud2 发布者和数据频率：

```bash
ros2 topic info /livox/lidar/pointcloud2 -v
ros2 topic hz /livox/lidar/pointcloud2
```

启动 RViz2：

```bash
rviz2 -d ~/Laser_mid/Livox_mid360s/config/display_point_cloud_ROS2.rviz
```

本包的 RViz 配置订阅 `/livox/lidar/pointcloud2`。如果不用该配置，在 RViz2 中添加 **PointCloud2** 显示项，将 Topic 设为 `/livox/lidar/pointcloud2`，并将 Fixed Frame 设为 `livox_frame`。

> `/livox/lidar` 是自定义 `CustomMsg`，RViz2 的 PointCloud2 显示插件不能直接显示它。请在 RViz2 中选择 `/livox/lidar/pointcloud2`。

## 5. 检查自定义消息

```bash
ros2 topic info /livox/lidar -v
ros2 interface show livox_mid360s_interface/msg/CustomMsg
ros2 interface show livox_mid360s_interface/msg/CustomPoint
```

## 常见问题

- **`ros2 topic list` 看不到驱动话题**：确认终端 1 的节点仍在运行；确认所有终端都 source 了同一个工作空间；然后执行 `ros2 daemon stop` 和 `ros2 daemon start`。
- **有话题但 `Publisher count: 0`**：CLI 当前看见的可能只是 RViz 的订阅端，检查驱动终端是否报 SDK 初始化或网络配置错误。
- **RViz 空白或显示 Fixed Frame 错误**：确认显示项 Topic 为 `/livox/lidar/pointcloud2`，Fixed Frame 为 `livox_frame`。
- **雷达没有数据**：核对 JSON 的雷达 IP、主机 IP 与实际连接雷达的网卡；检查网卡路由是否走有线雷达网卡。
- **`ROS_LOCALHOST_ONLY is deprecated` 警告**：执行 `unset ROS_LOCALHOST_ONLY ROS_DOMAIN_ID` 后重新启动驱动和 RViz2。
