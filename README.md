# FW-MID ROS 2 Humble 真机驱动

相机已合入并编译；相机启动、联合预览及照片初值的限制详见 [相机驱动与外参说明](picture/相机驱动与外参说明.md)。当前照片初值不等同于标定。

## 静止验收

首次编译：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src
source install/setup.bash
```

这套设备上的 Wheeltec H30 串口可用仓库的专用 udev 规则建立 `/dev/wheeltec_IMU`。首次配置后重新插拔串口；新增 `dialout` 后需退出并重新登录（当前终端也可运行 `newgrp dialout`）。规则按 USB 芯片及序列号匹配，设备不同先核对 `udevadm info`，不要放宽到全员可写。

```bash
sudo install -m 0644 src/fw_mid_bringup/udev/70-fw-mid-imu.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo usermod -aG dialout "$USER"
```

以下驱动分别在已 `source install/setup.bash` 的终端运行。车辆先保持静止，急停可用；验收时不要运行键盘控制、导航或其它运动指令发布者。

| 驱动 | 启动 | 确认有实际数据 |
| --- | --- | --- |
| 雷达 | `ros2 launch lslidar_driver lslidar_cx_rviz_launch.py` | `ros2 topic hz /scan`，点云为 `/cx/lslidar_point_cloud` |
| Astra Mini S | `ros2 launch fw_mid_bringup astra_mini_s.launch.py` | `/camera/depth/image_raw`、`/camera/color/image_raw`、`/camera/depth/points` |
| IMU | `ros2 launch yesense_std_ros2 yesense_node.launch.py` | `ros2 topic hz /imu/data_raw` |
| 底盘 | 先 `sudo ip link set can0 up type can bitrate 500000`（接口已正确启用时跳过），再 `ros2 launch yhs_can_control yhs_can_control.launch.py` | `ros2 topic hz /chassis_info_fb`、`ros2 topic hz /wheel/odom` |

## 外参：从车体到传感器

第一阶段真机雷达—底盘标定在 [relativeCalibration](relativeCalibration/README.md)：一块立板摆两次，加地面约束，原位采集并离线解算，不覆盖现有 TF。

用浏览器离线打开 [外参测量工作台](picture/外参测量工作台.html)，可查看照片初值三视图、填写卷尺读数和姿态，并导出测量记录。新照片已复核：旧 IMU 粗估撤回，网页不再显示其估计点。本页不会修改 ROS 配置。

三个驱动能出数据不代表外参正确。集成点云、IMU 或启动 SLAM/Nav2 前，需要确认 `base_link → laser_link`、`base_link → imu_link`、`base_link → camera_link`。以约定的 `base_link` 原点测量至各个**传感器测量原点**（不是外壳边缘），车头为 +X、车左为 +Y、车上为 +Z；平移填米，安装姿态按 roll/pitch/yaw 填弧度。雷达要检查车头方向和竖直方向是否与输出点云的轴一致；IMU 以实际设备和驱动输出轴向为准。不能把仿真位姿直接视为真机标定值。

1. 复制 `src/fw_mid_bringup/config/sensor_extrinsics.yaml` 到本机路径，填完三组实测 `xyz`、`rpy`。模板包含 `null` 时会拒绝启动，不会偷偷以零代替。
2. 运行 `ros2 launch fw_mid_bringup sensor_extrinsics.launch.py extrinsics_file:=/绝对路径/sensor_extrinsics.yaml`。这个 launch 仅发布两条静态 TF，不启动驱动，也不会给底盘发指令。
3. 运行 `ros2 run tf2_ros tf2_echo base_link laser_link` 和 `ros2 run tf2_ros tf2_echo base_link imu_link`，并在 RViz 中将 Fixed Frame 改为 `base_link`。用已知位置的目标或墙面核对方向与距离；水平静止时核对 IMU 的重力轴向。

每条 TF 只允许一个发布来源。使用此配置时运行 `yesense_node.launch.py`，不要同时运行旧的 `yesense_with_tf.launch.py`，也不要由 URDF 重复发布这两条边。底盘的 `/wheel/odom` 是消息，不是 `odom → base_link` TF；后者可由后续里程计融合节点统一发布，不应设为静态。
