# 真机 IMU 坐标系

真机使用 `ros2 launch yesense_std_ros2 yesense_node.launch.py`，它发布 `/imu/data_raw`（默认 `frame_id: imu_link`），并关闭驱动自带的 TF。

`base_link → imu_link` 是固定的安装外参，不是 IMU 测出的姿态。请使用 [FW-MID 真机说明](../../README.md#外参从车体到传感器) 中的实测外参配置，或由机器人 URDF 的固定关节统一发布。不要同时启动旧的 `yesense_with_tf.launch.py`，也不要将 IMU 姿态四元数用作 `base_link → imu_link` 的旋转。
