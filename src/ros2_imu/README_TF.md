# IMU TF变换测试说明

## 问题描述
原来的IMU节点只发布IMU数据话题，但没有发布TF变换，导致在rviz2中无法看到imu_link的移动。

## 解决方案
已经修改了IMU节点代码，添加了TF变换发布功能：

1. **修改了坐标系名称**: 从 `gyro_link` 改为 `imu_link`
2. **添加了TF发布器**: 在IMU节点中集成了TF2变换发布器
3. **发布TF变换**: 从 `base_link` 到 `imu_link` 的变换

## 测试步骤

### 1. 启动IMU节点
```bash
# 方法1: 使用原始launch文件
ros2 launch yesense_std_ros2 yesense_node.launch.py

# 方法2: 使用带TF的launch文件（推荐）
ros2 launch yesense_std_ros2 yesense_with_tf.launch.py
```

### 2. 检查TF变换
```bash
# 查看TF树
ros2 run tf2_tools view_frames

# 查看TF变换
ros2 run tf2_ros tf2_echo base_link imu_link

# 使用测试脚本
python3 test_tf.py
```

### 3. 在rviz2中查看
1. 启动rviz2: `ros2 run rviz2 rviz2`
2. 添加TF显示
3. 设置Fixed Frame为 `base_link`
4. 移动IMU设备，应该能看到imu_link的移动

### 4. 检查话题
```bash
# 查看IMU话题
ros2 topic echo /imu/data_raw

# 查看TF话题
ros2 topic echo /tf
```

## 修改的文件
- `src/yesense_ros2/yesense_std_ros2/src/yesense_node.cpp` - 添加TF发布功能
- `src/yesense_ros2/yesense_std_ros2/config/yesense_config.yaml` - 修改坐标系名称
- `src/yesense_ros2/yesense_std_ros2/CMakeLists.txt` - 添加tf2_ros依赖
- `src/yesense_ros2/yesense_std_ros2/package.xml` - 添加tf2_ros依赖
- `src/yesense_ros2/yesense_std_ros2/launch/yesense_with_tf.launch.py` - 新的launch文件

## 注意事项
- 确保IMU设备已正确连接
- 确保串口权限正确（可能需要运行 `sudo chmod 666 /dev/wheeltec_IMU`）
- 如果使用rviz2，确保Fixed Frame设置为 `base_link`


## 关闭/启用 TF 发布（publish_tf 参数）

节点新增参数 `publish_tf`（默认 true）。可用于开关 `base_link -> imu_link` 的 TF 发布。

- 使用 `yesense_node.launch.py`（已默认关闭）：
```bash
ros2 launch yesense_std_ros2 yesense_node.launch.py
```
该 launch 内部设置了 `publish_tf: False`，因此不会发布 TF。

- 临时覆盖打开：
```bash
ros2 launch yesense_std_ros2 yesense_node.launch.py publish_tf:=true
```

- 在自定义 launch 中设置：
```python
Node(
    package='yesense_std_ros2',
    executable='yesense_node_publisher',
    name='yesense_pub',
    parameters=[config, { 'publish_tf': False }],  # True/False 按需
)
```

- 在源码中该参数的效果（仅当为 true 时才创建并发布 TF）。相关代码文件：
`ros2_imu/src/yesense_ros2/yesense_std_ros2/src/yesense_node.cpp`


## 用 URDF + robot_state_publisher 替代发布 TF（推荐规范做法）

如果希望由 URDF 决定 `imu_link` 与 `base_link` 的相对关系（含对齐/重合），可通过固定关节在 URDF/Xacro 中定义：
```xml
<link name="base_link"/>
<link name="imu_link"/>
<joint name="base_to_imu" type="fixed">
  <parent link="base_link"/>
  <child link="imu_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <!-- 若需轴向对齐，修改 rpy 即可，例如 rpy="0 0 1.5708" -->
 </joint>
```
然后用 `robot_state_publisher` 发布 TF：
```bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro your_robot.urdf.xacro)"
```
注意避免重复发布同一条 TF 边：若启用了 URDF 发布，请把节点的 `publish_tf` 设为 false。


## 验证与调试
- 查看 TF 树：
```bash
ros2 run tf2_tools view_frames
```
- 查看某条 TF：
```bash
ros2 run tf2_ros tf2_echo base_link imu_link
```
- 直接观察 TF 话题：
```bash
ros2 topic echo /tf
```
- RViz：Fixed Frame 设为 `base_link`，检查 `imu_link` 是否按预期（重合/对齐）。

