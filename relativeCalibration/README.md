# 真机外参标定 · 01 雷达 → 底盘

**车和雷达保持固定；一块平板分两次摆放。** 文件夹只做点云订阅、离线求解与候选结果导出，不启动底盘、不发控制、不发布 TF、不改 `sensor_extrinsics.yaml`。IMU 和相机不参与第一阶段。

**查看现场 run01：** 打开 [外参解算可视化](calibration_visualizer.html)。网页展示轴高 `base_axle_center` 的预览结果、距离代入、法向拟合和未通过的验收指标，不是厂方地面原点的正式标定。

## 0. 坐标系和方向先对齐

- **目标（父）：** 厂家定义的车身坐标系。只有当它的原点、轴方向与你项目里的 `base_link` 完全一致时，才填 `base_frame: base_link`。否则写实际厂方坐标系名称，并另行确定它和项目 `base_link` 的固定变换；不要只改名字。旧照片外参里“轴高处的四轮中心”是工程假设，不作为本次厂方定义的依据。
- **来源（子）：** 当前驱动发布的原始点云 `header.frame_id`，本项目是 `laser_link`。这不一定等于机械图纸上的雷达壳体坐标系：当前配置 `coordinate_opt: false`，标定针对这一配置下的点云，之后不要随意改这个参数。不要用已转换到 `map` 或 `base_link` 的点云做输入。
- 本工具要求车身轴为 **+X 前、+Y 左、+Z 上**；如果厂家用别的轴约定，先定义并记录轴变换，不要在模板里直接套用本方法的符号。
- 从底盘图纸找可接触的基准（例如成对定位孔、左右轮心或安装定位面），用图纸给出的尺寸和铅垂线把纵轴、横轴、原点投影引到地上，贴胶带标出 +X/+Y。选用的点必须能确定原点和平面航向，例如一对已知轴向的基准点再加其到原点的尺寸关系。**若图纸只画坐标箭头、没给原点相对硬件的尺寸，先向厂家核实**；扫墙无法恢复厂家自定义原点。确认这块地面与车体 XY 平面平行；否则车体姿态会被当作雷达安装倾角。

你图里的 `novatel` 是目标、`velodyne128` 是来源。这里用同样的方向：

```text
header.frame_id = 底盘目标 frame        （例如 base_link）
child_frame_id  = 雷达原始点云 frame    （例如 laser_link）
p_base = R_base_lidar · p_lidar + t_base_lidar
```

`t` 是**雷达原点在底盘坐标系里的坐标**。不需要接触雷达内部原点。输出为 ROS 2 `TransformStamped` 风格 YAML，旋转是 `x,y,z,w` 四元数，米制平移；另外单独给矩阵、RPY 弧度和度数。不是把截图中的数值或旧外参照搬过来。

## 1. 摆板、量距、采点云

车辆在平地静止，急停可用，不启动底盘控制或导航。板用坚固、平直、漫反射表面，固定在支架上，不用手拿着来回晃。不要用镜面或明显弯曲的板。让板面覆盖雷达高度及上下多层扫描线，稍留远近余量；可从距底盘原点 **约 1.5–2 m** 试摆，再根据 C32 的实际返回点调整。太近的平地常在向下扫描范围外；先看点云能不能扫到远一些的空旷地面。距离示例不是默认标定输入。

| 采集 | 操作 | 写进 `case.yaml` 的数值 |
| --- | --- | --- |
| 地面 | 选无遮挡且无坡的地面点；可以和任一次板共用一个采集文件 | `base_origin_height_m`：**厂方底盘原点到地面的垂直高度**，地面为 `Z = −h` |
| `front.npz` | 板竖直，板的雷达迎面与车身纵轴垂直；用直角尺/地面基准线校板 | `front_x_m`：雷达看到的板面到原点投影的**垂直前向距离**，填正 |
| `side.npz` | 车不动，板移到车侧，竖直摆放，板的雷达迎面与车身纵轴平行 | `side_y_m`：板面到原点投影的**垂直横向距离**，左正右负 |

量板面，不量支架、板背面或到板角的斜线。板应在车身原点和雷达原点的同一侧之外，不能夹在两原点之间。最好让板后留空，以免选中墙面；不确定时先拍一份没摆板的点云或截图，和摆板后对比。不要只挪板不转方向；地面＋同向两次立板少一个独立方向，不能解全部平移。

终端 A：若雷达已经单独在跑，不重启第二份；否则只启雷达：

```bash
cd /home/ubuntu/share/yuhesen/robotcar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch lslidar_driver lslidar_cx_launch.py
```

终端 B：与驱动保持相同的 ROS 域、DDS 网络设置；不需要启动旧外参：

```bash
cd /home/ubuntu/share/yuhesen/robotcar
source /opt/ros/humble/setup.bash
source install/setup.bash
cd relativeCalibration
mkdir -p local/run01
cp -n lidar_to_base.template.yaml local/run01/case.yaml

# 车头摆板、无人站在板前，稳定后采：
/usr/bin/python3 capture_cloud.py local/run01/front.npz
# 确认一次成功后，把板移到车侧再采，不要直接连续执行两行：
/usr/bin/python3 capture_cloud.py local/run01/side.npz
```

采集脚本只订阅 `/cx/lslidar_point_cloud`，默认 8 帧，拒绝错误 `frame_id` 和文件覆盖。`.npz` 是原始坐标系下的 **XYZ 及帧时间**，不是完整 rosbag，不保存强度/线号。若要完整记录，可按现场流程另存原始话题 rosbag。板、车或附近人员移动时不要采。地面返回不足时可另外采 `floor.npz`，并改 `planes.ground.cloud`。

## 2. 看点云并填写测量单

解算依赖 NumPy + PyYAML，预览另需 Matplotlib；本机 `/usr/bin/python3` 已可导入。读取 ROS 数据需先加载 Humble。离线解算、预览不需要 ROS 在运行，也不依赖 Open3D。

```bash
/usr/bin/python3 preview_cloud.py local/run01/front.npz local/run01/front.png
/usr/bin/python3 preview_cloud.py local/run01/side.npz local/run01/side.png
xdg-open local/run01/front.png
```

三个投影是**雷达原始坐标**，不能默认原始 +X 就是车头。分别从图里找地面、前板、侧板，在 `planes.*.roi_min_m / roi_max_m` 填各自 XYZ 包围盒，尽量只围住一个目标平面，不能只填其厚度为零的平面坐标；给拟合留小余量。可以用 `preview_cloud.py` 的 `--roi-min X Y Z --roi-max X Y Z` 把候选点涂橙再复核。板的点应横向和竖向都有跨度，**同一条扫描线上堆多帧不等于一个可靠平面**。切勿为通过质量门限而把墙面加进板 ROI。然后填写 `base_frame`、`base_reference`、地面高度和两次实测带符号距离；模板中的 `null` 不是默认值。

## 3. 解算与复测

```bash
/usr/bin/python3 solve_lidar_to_base.py local/run01/case.yaml --out local/run01/fit
```

解算对三个 ROI 分别做 RANSAC 平面拟合 + 最小二乘法向细化。三个已知平面的法向约束旋转；带符号的距离约束平移。令平面写作 `n·p+d=0`，法向朝雷达所在半空间，则 `n_B=R_BL n_L`、`n_B·t_BL=d_L−d_B`。检查点数、内点比例、平面点的二维跨度、法向一致性和变换后点到目标平面的 P95。结果：

- `transform_candidate.yaml`：**候选** `base_frame → lidar_frame` 的静态外参数据，未发布。
- `report.yaml`：XYZ（米）、RPY（度/弧度）、旋转矩阵、各平面拟合和独立复测指标。

拟合用的三个平面位置参与解算，**本组残差小不证明你量的板距离或底盘原点对**。车与雷达仍保持不动，再将板放到**不同距离**或换到车另一侧，重新独立量距、采点、框 ROI，并保存另一份 `case.yaml`。独立验证不会重新拟合外参：

```bash
/usr/bin/python3 solve_lidar_to_base.py local/run01/case.yaml \
  --validation local/run02/case.yaml --out local/run01/checked
```

校验通过仍应确认板是选对的、基准与厂家图一致、实测值重复性足够、RViz 中地面和前/左右方向正确；共享基准错误不会靠同一套数据自检消除。未完成前不要替换在用 TF、不启动导航。正式接入时检查 `laser_link` 已有的发布者，不能同时发布两份。此前 `picture/` 的外参表和旧验收只用于历史参考。

原始点云、现场测量和候选结果全部放在 `local/`，默认不进 Git。想让我复核时，优先给 `case.yaml` 与前/侧板预览，必要时再提供局部点云。离线测试：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q tests
```
