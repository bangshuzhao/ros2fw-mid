外参标定部分：
我认为如果需要保证其可靠性，外参标定必不可少，因为标定质量和准确度极大地影响着感知、定位地图等模块。关于外参标定，我看了一篇文章，虽然其也是简要的说明，但我认为够用。
https://apollo.baidu.com/community/article/182
![alt text](image.png)
传感器之间的相对位置关系，我们通常会用一个 44 的转换矩阵 M 来表示。通过这个转换矩阵 M，我们可以将一个传感器坐标系下的点 x 转换成另一个传感器坐标系下的点y。

其实可以理解为两个坐标系之间的想对关系。

外参标定是很难的，特别是量产出一个好的外参标定算法。
![alt text](image-1.png)
apoll把标定步骤分为了三步
1、**Coarse measurement of calibration parameter**
2、**Effective calibration data collection**
3、**Accurate calibration optimized by Apollo**

## 第一步
![alt text](image-2.png)
## 第二步
![alt text](image-3.png)
![alt text](image-4.png)

![alt text](image-5.png)

检查完成后，需要采集一些数据
对于激光雷达，我们采集原始点云数据；对于摄像头，我们采集未压缩的原始图像信息；对于惯导和 GPS 需采集它的 odometry 信息。

激光雷达到惯导的标定：
    激光雷达到惯导的标定，无人车以数字 8 的行车轨迹，进行数据采集。行驶速度在 5~10 英里每小时，需要行驶大概 8 圈。(2.5m/s)
摄像头到激光雷达的标定:
    通过简单的“4 个 5”来进行开车模式的指导。在一个较为空旷的、拥有大量静态障碍物的场景中，无人车以大约 5 英里每小时的速度直线行驶大约5米后刹车，之后完全停止大约 5 秒。重复上述步骤 5 到 6 次。

文章中没有讲车体和雷达的标定，我检索到了一些值得看的资料
    