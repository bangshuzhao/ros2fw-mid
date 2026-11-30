#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import tf2_ros
import geometry_msgs.msg
import time

class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listener')
        
        # 创建TF监听器
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 创建定时器来定期检查TF变换
        self.timer = self.create_timer(1.0, self.timer_callback)
        
        self.get_logger().info('TF监听器已启动，正在监听base_link到imu_link的变换...')
    
    def timer_callback(self):
        try:
            # 尝试获取从base_link到imu_link的变换
            transform = self.tf_buffer.lookup_transform(
                'base_link', 
                'imu_link', 
                rclpy.time.Time()
            )
            
            self.get_logger().info(f'找到TF变换: base_link -> imu_link')
            self.get_logger().info(f'  位置: x={transform.transform.translation.x:.3f}, '
                                 f'y={transform.transform.translation.y:.3f}, '
                                 f'z={transform.transform.translation.z:.3f}')
            self.get_logger().info(f'  方向: x={transform.transform.rotation.x:.3f}, '
                                 f'y={transform.transform.rotation.y:.3f}, '
                                 f'z={transform.transform.rotation.z:.3f}, '
                                 f'w={transform.transform.rotation.w:.3f}')
            
        except tf2_ros.TransformException as ex:
            self.get_logger().warn(f'无法获取TF变换: {ex}')

def main(args=None):
    rclpy.init(args=args)
    node = TFListener()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

