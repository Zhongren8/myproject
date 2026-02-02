#!/usr/bin/env python3
"""
简单的matplotlib 3D点云查看器（更轻量）
使用方法: python3 view_pointcloud_simple.py
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import struct
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

class SimplePointCloudViewer(Node):
    def __init__(self):
        super().__init__('simple_pointcloud_viewer')
        
        self.subscription = self.create_subscription(
            PointCloud2,
            '/mechmind/textured_point_cloud',
            self.pointcloud_callback,
            10)
        
        self.points = None
        self.colors = None
        
        self.get_logger().info('简单点云查看器已启动')
        self.get_logger().info('订阅话题: /mechmind/textured_point_cloud')
        
    def pointcloud_callback(self, msg):
        try:
            points = []
            colors = []
            
            total_points = msg.width * msg.height
            
            # 降采样：每10个点取1个，加快处理
            step = 10
            
            for i in range(0, total_points, step):
                offset = i * msg.point_step
                
                x = struct.unpack_from('f', msg.data, offset + 0)[0]
                y = struct.unpack_from('f', msg.data, offset + 4)[0]
                z = struct.unpack_from('f', msg.data, offset + 8)[0]
                
                if np.isnan(x) or np.isnan(y) or np.isnan(z):
                    continue
                
                rgb_int = struct.unpack_from('I', msg.data, offset + 12)[0]
                r = ((rgb_int >> 16) & 0xFF) / 255.0
                g = ((rgb_int >> 8) & 0xFF) / 255.0
                b = (rgb_int & 0xFF) / 255.0
                
                points.append([x, y, z])
                colors.append([r, g, b])
            
            if len(points) > 0:
                self.points = np.array(points)
                self.colors = np.array(colors)
                self.get_logger().info(f'更新点云: {len(points)} 个点', throttle_duration_sec=1.0)
            
        except Exception as e:
            self.get_logger().error(f'解析点云出错: {e}')

def main(args=None):
    rclpy.init(args=args)
    
    node = SimplePointCloudViewer()
    
    # 创建matplotlib窗口
    plt.ion()
    fig = plt.figure(figsize=(14, 10))
    # 使用tight_layout和调整subplot位置，让点云区域占满窗口
    ax = fig.add_subplot(111, projection='3d', position=[0.02, 0.02, 0.96, 0.96])
    
    print("\n" + "="*60)
    print("Matplotlib 点云查看器")
    print("="*60)
    print("每秒更新一次，关闭窗口退出")
    print("="*60 + "\n")
    
    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            # 处理ROS消息
            rclpy.spin_once(node, timeout_sec=0.1)
            
            # 更新显示
            if node.points is not None and len(node.points) > 0:
                ax.clear()
                ax.scatter(node.points[:, 0], 
                          node.points[:, 1], 
                          node.points[:, 2],
                          c=node.colors,
                          s=1,
                          marker='.')
                
                ax.set_xlabel('X (m)', fontsize=10)
                ax.set_ylabel('Y (m)', fontsize=10)
                ax.set_zlabel('Z (m)', fontsize=10)
                ax.set_title(f'Point Cloud ({len(node.points)} points)', fontsize=12, pad=10)
                
                # 设置相同的坐标轴范围
                max_range = 0.3
                ax.set_xlim([-max_range, max_range])
                ax.set_ylim([-max_range, max_range])
                ax.set_zlim([0.5, 1.0])
                
                # 设置俯视视角（从上往下看）
                ax.view_init(elev=90, azim=-90)
                
                # 紧凑布局
                plt.tight_layout()
                plt.pause(0.1)
            
    except KeyboardInterrupt:
        pass
    finally:
        plt.close('all')
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
