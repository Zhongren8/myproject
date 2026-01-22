#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
轨迹3D可视化脚本
显示原始轨迹和镜像轨迹的3D对比图
"""

import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

def load_trajectory(csv_path):
    """加载轨迹CSV文件"""
    try:
        # 读取CSV，假设格式为：x, y, z, roll, pitch, yaw（单位：mm和弧度）
        df = pd.read_csv(csv_path, header=None)
        
        # 转换为米
        x = df.iloc[:, 0].values / 1000.0
        y = df.iloc[:, 1].values / 1000.0
        z = df.iloc[:, 2].values / 1000.0
        
        print(f"✓ 成功加载 {csv_path}")
        print(f"  点数: {len(x)}")
        print(f"  X范围: [{x.min():.3f}, {x.max():.3f}] m")
        print(f"  Y范围: [{y.min():.3f}, {y.max():.3f}] m")
        print(f"  Z范围: [{z.min():.3f}, {z.max():.3f}] m")
        
        return x, y, z
    except Exception as e:
        print(f"✗ 加载失败 {csv_path}: {e}")
        return None, None, None

def plot_3d_trajectory(ax, x, y, z, title, color='blue', linewidth=2):
    """在给定的3D轴上绘制轨迹"""
    # 绘制轨迹线
    ax.plot(x, y, z, color=color, linewidth=linewidth, alpha=0.7, label='Trajectory')
    
    # 标记起点和终点
    ax.scatter(x[0], y[0], z[0], color='green', s=100, marker='o', 
               label='Start', zorder=5)
    ax.scatter(x[-1], y[-1], z[-1], color='red', s=100, marker='s', 
               label='End', zorder=5)
    
    # 设置标签和标题
    ax.set_xlabel('X (m)', fontsize=10)
    ax.set_ylabel('Y (m)', fontsize=10)
    ax.set_zlabel('Z (m)', fontsize=10)
    ax.set_title(title, fontsize=12, fontweight='bold')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 设置相同的纵横比
    max_range = np.array([x.max()-x.min(), y.max()-y.min(), z.max()-z.min()]).max() / 2.0
    mid_x = (x.max()+x.min()) * 0.5
    mid_y = (y.max()+y.min()) * 0.5
    mid_z = (z.max()+z.min()) * 0.5
    ax.set_xlim(mid_x - max_range, mid_x + max_range)
    ax.set_ylim(mid_y - max_range, mid_y + max_range)
    ax.set_zlim(mid_z - max_range, mid_z + max_range)

def main():
    # 文件路径
    original_file = '/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv'
    mirror_file = '/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv'
    
    print("="*80)
    print("Loading trajectory files...")
    print("="*80)
    
    # 加载原始轨迹
    x_orig, y_orig, z_orig = load_trajectory(original_file)
    if x_orig is None:
        return 1
    
    print()
    
    # 加载镜像轨迹
    x_mirror, y_mirror, z_mirror = load_trajectory(mirror_file)
    if x_mirror is None:
        return 1
    
    print("="*80)
    print("Starting to plot 3D trajectories...")
    print("="*80)
    
    # 创建图形窗口 - 两个子图
    fig = plt.figure(figsize=(16, 7))
    fig.suptitle('AUBO i10 Trajectory 3D Visualization Comparison', fontsize=14, fontweight='bold')
    
    # 左侧：原始轨迹
    ax1 = fig.add_subplot(121, projection='3d')
    plot_3d_trajectory(ax1, x_orig, y_orig, z_orig, 
                       'Original Trajectory (trajectory_radians.csv)', 
                       color='dodgerblue', linewidth=2)
    
    # 右侧：镜像轨迹
    ax2 = fig.add_subplot(122, projection='3d')
    plot_3d_trajectory(ax2, x_mirror, y_mirror, z_mirror, 
                       'Mirrored Trajectory (trajectory_radians_mirror.csv)', 
                       color='orangered', linewidth=2)
    
    # 调整布局
    plt.tight_layout()
    
    print("✓ Figure generated, displaying now...")
    print("  Tip: Drag with mouse to rotate 3D view")
    print("  Close window to exit")
    
    # 显示图形（弹出窗口）
    plt.show()
    
    print("✓ Done")
    return 0

if __name__ == '__main__':
    exit(main())
