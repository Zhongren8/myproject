#!/usr/bin/env python3
"""
使用matplotlib显示PCD文件并确认是否保存
用法: python3 view_and_verify_pcd.py <pcd_file_path>
"""
import sys
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.widgets import Button
import struct

def read_pcd_file(filename):
    """读取PCD文件（二进制格式）"""
    points = []
    colors = []
    
    with open(filename, 'rb') as f:
        # 读取头部信息
        header = {}
        header_end = 0
        
        while True:
            pos = f.tell()
            line = f.readline().decode('ascii', errors='ignore').strip()
            
            if line.startswith('VERSION'):
                header['version'] = line.split()[1]
            elif line.startswith('FIELDS'):
                header['fields'] = line.split()[1:]
            elif line.startswith('SIZE'):
                header['size'] = [int(x) for x in line.split()[1:]]
            elif line.startswith('TYPE'):
                header['type'] = line.split()[1:]
            elif line.startswith('COUNT'):
                header['count'] = [int(x) for x in line.split()[1:]]
            elif line.startswith('WIDTH'):
                header['width'] = int(line.split()[1])
            elif line.startswith('HEIGHT'):
                header['height'] = int(line.split()[1])
            elif line.startswith('POINTS'):
                header['points'] = int(line.split()[1])
            elif line.startswith('DATA'):
                header['data'] = line.split()[1]
                header_end = f.tell()
                break
        
        if header.get('data') != 'binary':
            print(f"错误: 只支持二进制PCD文件")
            return np.array([]), np.array([])
        
        # 计算点步长（每个点的字节数）
        point_step = sum(header['size'])
        total_points = header['width'] * header['height']
        
        print(f"PCD信息: {total_points} 个点, 每点 {point_step} 字节")
        
        # 降采样：每20个点显示1个
        step = 20
        
        # 读取二进制数据
        binary_data = f.read()
        
        for i in range(0, total_points, step):
            offset = i * point_step
            
            if offset + point_step > len(binary_data):
                break
            
            # 读取 XYZ (float32, 前12字节)
            x = struct.unpack_from('f', binary_data, offset + 0)[0]
            y = struct.unpack_from('f', binary_data, offset + 4)[0]
            z = struct.unpack_from('f', binary_data, offset + 8)[0]
            
            if np.isnan(x) or np.isnan(y) or np.isnan(z):
                continue
            
            if np.isinf(x) or np.isinf(y) or np.isinf(z):
                continue
            
            # 读取 RGB (uint32, 第12-16字节)
            try:
                rgb_int = struct.unpack_from('I', binary_data, offset + 12)[0]
                r = ((rgb_int >> 16) & 0xFF) / 255.0
                g = ((rgb_int >> 8) & 0xFF) / 255.0
                b = (rgb_int & 0xFF) / 255.0
            except:
                r = g = b = 0.5  # 默认灰色
            
            points.append([x, y, z])
            colors.append([r, g, b])
    
    if len(points) == 0:
        return np.array([]), np.array([])
    
    return np.array(points), np.array(colors)

def main():
    if len(sys.argv) != 2:
        print("用法: python3 view_and_verify_pcd.py <pcd_file_path>")
        sys.exit(1)
    
    pcd_file = sys.argv[1]
    
    print(f"\n正在读取点云文件: {pcd_file}")
    points, colors = read_pcd_file(pcd_file)
    
    if len(points) == 0:
        print("错误: 未能读取到有效点云数据")
        sys.exit(1)
    
    print(f"加载完成: {len(points)} 个点（降采样后）\n")
    
    # 用户选择（通过按钮）
    user_choice = {'save': False}
    
    # 创建matplotlib窗口
    fig = plt.figure(figsize=(14, 10))
    
    # 3D点云显示区域
    ax = fig.add_subplot(111, projection='3d', position=[0.05, 0.15, 0.9, 0.8])
    
    # 显示点云
    ax.scatter(points[:, 0], 
              points[:, 1], 
              points[:, 2],
              c=colors,
              s=1,
              marker='.')
    
    ax.set_xlabel('X (m)', fontsize=10)
    ax.set_ylabel('Y (m)', fontsize=10)
    ax.set_zlabel('Z (m)', fontsize=10)
    ax.set_title(f'Point Cloud Preview ({len(points)} points displayed)', fontsize=14, pad=10)
    
    # 设置俯视视角（从上往下看，方位角135度）
    ax.view_init(elev=90, azim=135)
    
    # 添加提示文本
    fig.text(0.5, 0.08, 'Please choose whether to save the point cloud data', 
             ha='center', fontsize=14, fontweight='bold')
    
    # 创建按钮回调函数
    def save_callback(event):
        user_choice['save'] = True
        plt.close(fig)
    
    def cancel_callback(event):
        user_choice['save'] = False
        plt.close(fig)
    
    # 添加按钮
    ax_save = plt.axes([0.35, 0.02, 0.12, 0.05])
    ax_cancel = plt.axes([0.53, 0.02, 0.12, 0.05])
    
    btn_save = Button(ax_save, 'Save (Y)', color='lightgreen', hovercolor='green')
    btn_cancel = Button(ax_cancel, 'Cancel (N)', color='lightcoral', hovercolor='red')
    
    btn_save.on_clicked(save_callback)
    btn_cancel.on_clicked(cancel_callback)
    
    print("="*60)
    print("点云预览窗口已打开")
    print("请点击窗口中的按钮选择是否保存")
    print("="*60 + "\n")
    
    plt.show()
    
    print("\n窗口已关闭\n")
    
    # 根据用户选择返回退出码
    if user_choice['save']:
        print("✓ 用户确认保存")
        sys.exit(0)  # 返回0表示保存
    else:
        print("✗ 用户取消保存")
        sys.exit(1)  # 返回1表示取消

if __name__ == '__main__':
    main()
