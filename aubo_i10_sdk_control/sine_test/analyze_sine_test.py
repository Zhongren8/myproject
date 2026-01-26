#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
正弦波跟踪测试数据分析脚本
功能：分析正弦波跟踪测试数据，绘制跟踪性能曲线
"""

import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import argparse

# 设置中文字体
try:
    plt.rcParams['font.sans-serif'] = ['DejaVu Sans', 'WenQuanYi Micro Hei', 'SimHei']
    plt.rcParams['axes.unicode_minus'] = False
except:
    print("警告: 无法设置中文字体，图表中的中文可能显示为方框")


def analyze_sine_tracking(data_file, output_dir=None):
    """
    分析正弦波跟踪测试数据
    
    参数:
        data_file: 数据文件路径 (包含timestamp, actual_position, target_position)
        output_dir: 输出目录
    """
    
    # 读取数据
    print(f"正在读取数据文件: {data_file}")
    data = pd.read_csv(data_file)
    
    print(f"数据点数: {len(data)}")
    print(f"时间范围: {data['timestamp'].min():.2f} - {data['timestamp'].max():.2f} 秒")
    
    # 如果没有指定输出目录，使用数据文件所在目录
    if output_dir is None:
        output_dir = os.path.dirname(data_file)
    
    # 创建输出目录
    os.makedirs(output_dir, exist_ok=True)
    
    # 计算跟踪误差
    data['error'] = data['actual_position'] - data['target_position']
    data['abs_error'] = np.abs(data['error'])
    
    # 统计信息（使用绝对误差）
    print("\n========== 跟踪性能统计 ===========")
    print(f"平均绝对误差 (MAE): {data['abs_error'].mean():.4f} 度")
    print(f"误差标准差: {data['abs_error'].std():.4f} 度")
    print(f"最大绝对误差: {data['abs_error'].max():.4f} 度")
    print(f"最小绝对误差: {data['abs_error'].min():.4f} 度")
    print(f"均方根误差 (RMSE): {np.sqrt((data['error']**2).mean()):.4f} 度")
    print("==================================\n")
    
    # 绘图
    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    
    # 子图1: 位置跟踪曲线
    ax1 = axes[0]
    ax1.plot(data['timestamp'], data['target_position'], 'b-', 
            label='Target Position', linewidth=1.5, alpha=0.7)
    ax1.plot(data['timestamp'], data['actual_position'], 'r-', 
            label='Actual Position', linewidth=1.0)
    ax1.set_xlabel('Time (s)', fontsize=12)
    ax1.set_ylabel('Position (deg)', fontsize=12)
    ax1.set_title('Sine Wave Tracking - Position', fontsize=14, fontweight='bold')
    ax1.legend(fontsize=10)
    ax1.grid(True, alpha=0.3)
    
    # 子图2: 跟踪误差
    ax2 = axes[1]
    ax2.plot(data['timestamp'], data['error'], 'g-', linewidth=1.0)
    ax2.axhline(y=0, color='k', linestyle='--', linewidth=0.8, alpha=0.5)
    ax2.fill_between(data['timestamp'], 0, data['error'], alpha=0.3)
    ax2.set_xlabel('Time (s)', fontsize=12)
    ax2.set_ylabel('Tracking Error (deg)', fontsize=12)
    ax2.set_title('Tracking Error', fontsize=14, fontweight='bold')
    ax2.grid(True, alpha=0.3)
    
    # 添加统计信息文本（使用绝对误差）
    stats_text = f'MAE: {data["abs_error"].mean():.4f}°\n'
    stats_text += f'Std: {data["abs_error"].std():.4f}°\n'
    stats_text += f'RMSE: {np.sqrt((data["error"]**2).mean()):.4f}°'
    ax2.text(0.02, 0.98, stats_text, transform=ax2.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', 
            facecolor='wheat', alpha=0.5), fontsize=9)
    
    plt.tight_layout()
    
    # 保存图像
    output_file = os.path.join(output_dir, 'sine_tracking_analysis.png')
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"分析图表已保存到: {output_file}")
    
    # 显示图表
    plt.show()
    
    # 保存统计信息到文件
    stats_file = os.path.join(output_dir, 'tracking_statistics.txt')
    with open(stats_file, 'w') as f:
        f.write("========== 正弦波跟踪性能统计 ==========\n")
        f.write(f"数据文件: {data_file}\n")
        f.write(f"数据点数: {len(data)}\n")
        f.write(f"时间范围: {data['timestamp'].min():.2f} - {data['timestamp'].max():.2f} 秒\n")
        f.write(f"\n跟踪误差统计（绝对值）:\n")
        f.write(f"  平均绝对误差 (MAE): {data['abs_error'].mean():.6f} 度\n")
        f.write(f"  误差标准差: {data['abs_error'].std():.6f} 度\n")
        f.write(f"  最大绝对误差: {data['abs_error'].max():.6f} 度\n")
        f.write(f"  最小绝对误差: {data['abs_error'].min():.6f} 度\n")
        f.write(f"  均方根误差 (RMSE): {np.sqrt((data['error']**2).mean()):.6f} 度\n")
        f.write("========================================\n")
    
    print(f"统计信息已保存到: {stats_file}")
    
    return data


def main():
    parser = argparse.ArgumentParser(
        description='分析正弦波跟踪测试数据',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  python analyze_sine_test.py /path/to/data_file.csv
  python analyze_sine_test.py /path/to/data_dir/
        """
    )
    
    parser.add_argument('input', type=str,
                       help='数据文件路径或包含数据的目录')
    parser.add_argument('-o', '--output', type=str, default=None,
                       help='输出目录 (默认: 与输入文件同目录)')
    
    args = parser.parse_args()
    
    # 判断输入是文件还是目录
    if os.path.isfile(args.input):
        data_file = args.input
    elif os.path.isdir(args.input):
        # 在目录中查找数据文件
        files = [f for f in os.listdir(args.input) if f.startswith('sine_tracking_data') and f.endswith('.csv')]
        if not files:
            print(f"错误: 在目录 {args.input} 中未找到数据文件")
            sys.exit(1)
        data_file = os.path.join(args.input, files[0])
        print(f"找到数据文件: {data_file}")
    else:
        print(f"错误: 输入路径不存在: {args.input}")
        sys.exit(1)
    
    # 分析数据
    analyze_sine_tracking(data_file, output_dir=args.output)


if __name__ == '__main__':
    main()
