#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简易关节测试数据分析与可视化脚本
绘制目标位置与实际位置随时间变化曲线
"""

import sys
import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

plt.rcParams['font.sans-serif'] = ['DejaVu Sans', 'Arial', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False


def load_data(csv_file):
    try:
        data = pd.read_csv(csv_file)
        print(f"成功加载数据文件: {csv_file}")
        print(f"数据点数: {len(data)}")
        return data
    except Exception as e:
        print(f"错误：无法加载文件 {csv_file}")
        print(f"详细信息: {e}")
        return None


def plot_simple_test(data, output_file=None):
    timestamp = data['timestamp'].values
    target = data['target_position'].values
    actual = data['actual_position'].values
    error = np.abs(actual - target)

    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    ax1 = axes[0]
    ax1.plot(timestamp, target, 'b--', linewidth=2, label='Target Position', alpha=0.7)
    ax1.plot(timestamp, actual, 'r-', linewidth=1.5, label='Actual Position', alpha=0.8)
    ax1.set_ylabel('Joint Position (deg)')
    ax1.set_title('Simple Test - Position vs Time')
    ax1.legend(loc='best')
    ax1.grid(True, alpha=0.3)

    ax2 = axes[1]
    ax2.plot(timestamp, error, 'm-', linewidth=1.2, label='Absolute Error')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Absolute Error (deg)')
    ax2.set_title('Tracking Error vs Time')
    ax2.legend(loc='best')
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()

    print("\n正在显示图表窗口，请查看分析结果...")
    plt.show()

    if output_file is None:
        output_file = 'simple_test_plot.png'

    fig.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"图表已保存为: {output_file}")


def main():
    if len(sys.argv) < 2:
        print("用法: python analyze_simple_test.py <csv_file>")
        return

    csv_file = sys.argv[1]
    data = load_data(csv_file)
    if data is None:
        return

    output_file = None
    if len(sys.argv) >= 3:
        output_file = sys.argv[2]

    plot_simple_test(data, output_file)


if __name__ == '__main__':
    main()
