#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
伺服阶跃响应测试数据分析与可视化脚本
分析指标：上升时间、稳定时间、超调量、稳态误差
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
import sys
import os

# Use default English fonts
plt.rcParams['font.sans-serif'] = ['DejaVu Sans', 'Arial', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False


def load_data(csv_file):
    """加载CSV数据文件"""
    try:
        data = pd.read_csv(csv_file)
        print(f"成功加载数据文件: {csv_file}")
        print(f"数据点数: {len(data)}")
        return data
    except Exception as e:
        print(f"错误：无法加载文件 {csv_file}")
        print(f"详细信息: {e}")
        return None


def analyze_step_response(data):
    """分析阶跃响应特性"""
    
    timestamp = data['timestamp'].values
    target = data['target_position'].values
    actual = data['actual_position'].values
    
    # 计算误差（绝对值）
    error = np.abs(actual - target)
    
    # 确定目标值（稳定后的目标）
    target_value = target[-1]
    initial_value = actual[0]
    step_size = target_value - initial_value
    
    # 1. 上升时间（10%到90%）
    threshold_10 = initial_value + 0.1 * step_size
    threshold_90 = initial_value + 0.9 * step_size
    
    if step_size > 0:
        idx_10 = np.where(actual >= threshold_10)[0]
        idx_90 = np.where(actual >= threshold_90)[0]
    else:
        idx_10 = np.where(actual <= threshold_10)[0]
        idx_90 = np.where(actual <= threshold_90)[0]
    
    rise_time = 0.0
    if len(idx_10) > 0 and len(idx_90) > 0:
        t_10 = timestamp[idx_10[0]]
        t_90 = timestamp[idx_90[0]]
        rise_time = t_90 - t_10
    
    # 2. 稳定时间（进入±2%误差带并保持）
    tolerance = 0.02 * abs(step_size)
    
    settling_time = timestamp[-1]  # 默认为最后时刻
    for i in range(len(actual) - 1, -1, -1):
        if abs(actual[i] - target_value) > tolerance:
            if i < len(timestamp) - 1:
                settling_time = timestamp[i + 1]
            break
    
    # 3. 超调量
    if step_size > 0:
        overshoot_value = np.max(actual) - target_value
    else:
        overshoot_value = target_value - np.min(actual)
    
    overshoot_percent = (overshoot_value / abs(step_size)) * 100 if step_size != 0 else 0
    
    # 4. 稳态误差（最后10%数据的平均误差）
    steady_start_idx = int(len(actual) * 0.9)
    steady_state_error = np.mean(error[steady_start_idx:])
    
    # 5. 峰值时间
    if step_size > 0:
        peak_idx = np.argmax(actual)
    else:
        peak_idx = np.argmin(actual)
    peak_time = timestamp[peak_idx]
    
    stats = {
        '初始位置 (度)': initial_value,
        '目标位置 (度)': target_value,
        '阶跃幅值 (度)': step_size,
        '上升时间 (秒)': rise_time,
        '峰值时间 (秒)': peak_time,
        '稳定时间 (秒)': settling_time,
        '超调量 (度)': overshoot_value,
        '超调百分比 (%)': overshoot_percent,
        '稳态误差 (度)': steady_state_error,
        '平均误差 (度)': error.mean(),
        '最大误差 (度)': error.max(),
        'RMSE (度)': np.sqrt((error**2).mean())
    }
    
    print(f"\n========== 伺服阶跃响应分析结果 ==========")
    for key, value in stats.items():
        print(f"{key}: {value:.4f}")
    print("=" * 50)
    
    return {
        'timestamp': timestamp,
        'target': target,
        'actual': actual,
        'error': error,
        'stats': stats,
        'initial_value': initial_value,
        'target_value': target_value,
        'threshold_10': threshold_10,
        'threshold_90': threshold_90,
        'settling_time': settling_time,
        'tolerance': tolerance
    }


def plot_step_response(analysis_data, output_file=None):
    """绘制阶跃响应分析图表"""
    
    timestamp = analysis_data['timestamp']
    target = analysis_data['target']
    actual = analysis_data['actual']
    error = analysis_data['error']
    stats = analysis_data['stats']
    
    # 创建图表
    fig = plt.figure(figsize=(16, 10))
    gs = GridSpec(3, 2, figure=fig, hspace=0.3, wspace=0.25)
    
    # 1. 阶跃响应曲线
    ax1 = fig.add_subplot(gs[0, :])
    ax1.plot(timestamp, target, 'b--', linewidth=2, label='Target Position', alpha=0.7)
    ax1.plot(timestamp, actual, 'r-', linewidth=1.5, label='Actual Position', alpha=0.8)
    
    # 标记10%和90%阈值线
    ax1.axhline(y=analysis_data['threshold_10'], color='g', linestyle=':', 
                linewidth=1, alpha=0.5, label='10% threshold')
    ax1.axhline(y=analysis_data['threshold_90'], color='orange', linestyle=':', 
                linewidth=1, alpha=0.5, label='90% threshold')
    
    # 标记稳定时间
    ax1.axvline(x=analysis_data['settling_time'], color='purple', linestyle='--', 
                linewidth=1.5, alpha=0.7, label=f'Settling Time: {stats["稳定时间 (秒)"]:.3f}s')
    
    ax1.set_xlabel('Time (s)', fontsize=12)
    ax1.set_ylabel('Joint Position (deg)', fontsize=12)
    ax1.set_title('Servo Step Response - Position vs Time', fontsize=14, fontweight='bold')
    ax1.legend(fontsize=10, loc='best')
    ax1.grid(True, alpha=0.3)
    
    # 2. 误差时间曲线
    ax2 = fig.add_subplot(gs[1, :])
    ax2.plot(timestamp, error, 'r-', linewidth=1, alpha=0.7, label='Absolute Error')
    ax2.axhline(y=stats['稳态误差 (度)'], color='b', linestyle='--', 
                linewidth=1.5, label=f'Steady State Error: {stats["稳态误差 (度)"]:.4f}°')
    ax2.axhline(y=analysis_data['tolerance'], color='g', linestyle=':', 
                linewidth=1, alpha=0.5, label=f'±2% Tolerance: {analysis_data["tolerance"]:.4f}°')
    
    ax2.set_xlabel('Time (s)', fontsize=12)
    ax2.set_ylabel('Absolute Error (deg)', fontsize=12)
    ax2.set_title('Tracking Error vs Time', fontsize=14, fontweight='bold')
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3)
    
    # 3. 响应速度分析
    ax3 = fig.add_subplot(gs[2, 0])
    
    # 计算速度（位置对时间的导数）
    velocity = np.gradient(actual, timestamp)
    ax3.plot(timestamp, velocity, 'b-', linewidth=1, alpha=0.7)
    ax3.axhline(y=0, color='k', linestyle='--', linewidth=1)
    ax3.set_xlabel('Time (s)', fontsize=12)
    ax3.set_ylabel('Velocity (deg/s)', fontsize=12)
    ax3.set_title('Joint Velocity', fontsize=13, fontweight='bold')
    ax3.grid(True, alpha=0.3)
    
    # 4. 性能指标总结
    ax4 = fig.add_subplot(gs[2, 1])
    ax4.axis('off')
    
    summary_text = f"""
    Servo Step Response Metrics
    ════════════════════════════════
    
    Step Size:          {stats['阶跃幅值 (度)']:.2f}°
    
    Rise Time (10%-90%): {stats['上升时间 (秒)']:.4f} s
    Peak Time:          {stats['峰值时间 (秒)']:.4f} s
    Settling Time (±2%): {stats['稳定时间 (秒)']:.4f} s
    
    Overshoot:          {stats['超调量 (度)']:.4f}° ({stats['超调百分比 (%)']:.2f}%)
    
    Steady State Error:  {stats['稳态误差 (度)']:.4f}°
    Mean Error:         {stats['平均误差 (度)']:.4f}°
    Max Error:          {stats['最大误差 (度)']:.4f}°
    RMSE:               {stats['RMSE (度)']:.4f}°
    """
    
    ax4.text(0.1, 0.5, summary_text, fontsize=11, family='monospace',
             verticalalignment='center', bbox=dict(boxstyle='round', 
             facecolor='wheat', alpha=0.3))
    
    plt.suptitle('Robot Joint Servo Step Response Analysis Report', 
                 fontsize=16, fontweight='bold', y=0.98)
    
    # 先显示图像
    print("\n正在显示图表窗口，请查看分析结果...")
    plt.show()
    
    # 保存图像
    if output_file is None:
        output_file = 'servo_step_response_analysis.png'
    
    fig.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"图表已保存为: {output_file}")


def save_report(analysis_data, output_file):
    """保存分析报告到文本文件"""
    stats = analysis_data['stats']
    
    with open(output_file, 'w', encoding='utf-8') as f:
        f.write("=" * 60 + "\n")
        f.write("机械臂关节伺服阶跃响应测试报告\n")
        f.write("=" * 60 + "\n\n")
        
        f.write("测试参数：\n")
        f.write(f"  初始位置: {stats['初始位置 (度)']:.4f} 度\n")
        f.write(f"  目标位置: {stats['目标位置 (度)']:.4f} 度\n")
        f.write(f"  阶跃幅值: {stats['阶跃幅值 (度)']:.4f} 度\n\n")
        
        f.write("响应时间特性：\n")
        f.write(f"  上升时间 (10%-90%): {stats['上升时间 (秒)']:.4f} 秒\n")
        f.write(f"  峰值时间: {stats['峰值时间 (秒)']:.4f} 秒\n")
        f.write(f"  稳定时间 (±2%): {stats['稳定时间 (秒)']:.4f} 秒\n\n")
        
        f.write("响应质量特性：\n")
        f.write(f"  超调量: {stats['超调量 (度)']:.4f} 度\n")
        f.write(f"  超调百分比: {stats['超调百分比 (%)']:.2f} %\n\n")
        
        f.write("稳态误差分析：\n")
        f.write(f"  稳态误差: {stats['稳态误差 (度)']:.4f} 度\n")
        f.write(f"  平均误差: {stats['平均误差 (度)']:.4f} 度\n")
        f.write(f"  最大误差: {stats['最大误差 (度)']:.4f} 度\n")
        f.write(f"  均方根误差 (RMSE): {stats['RMSE (度)']:.4f} 度\n\n")
        
        f.write("=" * 60 + "\n")
    
    print(f"测试报告已保存为: {output_file}")


def main():
    if len(sys.argv) < 2:
        print("用法: python analyze_servo_step_test.py <csv_file或数据目录>")
        print("示例: python analyze_servo_step_test.py /path/to/data/")
        return
    
    input_path = sys.argv[1]
    
    # 判断输入是文件还是目录
    if os.path.isfile(input_path):
        csv_file = input_path
        output_dir = os.path.dirname(csv_file)
    elif os.path.isdir(input_path):
        # 查找目录中的CSV文件
        csv_files = [f for f in os.listdir(input_path) if f.endswith('.csv')]
        if not csv_files:
            print(f"错误：目录 {input_path} 中没有CSV文件")
            return
        csv_file = os.path.join(input_path, csv_files[0])
        output_dir = input_path
    else:
        print(f"错误：路径不存在: {input_path}")
        return
    
    # 加载数据
    data = load_data(csv_file)
    if data is None:
        return
    
    # 分析数据
    analysis_data = analyze_step_response(data)
    
    # 生成输出文件名
    base_name = os.path.splitext(os.path.basename(csv_file))[0]
    plot_file = os.path.join(output_dir, f"{base_name}_analysis.png")
    report_file = os.path.join(output_dir, f"{base_name}_report.txt")
    
    # 绘制图表
    plot_step_response(analysis_data, plot_file)
    
    # 保存报告
    save_report(analysis_data, report_file)


if __name__ == '__main__':
    main()
