#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
正弦波伺服跟踪测试数据分析脚本
分析关节电机对正弦波指令的跟踪性能
"""

import os
import sys
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from datetime import datetime

# Use default English fonts
plt.rcParams['font.sans-serif'] = ['DejaVu Sans', 'Arial', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False


def load_data(data_dir):
    """加载测试数据"""
    csv_files = [f for f in os.listdir(data_dir) if f.endswith('.csv') and 'servo_sine' in f]
    if not csv_files:
        print(f"错误：在 {data_dir} 中未找到正弦波测试数据文件")
        return None
    
    csv_file = os.path.join(data_dir, csv_files[0])
    print(f"加载数据文件: {csv_file}")
    
    df = pd.read_csv(csv_file)
    return df


def analyze_sine_tracking(df):
    """分析正弦波跟踪性能"""
    results = {}
    
    # 基本统计
    error = df['actual_position'] - df['target_position']
    error_abs = error.abs()
    
    results['mean_error'] = error_abs.mean()
    results['std_error'] = error_abs.std()
    results['max_error'] = error_abs.max()
    results['min_error'] = error_abs.min()
    results['rmse'] = np.sqrt((error ** 2).mean())
    results['mae'] = error_abs.mean()
    
    # 跟踪误差的峰峰值
    results['error_peak_to_peak'] = results['max_error'] - results['min_error']
    
    # 估算相位延迟（通过互相关）
    target = df['target_position'].values
    actual = df['actual_position'].values
    
    # 去除均值
    target_centered = target - target.mean()
    actual_centered = actual - actual.mean()
    
    # 计算互相关
    correlation = np.correlate(actual_centered, target_centered, mode='full')
    lag_index = correlation.argmax() - (len(target) - 1)
    
    # 计算时间间隔
    if len(df) > 1:
        dt = df['timestamp'].diff().mean()
        results['phase_delay_samples'] = lag_index
        results['phase_delay_time'] = lag_index * dt
    else:
        results['phase_delay_samples'] = 0
        results['phase_delay_time'] = 0
    
    # 估算幅值比（实际幅值/目标幅值）
    target_amplitude = (target.max() - target.min()) / 2
    actual_amplitude = (actual.max() - actual.min()) / 2
    results['amplitude_ratio'] = actual_amplitude / target_amplitude if target_amplitude > 0 else 1.0
    results['target_amplitude'] = target_amplitude
    results['actual_amplitude'] = actual_amplitude
    
    # 测试时长
    results['test_duration'] = df['timestamp'].max()
    results['sample_count'] = len(df)
    
    return results


def plot_sine_tracking(df, results, output_dir):
    """绘制正弦波跟踪分析图"""
    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    
    time = df['timestamp']
    target = df['target_position']
    actual = df['actual_position']
    error = (actual - target).abs()
    
    # 1. Sine Wave Tracking Curve
    ax1 = axes[0]
    ax1.plot(time, target, 'b-', label='Target Position', linewidth=1.5, alpha=0.8)
    ax1.plot(time, actual, 'r-', label='Actual Position', linewidth=1.5, alpha=0.8)
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Position (deg)')
    ax1.set_title('Sine Wave Tracking Curve')
    ax1.legend(loc='upper right')
    ax1.grid(True, alpha=0.3)
    
    # 2. Tracking Error (Absolute Value)
    ax2 = axes[1]
    ax2.plot(time, error, 'g-', linewidth=1)
    ax2.axhline(y=results['mean_error'], color='r', linestyle='--', 
                label=f"Mean Error: {results['mean_error']:.4f} deg", alpha=0.8)
    ax2.fill_between(time, 0, results['mean_error'], 
                     alpha=0.2, color='red')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Tracking Error (deg)')
    ax2.set_title('Tracking Error (Absolute Value)')
    ax2.legend(loc='upper right')
    ax2.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # 保存图像
    plot_file = os.path.join(output_dir, 'servo_sine_analysis.png')
    plt.savefig(plot_file, dpi=150, bbox_inches='tight')
    print(f"分析图已保存到: {plot_file}")
    
    plt.show()


def save_report(results, output_dir):
    """保存分析报告"""
    report_file = os.path.join(output_dir, 'servo_sine_report.txt')
    
    with open(report_file, 'w', encoding='utf-8') as f:
        f.write("=" * 50 + "\n")
        f.write("正弦波伺服跟踪性能分析报告\n")
        f.write(f"生成时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write("=" * 50 + "\n\n")
        
        f.write("【基本信息】\n")
        f.write(f"  测试时长: {results['test_duration']:.2f} 秒\n")
        f.write(f"  采样点数: {results['sample_count']}\n")
        f.write(f"  目标幅值: {results['target_amplitude']:.2f}°\n")
        f.write(f"  实际幅值: {results['actual_amplitude']:.2f}°\n\n")
        
        f.write("【跟踪误差分析】\n")
        f.write(f"  平均误差: {results['mean_error']:.6f}°\n")
        f.write(f"  误差标准差: {results['std_error']:.6f}°\n")
        f.write(f"  最大误差: {results['max_error']:.6f}°\n")
        f.write(f"  最小误差: {results['min_error']:.6f}°\n")
        f.write(f"  误差峰峰值: {results['error_peak_to_peak']:.6f}°\n")
        f.write(f"  RMSE: {results['rmse']:.6f}°\n")
        f.write(f"  MAE: {results['mae']:.6f}°\n\n")
        
        f.write("【动态响应分析】\n")
        f.write(f"  相位延迟: {results['phase_delay_time']*1000:.2f} ms ({results['phase_delay_samples']} 采样点)\n")
        f.write(f"  幅值比: {results['amplitude_ratio']:.4f}\n")
        f.write(f"  幅值衰减: {(1-results['amplitude_ratio'])*100:.2f}%\n\n")
        
        f.write("=" * 50 + "\n")
    
    print(f"报告已保存到: {report_file}")


def main():
    if len(sys.argv) < 2:
        print("用法: python analyze_servo_sine_test.py <数据目录>")
        print("示例: python analyze_servo_sine_test.py ../data/20260126_143000_servo_sine_joint1_0.20Hz_10deg/")
        sys.exit(1)
    
    data_dir = sys.argv[1]
    
    if not os.path.isdir(data_dir):
        print(f"错误：目录不存在: {data_dir}")
        sys.exit(1)
    
    print("=" * 50)
    print("正弦波伺服跟踪测试数据分析")
    print("=" * 50)
    
    # 加载数据
    df = load_data(data_dir)
    if df is None:
        sys.exit(1)
    
    print(f"数据点数: {len(df)}")
    print(f"时间范围: {df['timestamp'].min():.2f} - {df['timestamp'].max():.2f} 秒")
    
    # 分析性能
    print("\n正在分析跟踪性能...")
    results = analyze_sine_tracking(df)
    
    # 打印结果
    print("\n【跟踪性能指标】")
    print(f"  平均误差: {results['mean_error']:.4f}°")
    print(f"  误差标准差: {results['std_error']:.4f}°")
    print(f"  RMSE: {results['rmse']:.4f}°")
    print(f"  相位延迟: {results['phase_delay_time']*1000:.2f} ms")
    print(f"  幅值比: {results['amplitude_ratio']:.4f}")
    
    # 绘制图像
    print("\n正在生成分析图...")
    plot_sine_tracking(df, results, data_dir)
    
    # 保存报告
    save_report(results, data_dir)
    
    print("\n分析完成！")


if __name__ == "__main__":
    main()
