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

# 设置中文字体
plt.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans', 'Arial Unicode MS']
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
    
    results['mean_error'] = error.mean()
    results['std_error'] = error.std()
    results['max_error'] = error.max()
    results['min_error'] = error.min()
    results['rmse'] = np.sqrt((error ** 2).mean())
    results['mae'] = np.abs(error).mean()
    
    # 跟踪误差的峰峰值
    results['error_peak_to_peak'] = error.max() - error.min()
    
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
    fig, axes = plt.subplots(3, 2, figsize=(14, 12))
    
    time = df['timestamp']
    target = df['target_position']
    actual = df['actual_position']
    error = actual - target
    
    # 1. 位置跟踪曲线（完整）
    ax1 = axes[0, 0]
    ax1.plot(time, target, 'b-', label='目标位置', linewidth=1.5, alpha=0.8)
    ax1.plot(time, actual, 'r-', label='实际位置', linewidth=1.5, alpha=0.8)
    ax1.set_xlabel('时间 (s)')
    ax1.set_ylabel('位置 (度)')
    ax1.set_title('正弦波跟踪曲线')
    ax1.legend(loc='upper right')
    ax1.grid(True, alpha=0.3)
    
    # 2. 位置跟踪曲线（局部放大，显示2个周期）
    ax2 = axes[0, 1]
    # 取中间部分的2个周期
    total_time = time.max()
    mid_start = total_time * 0.3
    mid_end = total_time * 0.7
    mask = (time >= mid_start) & (time <= mid_end)
    
    ax2.plot(time[mask], target[mask], 'b-', label='目标位置', linewidth=2)
    ax2.plot(time[mask], actual[mask], 'r--', label='实际位置', linewidth=2)
    ax2.set_xlabel('时间 (s)')
    ax2.set_ylabel('位置 (度)')
    ax2.set_title('跟踪曲线（局部放大）')
    ax2.legend(loc='upper right')
    ax2.grid(True, alpha=0.3)
    
    # 3. 跟踪误差曲线
    ax3 = axes[1, 0]
    ax3.plot(time, error, 'g-', linewidth=1)
    ax3.axhline(y=0, color='k', linestyle='--', alpha=0.5)
    ax3.axhline(y=results['mean_error'], color='r', linestyle='--', 
                label=f"平均误差: {results['mean_error']:.4f}°", alpha=0.8)
    ax3.fill_between(time, results['mean_error'] - results['std_error'], 
                     results['mean_error'] + results['std_error'], 
                     alpha=0.2, color='red', label=f"标准差: ±{results['std_error']:.4f}°")
    ax3.set_xlabel('时间 (s)')
    ax3.set_ylabel('跟踪误差 (度)')
    ax3.set_title('跟踪误差')
    ax3.legend(loc='upper right')
    ax3.grid(True, alpha=0.3)
    
    # 4. 误差分布直方图
    ax4 = axes[1, 1]
    ax4.hist(error, bins=50, density=True, alpha=0.7, color='green', edgecolor='black')
    ax4.axvline(x=results['mean_error'], color='r', linestyle='--', 
                label=f"均值: {results['mean_error']:.4f}°")
    ax4.set_xlabel('跟踪误差 (度)')
    ax4.set_ylabel('概率密度')
    ax4.set_title('误差分布')
    ax4.legend()
    ax4.grid(True, alpha=0.3)
    
    # 5. 相位图（实际位置 vs 目标位置）
    ax5 = axes[2, 0]
    ax5.plot(target, actual, 'b-', linewidth=0.5, alpha=0.6)
    # 理想跟踪线
    min_val = min(target.min(), actual.min())
    max_val = max(target.max(), actual.max())
    ax5.plot([min_val, max_val], [min_val, max_val], 'r--', 
             label='理想跟踪', linewidth=2)
    ax5.set_xlabel('目标位置 (度)')
    ax5.set_ylabel('实际位置 (度)')
    ax5.set_title('相位图（Lissajous图）')
    ax5.legend()
    ax5.grid(True, alpha=0.3)
    ax5.axis('equal')
    
    # 6. 性能指标文本
    ax6 = axes[2, 1]
    ax6.axis('off')
    
    text_content = f"""
╔══════════════════════════════════════════╗
║       正弦波伺服跟踪性能分析报告         ║
╠══════════════════════════════════════════╣
║  基本信息                                ║
║  ├─ 测试时长: {results['test_duration']:.2f} 秒
║  ├─ 采样点数: {results['sample_count']}
║  └─ 目标幅值: {results['target_amplitude']:.2f}°
║                                          ║
║  跟踪误差分析                            ║
║  ├─ 平均误差: {results['mean_error']:.4f}°
║  ├─ 误差标准差: {results['std_error']:.4f}°
║  ├─ 最大误差: {results['max_error']:.4f}°
║  ├─ 最小误差: {results['min_error']:.4f}°
║  ├─ 误差峰峰值: {results['error_peak_to_peak']:.4f}°
║  ├─ RMSE: {results['rmse']:.4f}°
║  └─ MAE: {results['mae']:.4f}°
║                                          ║
║  动态响应分析                            ║
║  ├─ 相位延迟: {results['phase_delay_time']*1000:.2f} ms
║  ├─ 幅值比: {results['amplitude_ratio']:.4f}
║  └─ 实际幅值: {results['actual_amplitude']:.2f}°
╚══════════════════════════════════════════╝
    """
    
    ax6.text(0.05, 0.95, text_content, transform=ax6.transAxes, 
             fontsize=10, verticalalignment='top', fontfamily='monospace',
             bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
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
