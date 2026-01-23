#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂关节精度测试数据分析与可视化脚本
功能：读取测试数据CSV文件，生成误差分析图表
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
import sys
import os

# 设置中文字体支持
plt.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans', 'Arial Unicode MS']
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

def analyze_joint(data, joint_num=1):
    """分析指定关节的跟踪性能"""
    
    target_col = f'target_j{joint_num}'
    actual_col = f'actual_j{joint_num}'
    
    if target_col not in data.columns or actual_col not in data.columns:
        print(f"错误：数据中不存在关节 {joint_num} 的数据列")
        return None
    
    # 计算误差
    error = data[actual_col] - data[target_col]
    
    # 统计信息
    stats = {
        '平均误差 (度)': error.mean(),
        '标准差 (度)': error.std(),
        '最大误差 (度)': error.max(),
        '最小误差 (度)': error.min(),
        '均方根误差 RMSE (度)': np.sqrt((error**2).mean()),
        '绝对误差平均值 MAE (度)': np.abs(error).mean(),
        '最大绝对误差 (度)': np.abs(error).max()
    }
    
    print(f"\n========== 关节 {joint_num} 统计分析 ==========")
    for key, value in stats.items():
        print(f"{key}: {value:.4f}")
    print("=" * 50)
    
    return {
        'timestamp': data['timestamp'].values,
        'target': data[target_col].values,
        'actual': data[actual_col].values,
        'error': error.values,
        'stats': stats
    }

def plot_analysis(analysis_data, joint_num=1, output_file=None):
    """绘制分析图表"""
    
    if analysis_data is None:
        print("错误：分析数据为空")
        return
    
    timestamp = analysis_data['timestamp']
    target = analysis_data['target']
    actual = analysis_data['actual']
    error = analysis_data['error']
    
    # 创建图形
    fig = plt.figure(figsize=(16, 10))
    gs = GridSpec(3, 2, figure=fig, hspace=0.3, wspace=0.3)
    
    # 1. 目标位置 vs 实际位置对比图
    ax1 = fig.add_subplot(gs[0, :])
    ax1.plot(timestamp, target, 'b-', linewidth=1.5, label='目标位置', alpha=0.8)
    ax1.plot(timestamp, actual, 'r--', linewidth=1.2, label='实际位置', alpha=0.8)
    ax1.set_xlabel('时间 (秒)', fontsize=12)
    ax1.set_ylabel('关节角度 (度)', fontsize=12)
    ax1.set_title(f'关节 {joint_num} - 目标位置 vs 实际位置', fontsize=14, fontweight='bold')
    ax1.legend(fontsize=11)
    ax1.grid(True, alpha=0.3)
    
    # 2. 跟踪误差时域图
    ax2 = fig.add_subplot(gs[1, :])
    ax2.plot(timestamp, error, 'g-', linewidth=1, alpha=0.7)
    ax2.axhline(y=0, color='k', linestyle='--', linewidth=1)
    ax2.axhline(y=error.mean(), color='r', linestyle='--', linewidth=1, 
                label=f'平均误差: {error.mean():.4f}°')
    ax2.fill_between(timestamp, 
                      error.mean() - error.std(), 
                      error.mean() + error.std(), 
                      alpha=0.2, color='red', 
                      label=f'±1σ: {error.std():.4f}°')
    ax2.set_xlabel('时间 (秒)', fontsize=12)
    ax2.set_ylabel('跟踪误差 (度)', fontsize=12)
    ax2.set_title(f'关节 {joint_num} - 跟踪误差时域图', fontsize=14, fontweight='bold')
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3)
    
    # 3. 误差直方图
    ax3 = fig.add_subplot(gs[2, 0])
    n, bins, patches = ax3.hist(error, bins=50, color='steelblue', 
                                 edgecolor='black', alpha=0.7)
    ax3.axvline(x=error.mean(), color='r', linestyle='--', linewidth=2, 
                label=f'均值: {error.mean():.4f}°')
    ax3.set_xlabel('误差 (度)', fontsize=12)
    ax3.set_ylabel('频次', fontsize=12)
    ax3.set_title(f'关节 {joint_num} - 误差分布直方图', fontsize=13, fontweight='bold')
    ax3.legend(fontsize=10)
    ax3.grid(True, alpha=0.3, axis='y')
    
    # 4. 相关性散点图
    ax4 = fig.add_subplot(gs[2, 1])
    ax4.scatter(target, actual, alpha=0.3, s=10, c='blue')
    
    # 绘制理想跟踪线（y=x）
    min_val = min(target.min(), actual.min())
    max_val = max(target.max(), actual.max())
    ax4.plot([min_val, max_val], [min_val, max_val], 'r--', linewidth=2, 
             label='理想跟踪 (y=x)')
    
    # 计算相关系数
    correlation = np.corrcoef(target, actual)[0, 1]
    
    ax4.set_xlabel('目标位置 (度)', fontsize=12)
    ax4.set_ylabel('实际位置 (度)', fontsize=12)
    ax4.set_title(f'关节 {joint_num} - 目标 vs 实际相关性\n相关系数 R² = {correlation**2:.6f}', 
                  fontsize=13, fontweight='bold')
    ax4.legend(fontsize=10)
    ax4.grid(True, alpha=0.3)
    ax4.axis('equal')
    
    plt.suptitle(f'机械臂关节 {joint_num} 精度测试分析报告', 
                 fontsize=16, fontweight='bold', y=0.98)
    
    # 先显示图像（阻塞，等待用户关闭窗口）
    print("\n正在显示图表窗口，请查看分析结果...")
    print("提示：可以使用鼠标缩放、平移查看图表详情")
    print("关闭窗口后将继续保存图像文件\n")
    plt.show()
    
    # 用户关闭窗口后保存图像
    if output_file is None:
        output_file = f'joint_{joint_num}_precision_analysis.png'
    
    # 重新绘制以保存（因为show()之后需要重新绘制）
    fig.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"图表已保存为: {output_file}")

def plot_multi_joint_comparison(data, output_file='multi_joint_comparison.png'):
    """绘制多关节对比图"""
    
    fig, axes = plt.subplots(3, 2, figsize=(16, 12))
    fig.suptitle('所有关节跟踪性能对比', fontsize=16, fontweight='bold')
    
    for i in range(6):
        joint_num = i + 1
        ax = axes[i // 2, i % 2]
        
        target_col = f'target_j{joint_num}'
        actual_col = f'actual_j{joint_num}'
        
        if target_col in data.columns and actual_col in data.columns:
            timestamp = data['timestamp'].values
            target = data[target_col].values
            actual = data[actual_col].values
            error = actual - target
            
            # 绘制目标和实际位置
            ax.plot(timestamp, target, 'b-', linewidth=1, label='目标', alpha=0.7)
            ax.plot(timestamp, actual, 'r--', linewidth=1, label='实际', alpha=0.7)
            
            ax.set_xlabel('时间 (秒)', fontsize=10)
            ax.set_ylabel('角度 (度)', fontsize=10)
            ax.set_title(f'关节 {joint_num} (RMSE: {np.sqrt((error**2).mean()):.4f}°)', 
                        fontsize=12, fontweight='bold')
            ax.legend(fontsize=9)
            ax.grid(True, alpha=0.3)
        else:
            ax.text(0.5, 0.5, '无数据', ha='center', va='center', 
                   transform=ax.transAxes, fontsize=14)
            ax.set_title(f'关节 {joint_num}', fontsize=12)
    
    plt.tight_layout()
    
    # 先显示图像
    print("\n正在显示多关节对比图...")
    print("关闭窗口后将继续保存图像文件\n")
    plt.show()
    
    # 保存图像
    fig.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"多关节对比图已保存为: {output_file}")

def generate_report(data, joint_num=1, output_file=None):
    """生成完整的分析报告"""
    
    if output_file is None:
        output_file = f'joint_{joint_num}_test_report.txt'
    
    analysis = analyze_joint(data, joint_num)
    
    if analysis is None:
        return
    
    with open(output_file, 'w', encoding='utf-8') as f:
        f.write("=" * 60 + "\n")
        f.write(f"机械臂关节 {joint_num} 精度测试报告\n")
        f.write("=" * 60 + "\n\n")
        
        f.write(f"测试时长: {data['timestamp'].max():.2f} 秒\n")
        f.write(f"数据点数: {len(data)}\n")
        f.write(f"采样频率: {len(data) / data['timestamp'].max():.2f} Hz\n\n")
        
        f.write("统计结果:\n")
        f.write("-" * 60 + "\n")
        for key, value in analysis['stats'].items():
            f.write(f"{key:30s}: {value:10.6f}\n")
        f.write("-" * 60 + "\n\n")
        
        # 添加性能评级
        rmse = analysis['stats']['均方根误差 RMSE (度)']
        f.write("性能评级:\n")
        if rmse < 0.1:
            rating = "优秀"
        elif rmse < 0.5:
            rating = "良好"
        elif rmse < 1.0:
            rating = "一般"
        else:
            rating = "需改进"
        f.write(f"根据RMSE值 ({rmse:.4f}°)，该关节跟踪性能评级为: {rating}\n\n")
        
        f.write("=" * 60 + "\n")
    
    print(f"测试报告已保存为: {output_file}")

def main():
    """主函数"""
    
    # 检查命令行参数
    if len(sys.argv) < 2:
        print("用法: python3 analyze_precision_test.py <csv_file_or_directory> [joint_number]")
        print("示例1: python3 analyze_precision_test.py data/20260123_095030_joint1/")
        print("示例2: python3 analyze_precision_test.py data/20260123_095030_joint1/joint_precision_test_j1_5Hz.csv 1")
        
        # 尝试在data目录下查找最新的测试数据
        data_base_dir = '/home/xuhongwei/AUBO_i10/aubo_i10_sdk_control/data'
        if os.path.exists(data_base_dir):
            # 获取所有子目录，按修改时间排序
            subdirs = [os.path.join(data_base_dir, d) for d in os.listdir(data_base_dir) 
                      if os.path.isdir(os.path.join(data_base_dir, d))]
            if subdirs:
                latest_dir = max(subdirs, key=os.path.getmtime)
                print(f"\n找到最新测试目录: {latest_dir}")
                
                # 在该目录下查找CSV文件
                csv_files = [f for f in os.listdir(latest_dir) 
                           if f.endswith('.csv') and f.startswith('joint_precision_test')]
                if csv_files:
                    csv_file = os.path.join(latest_dir, csv_files[0])
                    print(f"使用数据文件: {csv_file}\n")
                    output_dir = latest_dir
                else:
                    print("错误：在最新目录中没有找到测试数据文件")
                    return
            else:
                print("\n错误：data目录下没有找到测试数据")
                return
        else:
            print(f"\n错误：数据目录不存在: {data_base_dir}")
            return
    else:
        input_path = sys.argv[1]
        
        # 判断输入是文件还是目录
        if os.path.isdir(input_path):
            # 输入是目录，查找其中的CSV文件
            output_dir = input_path
            csv_files = [f for f in os.listdir(input_path) 
                        if f.endswith('.csv') and f.startswith('joint_precision_test')]
            if not csv_files:
                print(f"错误：目录 {input_path} 中没有找到测试数据文件")
                return
            csv_file = os.path.join(input_path, csv_files[0])
            print(f"在目录中找到数据文件: {csv_file}")
        else:
            # 输入是文件
            csv_file = input_path
            output_dir = os.path.dirname(csv_file) if os.path.dirname(csv_file) else '.'
    
    # 获取要分析的关节编号
    joint_num = 1
    if len(sys.argv) >= 3:
        joint_num = int(sys.argv[2])
    else:
        # 尝试从文件名中提取关节编号
        import re
        match = re.search(r'_j(\d+)_', os.path.basename(csv_file))
        if match:
            joint_num = int(match.group(1))
            print(f"从文件名中识别到测试关节: Joint {joint_num}")
        # 尝试从目录名中提取
        elif 'joint' in output_dir:
            match = re.search(r'joint(\d+)', os.path.basename(output_dir))
            if match:
                joint_num = int(match.group(1))
                print(f"从目录名中识别到测试关节: Joint {joint_num}")
    
    # 加载数据
    data = load_data(csv_file)
    if data is None:
        return
    
    # 分析数据
    analysis = analyze_joint(data, joint_num)
    
    # 设置输出文件路径（保存到测试数据所在目录）
    output_plot = os.path.join(output_dir, f'joint_{joint_num}_precision_analysis.png')
    output_report = os.path.join(output_dir, f'joint_{joint_num}_test_report.txt')
    multi_output = os.path.join(output_dir, 'all_joints_comparison.png')
    
    # 绘制分析图表（会先弹出显示，关闭后保存）
    plot_analysis(analysis, joint_num, output_plot)
    
    # 生成文本报告
    generate_report(data, joint_num, output_report)
    
    # 绘制所有关节对比图（会先弹出显示，关闭后保存）
    plot_multi_joint_comparison(data, multi_output)
    
    print("\n" + "="*60)
    print(f"所有分析完成！结果已保存到: {output_dir}")
    print("="*60)

if __name__ == "__main__":
    main()
