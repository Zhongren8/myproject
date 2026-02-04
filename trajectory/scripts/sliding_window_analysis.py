#!/usr/bin/env python3
"""
轨迹跟踪精度分析 - 滑动窗口匹配算法
对于每个实际轨迹点，在理想轨迹中使用滑动窗口找到最近点
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import sys
import os
import re
from datetime import datetime

def load_ideal_trajectory(filename):
    """加载理想轨迹（格式：timestamp,x,y,z,roll,pitch,yaw，无表头，单位米和弧度）"""
    if not os.path.exists(filename):
        print(f"错误：文件不存在 {filename}")
        return None
    
    try:
        # 读取CSV，没有表头，包含timestamp
        df = pd.read_csv(filename, header=None, 
                        names=['timestamp', 'x', 'y', 'z', 'roll', 'pitch', 'yaw'])
        # 数据已经是米为单位，不需要转换
        
        print(f"✓ 加载理想轨迹：{len(df)} 个点")
        return df
    except Exception as e:
        print(f"错误：无法读取文件 {e}")
        return None

def load_actual_trajectory(filename):
    """加载实际轨迹数据（格式：timestamp,x,y,z,roll,pitch,yaw，无表头）"""
    if not os.path.exists(filename):
        print(f"错误：文件不存在 {filename}")
        return None
    
    try:
        # 读取CSV，没有表头
        df = pd.read_csv(filename, header=None,
                        names=['timestamp', 'x', 'y', 'z', 'roll', 'pitch', 'yaw'])
        print(f"✓ 加载实际轨迹：{len(df)} 个点")
        return df
    except Exception as e:
        print(f"错误：无法读取文件 {e}")
        return None

def find_trajectory_start(actual_traj, ideal_traj, search_window=300, stabilization_offset=0):
    """
    识别轨迹起点：找到实际数据中最接近理想轨迹第一个点的位置
    
    参数:
        actual_traj: 实际轨迹DataFrame (x, y, z, roll, pitch, yaw)
        ideal_traj: 理想轨迹DataFrame (x, y, z, roll, pitch, yaw)
        search_window: 在实际轨迹前多少个点中搜索起点
        stabilization_offset: 找到起点后额外跳过的点数（用于跳过过渡段）
    
    返回:
        起点索引
    """
    # 理想轨迹的第一个点
    ideal_start = ideal_traj.iloc[0][['x', 'y', 'z']].values
    
    # 在实际轨迹的前search_window个点中搜索
    search_end = min(search_window, len(actual_traj))
    actual_points = actual_traj.iloc[:search_end][['x', 'y', 'z']].values
    
    # 计算距离
    distances = np.linalg.norm(actual_points - ideal_start, axis=1)
    
    # 找到最近点
    matched_idx = np.argmin(distances)
    min_distance = distances[matched_idx]
    
    # 应用稳定化偏移
    start_idx = matched_idx + stabilization_offset
    
    print(f"\n轨迹起点识别:")
    print(f"  理想起点: x={ideal_start[0]:.4f}, y={ideal_start[1]:.4f}, z={ideal_start[2]:.4f}")
    print(f"  匹配点索引: {matched_idx}, 距离={min_distance*1000:.2f}mm")
    if stabilization_offset > 0:
        print(f"  稳定化偏移: +{stabilization_offset} 个点（跳过过渡段）")
        print(f"  最终起点索引: {start_idx}")
    else:
        print(f"  实际起点: 索引={start_idx}")
    print(f"  总共丢弃前 {start_idx} 个点")
    
    return start_idx

def find_trajectory_end(actual_traj, ideal_traj, search_window=None):
    """
    识别实际轨迹中与理想轨迹终点对应的位置，用于裁剪退出点
    
    参数:
        actual_traj: 实际轨迹DataFrame
        ideal_traj: 理想轨迹DataFrame
        search_window: 从末尾搜索的窗口大小，如果为None则自动设置为实际轨迹的20%
    
    返回:
        实际轨迹中应该作为终点的索引（裁剪后的最后一个点）
    """
    print("\n识别轨迹终点（裁剪退出点）...")
    
    # 自动计算搜索窗口（实际轨迹的20%，但至少150个点）
    if search_window is None:
        search_window = max(150, int(len(actual_traj) * 0.20))
    
    # 获取理想轨迹的终点
    ideal_end_point = ideal_traj[['x', 'y', 'z']].iloc[-1].values
    
    # 在实际轨迹的末尾搜索
    search_start = max(0, len(actual_traj) - search_window)
    search_region = actual_traj.iloc[search_start:]
    actual_points = search_region[['x', 'y', 'z']].values
    
    # 计算搜索区域内所有点到理想终点的距离
    distances = np.linalg.norm(actual_points - ideal_end_point, axis=1)
    
    # 找到最接近的点
    min_idx_in_region = np.argmin(distances)
    min_distance = distances[min_idx_in_region]
    end_idx = search_start + min_idx_in_region
    
    print(f"  搜索窗口: 最后 {search_window} 个点 (索引 {search_start} ~ {len(actual_traj)-1})")
    print(f"  理想轨迹终点: x={ideal_end_point[0]:.4f}, y={ideal_end_point[1]:.4f}, z={ideal_end_point[2]:.4f}")
    print(f"  匹配到的实际轨迹点: 索引 {end_idx}, 距离={min_distance*1000:.2f}mm")
    print(f"  将裁剪掉末尾 {len(actual_traj) - end_idx - 1} 个点（退出点移动）")
    
    return end_idx

def calculate_sliding_window_errors(ideal_traj, actual_traj, window_size=None):
    """
    使用改进的滑动窗口计算每个实际点的最小误差
    采用多次迭代优化、自适应窗口和综合距离度量提高对齐精度
    
    参数:
        ideal_traj: 理想轨迹DataFrame (x, y, z, roll, pitch, yaw)
        actual_traj: 实际轨迹DataFrame (actual_x, actual_y, actual_z, roll, pitch, yaw)
        window_size: 滑动窗口大小，如果为None则自动计算
    
    返回:
        包含误差信息的DataFrame
    """
    n_ideal = len(ideal_traj)
    n_actual = len(actual_traj)
    
    # 自动计算窗口大小（采用更小的窗口以提高精度，10%）
    if window_size is None:
        window_size = max(int(n_ideal * 0.10), 30)
        window_size = min(window_size, n_ideal)  # 不超过总点数
    
    print(f"\n改进的滑动窗口匹配参数:")
    print(f"  理想轨迹点数: {n_ideal}")
    print(f"  实际轨迹点数: {n_actual}")
    print(f"  初始窗口大小: {window_size}")
    print(f"  窗口覆盖率: {window_size/n_ideal*100:.1f}%")
    print(f"  匹配策略: 多次迭代优化 + 自适应窗口 + 综合距离度量")
    
    # 提取理想轨迹的xyz坐标
    ideal_points = ideal_traj[['x', 'y', 'z']].values
    
    # 提取实际轨迹的xyz坐标（支持新格式和旧格式）
    if 'actual_x' in actual_traj.columns:
        actual_points = actual_traj[['actual_x', 'actual_y', 'actual_z']].values
    else:
        actual_points = actual_traj[['x', 'y', 'z']].values
    
    # 存储结果
    results = {
        'timestamp': actual_traj['timestamp'].values,
        'actual_x': actual_points[:, 0],
        'actual_y': actual_points[:, 1],
        'actual_z': actual_points[:, 2],
        'matched_ideal_x': np.zeros(n_actual),
        'matched_ideal_y': np.zeros(n_actual),
        'matched_ideal_z': np.zeros(n_actual),
        'matched_index': np.zeros(n_actual, dtype=int),
        'error_x': np.zeros(n_actual),
        'error_y': np.zeros(n_actual),
        'error_z': np.zeros(n_actual),
        'error_distance': np.zeros(n_actual)
    }
    
    # 如果有姿态数据，也记录
    if 'roll' in actual_traj.columns:
        results['actual_roll'] = actual_traj['roll'].values
        results['actual_pitch'] = actual_traj['pitch'].values
        results['actual_yaw'] = actual_traj['yaw'].values
        results['matched_ideal_roll'] = np.zeros(n_actual)
        results['matched_ideal_pitch'] = np.zeros(n_actual)
        results['matched_ideal_yaw'] = np.zeros(n_actual)
        results['error_roll'] = np.zeros(n_actual)
        results['error_pitch'] = np.zeros(n_actual)
        results['error_yaw'] = np.zeros(n_actual)
    
    print("\n开始改进的滑动窗口匹配...")
    
    # 用于追踪前一个匹配的索引，保证单调性
    last_matched_idx = 0
    
    # 对每个实际轨迹点进行滑动窗口匹配
    progress_interval = max(1, n_actual // 20)  # 每5%显示一次进度
    for i in range(n_actual):
        if i % progress_interval == 0:
            progress = (i / n_actual) * 100
            print(f"  匹配进度: {progress:.1f}% ({i}/{n_actual})")
        
        actual_point = actual_points[i]
        
        # 改进1: 使用前一个匹配点作为起始估计（保证单调性和连续性）
        if i == 0:
            estimated_idx = int((i / n_actual) * n_ideal)
        else:
            # 基于前一个匹配点，估计前进步长
            step = max(1, int(n_ideal / n_actual))
            estimated_idx = min(last_matched_idx + step, n_ideal - 1)
        
        # 改进2: 自适应窗口 - 在估计点附近使用较小窗口，提高精度
        adaptive_window = max(window_size // 2, 20)
        
        # 定义窗口范围（从上一个匹配点开始向前搜索，允许小幅回退）
        window_start = max(0, last_matched_idx - 5)  # 允许小幅回退
        window_end = min(n_ideal, estimated_idx + adaptive_window)
        
        # 确保窗口至少有一定大小
        if window_end - window_start < adaptive_window:
            window_end = min(n_ideal, window_start + adaptive_window)
        
        # 在窗口内搜索最近点
        window_points = ideal_points[window_start:window_end]
        
        # 仅使用位置距离进行匹配（不考虑姿态）
        distances = np.linalg.norm(window_points - actual_point, axis=1)
        
        # 找到最小距离及其索引
        min_dist_in_window = np.argmin(distances)
        min_distance = distances[min_dist_in_window]  # 位置距离
        matched_idx = window_start + min_dist_in_window
        
        # 更新上一个匹配索引
        last_matched_idx = matched_idx
        
        # 保存匹配结果
        results['matched_ideal_x'][i] = ideal_points[matched_idx, 0]
        results['matched_ideal_y'][i] = ideal_points[matched_idx, 1]
        results['matched_ideal_z'][i] = ideal_points[matched_idx, 2]
        results['matched_index'][i] = matched_idx
        
        # 计算位置误差
        results['error_x'][i] = actual_point[0] - ideal_points[matched_idx, 0]
        results['error_y'][i] = actual_point[1] - ideal_points[matched_idx, 1]
        results['error_z'][i] = actual_point[2] - ideal_points[matched_idx, 2]
        results['error_distance'][i] = min_distance
        
        # 如果有姿态数据，也匹配并计算姿态误差
        if 'actual_roll' in results:
            ideal_row = ideal_traj.iloc[matched_idx]
            results['matched_ideal_roll'][i] = ideal_row['roll']
            results['matched_ideal_pitch'][i] = ideal_row['pitch']
            results['matched_ideal_yaw'][i] = ideal_row['yaw']
            
            # 计算姿态误差的最小角度差（考虑周期性）
            def angle_difference(a1, a2):
                """计算两个角度的最小差值（考虑2π周期性）"""
                diff = a1 - a2
                # 归一化到[-π, π]
                while diff > np.pi:
                    diff -= 2 * np.pi
                while diff < -np.pi:
                    diff += 2 * np.pi
                return diff
            
            results['error_roll'][i] = angle_difference(results['actual_roll'][i], ideal_row['roll'])
            results['error_pitch'][i] = angle_difference(results['actual_pitch'][i], ideal_row['pitch'])
            results['error_yaw'][i] = angle_difference(results['actual_yaw'][i], ideal_row['yaw'])
    
    print("✓ 滑动窗口匹配完成")
    
    return pd.DataFrame(results)

def plot_3d_trajectory_comparison(results_df, ideal_traj, output_dir):
    """绘制3D轨迹对比图（双子图）
    
    Args:
        results_df: 匹配结果DataFrame
        ideal_traj: 完整的理想轨迹DataFrame
        output_dir: 输出目录
    """
    from mpl_toolkits.mplot3d import Axes3D
    
    # 创建包含两个3D子图的figure
    fig = plt.figure(figsize=(20, 9))
    
    # ========== 第一张图：完整理想轨迹 vs 实际轨迹 ==========
    ax1 = fig.add_subplot(121, projection='3d')
    
    # 绘制完整的理想轨迹
    ax1.plot(ideal_traj['x'].values, 
            ideal_traj['y'].values, 
            ideal_traj['z'].values,
            label='Ideal Trajectory (Full)', linewidth=2.5, color='blue', alpha=0.8)
    
    # 绘制实际轨迹
    ax1.plot(results_df['actual_x'], 
            results_df['actual_y'], 
            results_df['actual_z'],
            label='Actual Trajectory', linewidth=2.5, color='red', alpha=0.8)
    
    # 标记起点和终点
    ax1.scatter(ideal_traj['x'].iloc[0], 
               ideal_traj['y'].iloc[0], 
               ideal_traj['z'].iloc[0],
               color='green', s=100, marker='o', label='Start Point')
    ax1.scatter(ideal_traj['x'].iloc[-1], 
               ideal_traj['y'].iloc[-1], 
               ideal_traj['z'].iloc[-1],
               color='purple', s=100, marker='s', label='End Point')
    
    ax1.set_xlabel('X (m)', fontsize=11, fontweight='bold')
    ax1.set_ylabel('Y (m)', fontsize=11, fontweight='bold')
    ax1.set_zlabel('Z (m)', fontsize=11, fontweight='bold')
    ax1.set_title('Original: Full Ideal vs Actual', fontsize=13, fontweight='bold')
    ax1.legend(fontsize=10)
    ax1.grid(True, alpha=0.3)
    
    # ========== 第二张图：匹配到的理想点 vs 实际轨迹 ==========
    ax2 = fig.add_subplot(122, projection='3d')
    
    # 绘制匹配到的理想点（散点图，显示哪些点被匹配）
    ax2.scatter(results_df['matched_ideal_x'], 
               results_df['matched_ideal_y'], 
               results_df['matched_ideal_z'],
               label='Matched Ideal Points', s=30, color='blue', alpha=0.6, marker='o')
    
    # 绘制实际轨迹
    ax2.plot(results_df['actual_x'], 
            results_df['actual_y'], 
            results_df['actual_z'],
            label='Actual Trajectory', linewidth=2.5, color='red', alpha=0.8)
    
    # 标记起点和终点
    ax2.scatter(results_df['matched_ideal_x'].iloc[0], 
               results_df['matched_ideal_y'].iloc[0], 
               results_df['matched_ideal_z'].iloc[0],
               color='green', s=100, marker='o', label='Start Point')
    ax2.scatter(results_df['matched_ideal_x'].iloc[-1], 
               results_df['matched_ideal_y'].iloc[-1], 
               results_df['matched_ideal_z'].iloc[-1],
               color='purple', s=100, marker='s', label='End Point')
    
    ax2.set_xlabel('X (m)', fontsize=11, fontweight='bold')
    ax2.set_ylabel('Y (m)', fontsize=11, fontweight='bold')
    ax2.set_zlabel('Z (m)', fontsize=11, fontweight='bold')
    ax2.set_title('Matched: Matched Ideal Points vs Actual', fontsize=13, fontweight='bold')
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3)
    
    # 设置相同的轴范围和视角
    max_range = np.array([
        results_df['actual_x'].max() - results_df['actual_x'].min(),
        results_df['actual_y'].max() - results_df['actual_y'].min(),
        results_df['actual_z'].max() - results_df['actual_z'].min()
    ]).max() / 2.0
    
    mid_x = (results_df['actual_x'].max() + results_df['actual_x'].min()) * 0.5
    mid_y = (results_df['actual_y'].max() + results_df['actual_y'].min()) * 0.5
    mid_z = (results_df['actual_z'].max() + results_df['actual_z'].min()) * 0.5
    
    for ax in [ax1, ax2]:
        ax.set_xlim(mid_x - max_range, mid_x + max_range)
        ax.set_ylim(mid_y - max_range, mid_y + max_range)
        ax.set_zlim(mid_z - max_range, mid_z + max_range)
        ax.view_init(elev=20, azim=45)
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, '3d_trajectory_comparison.png'), dpi=300, bbox_inches='tight')
    print("✓ Saved 3D trajectory comparison plot")
    plt.show()

def plot_orientation_errors(results_df, output_dir):
    """绘制姿态误差图"""
    if 'error_roll' not in results_df.columns:
        return
    
    fig, axes = plt.subplots(3, 1, figsize=(14, 10))
    fig.suptitle('Orientation Tracking Errors', fontsize=16, fontweight='bold')
    
    # Roll误差
    ax1 = axes[0]
    error_roll_deg = np.rad2deg(results_df['error_roll'])
    ax1.plot(results_df['timestamp'], error_roll_deg, linewidth=1.5, color='red')
    ax1.axhline(y=0, color='black', linestyle='--', linewidth=0.8, alpha=0.5)
    ax1.grid(True, alpha=0.3)
    ax1.set_ylabel('Roll Error (°)', fontsize=11)
    ax1.set_title('Roll Angle Error')
    stats = f'Mean: {np.mean(np.abs(error_roll_deg)):.3f}°\nMax: {np.max(np.abs(error_roll_deg)):.3f}°'
    ax1.text(0.02, 0.98, stats, transform=ax1.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Pitch误差
    ax2 = axes[1]
    error_pitch_deg = np.rad2deg(results_df['error_pitch'])
    ax2.plot(results_df['timestamp'], error_pitch_deg, linewidth=1.5, color='green')
    ax2.axhline(y=0, color='black', linestyle='--', linewidth=0.8, alpha=0.5)
    ax2.grid(True, alpha=0.3)
    ax2.set_ylabel('Pitch Error (°)', fontsize=11)
    ax2.set_title('Pitch Angle Error')
    stats = f'Mean: {np.mean(np.abs(error_pitch_deg)):.3f}°\nMax: {np.max(np.abs(error_pitch_deg)):.3f}°'
    ax2.text(0.02, 0.98, stats, transform=ax2.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Yaw误差
    ax3 = axes[2]
    error_yaw_deg = np.rad2deg(results_df['error_yaw'])
    ax3.plot(results_df['timestamp'], error_yaw_deg, linewidth=1.5, color='blue')
    ax3.axhline(y=0, color='black', linestyle='--', linewidth=0.8, alpha=0.5)
    ax3.grid(True, alpha=0.3)
    ax3.set_xlabel('Time (s)', fontsize=11)
    ax3.set_ylabel('Yaw Error (°)', fontsize=11)
    ax3.set_title('Yaw Angle Error')
    stats = f'Mean: {np.mean(np.abs(error_yaw_deg)):.3f}°\nMax: {np.max(np.abs(error_yaw_deg)):.3f}°'
    ax3.text(0.02, 0.98, stats, transform=ax3.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'orientation_errors.png'), dpi=300, bbox_inches='tight')
    print("✓ Saved orientation error plot")
    plt.show()

def plot_sliding_window_results(results_df, output_dir):
    """绘制滑动窗口匹配结果"""
    
    # 1. 位置误差图
    fig, axes = plt.subplots(2, 2, figsize=(16, 10))
    fig.suptitle('Sliding Window Matched Position Errors', fontsize=16, fontweight='bold')
    
    # X轴误差
    ax1 = axes[0, 0]
    error_x_mm = results_df['error_x'] * 1000
    ax1.plot(results_df['timestamp'], error_x_mm, linewidth=1.5, color='red')
    ax1.axhline(y=0, color='black', linestyle='--', linewidth=0.8, alpha=0.5)
    ax1.grid(True, alpha=0.3)
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('X-axis Error (mm)')
    ax1.set_title('X-axis Position Error')
    stats = f'Mean: {np.mean(np.abs(error_x_mm)):.3f}mm\nMax: {np.max(np.abs(error_x_mm)):.3f}mm'
    ax1.text(0.02, 0.98, stats, transform=ax1.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Y轴误差
    ax2 = axes[0, 1]
    error_y_mm = results_df['error_y'] * 1000
    ax2.plot(results_df['timestamp'], error_y_mm, linewidth=1.5, color='green')
    ax2.axhline(y=0, color='black', linestyle='--', linewidth=0.8, alpha=0.5)
    ax2.grid(True, alpha=0.3)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Y-axis Error (mm)')
    ax2.set_title('Y-axis Position Error')
    stats = f'Mean: {np.mean(np.abs(error_y_mm)):.3f}mm\nMax: {np.max(np.abs(error_y_mm)):.3f}mm'
    ax2.text(0.02, 0.98, stats, transform=ax2.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Z轴误差
    ax3 = axes[1, 0]
    error_z_mm = results_df['error_z'] * 1000
    ax3.plot(results_df['timestamp'], error_z_mm, linewidth=1.5, color='blue')
    ax3.axhline(y=0, color='black', linestyle='--', linewidth=0.8, alpha=0.5)
    ax3.grid(True, alpha=0.3)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Z-axis Error (mm)')
    ax3.set_title('Z-axis Position Error')
    stats = f'Mean: {np.mean(np.abs(error_z_mm)):.3f}mm\nMax: {np.max(np.abs(error_z_mm)):.3f}mm'
    ax3.text(0.02, 0.98, stats, transform=ax3.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # 总体位置误差
    ax4 = axes[1, 1]
    error_dist_mm = results_df['error_distance'] * 1000
    ax4.plot(results_df['timestamp'], error_dist_mm, linewidth=1.5, color='purple')
    ax4.grid(True, alpha=0.3)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Position Error (mm)')
    ax4.set_title('Overall Position Error (Euclidean Distance)')
    stats = f'Mean: {np.mean(error_dist_mm):.3f}mm\nMax: {np.max(error_dist_mm):.3f}mm\nRMS: {np.sqrt(np.mean(error_dist_mm**2)):.3f}mm'
    ax4.text(0.02, 0.98, stats, transform=ax4.transAxes,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'sliding_window_errors.png'), dpi=300, bbox_inches='tight')
    print("✓ Saved sliding window error plot")
    plt.show()
    
    # 2. 轨迹对比图
    fig = plt.figure(figsize=(15, 5))
    
    ax1 = fig.add_subplot(131)
    ax1.plot(results_df['timestamp'], results_df['matched_ideal_x'], 
             label='Ideal (Matched)', linewidth=1.5, color='blue', alpha=0.7)
    ax1.plot(results_df['timestamp'], results_df['actual_x'], 
             label='Actual', linewidth=1.5, color='red', alpha=0.7)
    ax1.grid(True, alpha=0.3)
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('X Coordinate (m)')
    ax1.set_title('X-axis Position Comparison')
    ax1.legend()
    
    ax2 = fig.add_subplot(132)
    ax2.plot(results_df['timestamp'], results_df['matched_ideal_y'], 
             label='Ideal (Matched)', linewidth=1.5, color='blue', alpha=0.7)
    ax2.plot(results_df['timestamp'], results_df['actual_y'], 
             label='Actual', linewidth=1.5, color='red', alpha=0.7)
    ax2.grid(True, alpha=0.3)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Y Coordinate (m)')
    ax2.set_title('Y-axis Position Comparison')
    ax2.legend()
    
    ax3 = fig.add_subplot(133)
    ax3.plot(results_df['timestamp'], results_df['matched_ideal_z'], 
             label='Ideal (Matched)', linewidth=1.5, color='blue', alpha=0.7)
    ax3.plot(results_df['timestamp'], results_df['actual_z'], 
             label='Actual', linewidth=1.5, color='red', alpha=0.7)
    ax3.grid(True, alpha=0.3)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Z Coordinate (m)')
    ax3.set_title('Z-axis Position Comparison')
    ax3.legend()
    
    plt.suptitle('Matched Ideal vs Actual Trajectory', fontsize=16, fontweight='bold')
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'sliding_window_comparison.png'), dpi=300, bbox_inches='tight')
    print("✓ Saved trajectory comparison plot")
    plt.show()
    
    # 3. 姿态对比图（新增）
    if 'actual_roll' in results_df.columns:
        fig = plt.figure(figsize=(15, 10))
        fig.suptitle('Matched Ideal vs Actual Orientation (RPY)', fontsize=16, fontweight='bold')
        
        # Roll对比
        ax1 = fig.add_subplot(311)
        ax1.plot(results_df['timestamp'], np.rad2deg(results_df['matched_ideal_roll']), 
                 label='Ideal Roll (Matched)', linewidth=1.5, color='blue', alpha=0.7)
        ax1.plot(results_df['timestamp'], np.rad2deg(results_df['actual_roll']), 
                 label='Actual Roll', linewidth=1.5, color='red', alpha=0.7)
        ax1.grid(True, alpha=0.3)
        ax1.set_ylabel('Roll Angle (°)', fontsize=11)
        ax1.set_title('Roll Angle Comparison')
        ax1.legend(fontsize=10)
        
        # Pitch对比
        ax2 = fig.add_subplot(312)
        ax2.plot(results_df['timestamp'], np.rad2deg(results_df['matched_ideal_pitch']), 
                 label='Ideal Pitch (Matched)', linewidth=1.5, color='blue', alpha=0.7)
        ax2.plot(results_df['timestamp'], np.rad2deg(results_df['actual_pitch']), 
                 label='Actual Pitch', linewidth=1.5, color='red', alpha=0.7)
        ax2.grid(True, alpha=0.3)
        ax2.set_ylabel('Pitch Angle (°)', fontsize=11)
        ax2.set_title('Pitch Angle Comparison')
        ax2.legend(fontsize=10)
        
        # Yaw对比
        ax3 = fig.add_subplot(313)
        ax3.plot(results_df['timestamp'], np.rad2deg(results_df['matched_ideal_yaw']), 
                 label='Ideal Yaw (Matched)', linewidth=1.5, color='blue', alpha=0.7)
        ax3.plot(results_df['timestamp'], np.rad2deg(results_df['actual_yaw']), 
                 label='Actual Yaw', linewidth=1.5, color='red', alpha=0.7)
        ax3.grid(True, alpha=0.3)
        ax3.set_xlabel('Time (s)', fontsize=11)
        ax3.set_ylabel('Yaw Angle (°)', fontsize=11)
        ax3.set_title('Yaw Angle Comparison')
        ax3.legend(fontsize=10)
        
        plt.tight_layout()
        plt.savefig(os.path.join(output_dir, 'orientation_comparison.png'), dpi=300, bbox_inches='tight')
        print("✓ Saved orientation comparison plot")
        plt.show()
    
    # 4. 匹配索引分布图
    fig, ax = plt.subplots(figsize=(12, 6))
    ax.plot(range(len(results_df)), results_df['matched_index'], 
            linewidth=1.5, color='green', marker='o', markersize=2, alpha=0.7)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('Actual Trajectory Point Index')
    ax.set_ylabel('Matched Ideal Trajectory Point Index')
    ax.set_title('Sliding Window Matching Index Distribution', fontsize=14, fontweight='bold')
    
    # 添加理想匹配线（1:1对应）
    ideal_ratio = len(results_df['matched_index'].unique()) / len(results_df)
    ax.plot([0, len(results_df)], [0, results_df['matched_index'].max()], 
            'r--', linewidth=1, alpha=0.5, label='Ideal 1:1 mapping')
    ax.legend()
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'sliding_window_matching.png'), dpi=300, bbox_inches='tight')
    print("✓ Saved matching distribution plot")
    plt.show()

def print_statistics(results_df):
    """打印统计信息"""
    print("\n" + "="*80)
    print("Sliding Window Matched Tracking Accuracy Statistics")
    print("="*80)
    
    # 位置误差统计
    error_x_mm = results_df['error_x'] * 1000
    error_y_mm = results_df['error_y'] * 1000
    error_z_mm = results_df['error_z'] * 1000
    error_dist_mm = results_df['error_distance'] * 1000
    
    print("\n【位置误差 (mm)】")
    print(f"{'Axis':<10} {'Mean Error':<18} {'Max Error':<18} {'RMS Error':<18}")
    print("-" * 80)
    print(f"{'X':<10} {np.mean(np.abs(error_x_mm)):<18.4f} {np.max(np.abs(error_x_mm)):<18.4f} {np.sqrt(np.mean(error_x_mm**2)):<18.4f}")
    print(f"{'Y':<10} {np.mean(np.abs(error_y_mm)):<18.4f} {np.max(np.abs(error_y_mm)):<18.4f} {np.sqrt(np.mean(error_y_mm**2)):<18.4f}")
    print(f"{'Z':<10} {np.mean(np.abs(error_z_mm)):<18.4f} {np.max(np.abs(error_z_mm)):<18.4f} {np.sqrt(np.mean(error_z_mm**2)):<18.4f}")
    print(f"{'Overall':<10} {np.mean(error_dist_mm):<18.4f} {np.max(error_dist_mm):<18.4f} {np.sqrt(np.mean(error_dist_mm**2)):<18.4f}")
    
    # 姿态误差统计（如果有）
    if 'error_roll' in results_df.columns:
        error_roll_deg = np.rad2deg(results_df['error_roll'])
        error_pitch_deg = np.rad2deg(results_df['error_pitch'])
        error_yaw_deg = np.rad2deg(results_df['error_yaw'])
        
        print("\n【姿态误差 (度)】")
        print(f"{'Axis':<10} {'Mean Error':<18} {'Max Error':<18} {'RMS Error':<18}")
        print("-" * 80)
        print(f"{'Roll':<10} {np.mean(np.abs(error_roll_deg)):<18.4f} {np.max(np.abs(error_roll_deg)):<18.4f} {np.sqrt(np.mean(error_roll_deg**2)):<18.4f}")
        print(f"{'Pitch':<10} {np.mean(np.abs(error_pitch_deg)):<18.4f} {np.max(np.abs(error_pitch_deg)):<18.4f} {np.sqrt(np.mean(error_pitch_deg**2)):<18.4f}")
        print(f"{'Yaw':<10} {np.mean(np.abs(error_yaw_deg)):<18.4f} {np.max(np.abs(error_yaw_deg)):<18.4f} {np.sqrt(np.mean(error_yaw_deg**2)):<18.4f}")
    
    print("\n" + "="*80)
    print("Matching Statistics")
    print("="*80)
    unique_matches = len(results_df['matched_index'].unique())
    print(f"Unique matched ideal points: {unique_matches} / {results_df['matched_index'].max() + 1}")
    print(f"Coverage: {unique_matches / (results_df['matched_index'].max() + 1) * 100:.2f}%")
    print("="*80)

def main():
    if len(sys.argv) > 2:
        ideal_file = sys.argv[1]
        actual_file = sys.argv[2]
        window_size = int(sys.argv[3]) if len(sys.argv) > 3 else None
    else:
        ideal_file = '/home/xuhongwei/AUBO_i10/trajectory/162956_gripper_top_target_trajectory.csv'
        actual_file = '/home/xuhongwei/AUBO_i10/trajectory/163051_gripper_top_actual_trajectory.csv'
        window_size = None
    
    # 从 ideal_file 文件名提取时间戳并创建输出目录
    ideal_basename = os.path.basename(ideal_file)
    # 提取时间戳 (HHMMSS格式)
    time_match = re.match(r'^(\d{6})_', ideal_basename)
    if time_match:
        time_str = time_match.group(1)
        # 解析为可读格式
        hour = time_str[0:2]
        minute = time_str[2:4]
        second = time_str[4:6]
        
        # 创建输出目录：trajectory/analysis_HHMMSS/
        trajectory_dir = os.path.dirname(ideal_file)
        output_dir = os.path.join(trajectory_dir, f'analysis_{time_str}')
        os.makedirs(output_dir, exist_ok=True)
        print(f"\n输出目录: {output_dir}")
    else:
        # 如果无法提取时间戳，使用默认目录
        output_dir = os.path.dirname(actual_file) or '.'
        print(f"\n警告: 无法从文件名提取时间戳，使用默认输出目录: {output_dir}")
    
    # 加载数据
    ideal_traj = load_ideal_trajectory(ideal_file)
    if ideal_traj is None:
        return 1
    
    actual_traj = load_actual_trajectory(actual_file)
    if actual_traj is None:
        return 1
    
    # 打印轨迹信息
    print(f"\n轨迹点数统计：")
    print(f"  理想轨迹: {len(ideal_traj)} 个点")
    print(f"  实际轨迹（原始）: {len(actual_traj)} 个点")
    print(f"  点数比例: {len(actual_traj)/len(ideal_traj):.2f}:1")
    
    # 识别并裁剪轨迹起点（去除pre_paint移动 + 过渡段）
    # 如果起点匹配距离>5mm，说明可能还在过渡段，额外跳过50个点（约1秒@50Hz）
    stabilization_offset = 50  # 可根据需要调整
    start_idx = find_trajectory_start(actual_traj, ideal_traj, stabilization_offset=stabilization_offset)
    actual_traj_trimmed_start = actual_traj.iloc[start_idx:].reset_index(drop=True)
    print(f"✓ 裁剪起点后实际轨迹：{len(actual_traj_trimmed_start)} 个点")
    
    # 识别并裁剪轨迹终点（去除退出点移动）
    end_idx = find_trajectory_end(actual_traj_trimmed_start, ideal_traj)
    actual_traj_trimmed = actual_traj_trimmed_start.iloc[:end_idx+1].reset_index(drop=True)
    print(f"✓ 裁剪终点后实际轨迹：{len(actual_traj_trimmed)} 个点")
    print(f"  最终点数比例: {len(actual_traj_trimmed)/len(ideal_traj):.2f}:1")
    print(f"  最终点数比例: {len(actual_traj_trimmed)/len(ideal_traj):.2f}:1")
    
    # 滑动窗口匹配
    results_df = calculate_sliding_window_errors(ideal_traj, actual_traj_trimmed, window_size)
    
    # 保存结果
    output_csv = os.path.join(output_dir, 'sliding_window_results.csv')
    results_df.to_csv(output_csv, index=False)
    print(f"\n✓ 匹配结果已保存到: {output_csv}")
    
    # 绘制图表
    print("\n开始绘制图表...")
    plot_3d_trajectory_comparison(results_df, ideal_traj, output_dir)
    plot_sliding_window_results(results_df, output_dir)
    plot_orientation_errors(results_df, output_dir)
    
    # 打印统计信息
    print_statistics(results_df)
    
    print(f"\n✓ 所有图表已保存到: {output_dir}")
    print("  - 3d_trajectory_comparison.png (3D trajectory comparison)")
    print("  - sliding_window_errors.png (Position errors)")
    print("  - sliding_window_comparison.png (Position trajectory comparison)")
    print("  - orientation_comparison.png (Orientation trajectory comparison - NEW)")
    print("  - sliding_window_matching.png (Matching distribution)")
    print("  - orientation_errors.png (Orientation errors)")
    
    return 0

if __name__ == '__main__':
    sys.exit(main())
