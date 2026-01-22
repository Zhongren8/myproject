#!/usr/bin/env python3
"""分析误差在轨迹不同阶段的分布"""

import pandas as pd
import numpy as np
import sys
import os

def analyze_error_distribution(results_file):
    """分析误差随轨迹进度的变化"""
    
    results = pd.read_csv(results_file)
    
    # 分析误差随时间的变化（分段统计）
    n_total = len(results)
    segments = [
        ('前10%', 0, int(n_total*0.1)),
        ('10-20%', int(n_total*0.1), int(n_total*0.2)),
        ('20-50%', int(n_total*0.2), int(n_total*0.5)),
        ('50-80%', int(n_total*0.5), int(n_total*0.8)),
        ('后20%', int(n_total*0.8), n_total)
    ]
    
    print('【误差随轨迹进度变化】')
    print(f'{"段位":<10} {"平均误差(mm)":<15} {"最大误差(mm)":<15} {"点数":<10}')
    print('-' * 60)
    
    for name, start, end in segments:
        segment_data = results.iloc[start:end]
        mean_err = segment_data['error_distance'].mean() * 1000
        max_err = segment_data['error_distance'].max() * 1000
        count = end - start
        print(f'{name:<10} {mean_err:<15.3f} {max_err:<15.3f} {count:<10}')
    
    # 检查前100个点的匹配情况
    print('\n【前100个点详细分析】')
    first_100 = results.iloc[:100]
    print(f'平均误差: {first_100["error_distance"].mean()*1000:.3f}mm')
    print(f'最大误差: {first_100["error_distance"].max()*1000:.3f}mm')
    print(f'X轴平均误差: {abs(first_100["error_x"]).mean()*1000:.3f}mm')
    print(f'Y轴平均误差: {abs(first_100["error_y"]).mean()*1000:.3f}mm')
    print(f'Z轴平均误差: {abs(first_100["error_z"]).mean()*1000:.3f}mm')
    print(f'Z轴最大误差: {abs(first_100["error_z"]).max()*1000:.3f}mm')
    
    # 后100个点对比
    print('\n【后100个点详细分析】')
    last_100 = results.iloc[-100:]
    print(f'平均误差: {last_100["error_distance"].mean()*1000:.3f}mm')
    print(f'最大误差: {last_100["error_distance"].max()*1000:.3f}mm')
    print(f'X轴平均误差: {abs(last_100["error_x"]).mean()*1000:.3f}mm')
    print(f'Y轴平均误差: {abs(last_100["error_y"]).mean()*1000:.3f}mm')
    print(f'Z轴平均误差: {abs(last_100["error_z"]).mean()*1000:.3f}mm')
    
    # 查看匹配索引的跳跃情况（检测是否有错配）
    matched_idx = results['matched_index'].values
    jumps = np.abs(np.diff(matched_idx))
    large_jumps = np.where(jumps > 10)[0][:20]  # 前20个大跳跃
    
    if len(large_jumps) > 0:
        print(f'\n【匹配索引大跳跃（>10）】前20个:')
        for idx in large_jumps:
            print(f'  实际点{idx} -> {idx+1}: 理想索引 {matched_idx[idx]} -> {matched_idx[idx+1]} (跳跃{jumps[idx]:.0f})')
    
    # 检查前50个点的匹配索引是否连续
    print(f'\n【前50个点匹配索引分析】')
    first_50_matched = matched_idx[:50]
    print(f'匹配索引范围: {first_50_matched[0]} ~ {first_50_matched[-1]}')
    print(f'理想索引跨度: {first_50_matched[-1] - first_50_matched[0]}')
    print(f'平均索引增长: {(first_50_matched[-1] - first_50_matched[0])/50:.2f}')
    
    # 检查是否有回退（索引减小）
    backwards = np.where(np.diff(matched_idx) < 0)[0]
    if len(backwards) > 0:
        print(f'\n【警告】发现{len(backwards)}处匹配索引回退（可能的错配）')
        for idx in backwards[:10]:
            print(f'  实际点{idx}: 理想索引 {matched_idx[idx]} -> {matched_idx[idx+1]}')

if __name__ == '__main__':
    if len(sys.argv) > 1:
        results_file = sys.argv[1]
    else:
        results_file = '/home/xuhongwei/AUBO_i10/trajectory/01191423_mirror/sliding_window_results.csv'
    
    if not os.path.exists(results_file):
        print(f'错误：文件不存在 {results_file}')
        sys.exit(1)
    
    analyze_error_distribution(results_file)
