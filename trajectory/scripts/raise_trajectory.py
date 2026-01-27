#!/usr/bin/env python3
"""
将轨迹文件的z轴坐标提高指定距离
用法: python3 raise_trajectory.py [输入文件] [输出文件] [提高距离mm]
"""

import sys
import os

def raise_trajectory(input_file, output_file, z_offset):
    """
    读取CSV轨迹文件，将z轴坐标加上指定偏移量
    
    Args:
        input_file: 输入CSV文件路径 (x,y,z,roll,pitch,yaw)
        output_file: 输出CSV文件路径
        z_offset: z轴偏移量（毫米）
    """
    if not os.path.exists(input_file):
        print(f"❌ 错误: 文件不存在 - {input_file}")
        return False
    
    try:
        with open(input_file, 'r') as fin:
            lines = fin.readlines()
        
        modified_lines = []
        for i, line in enumerate(lines, 1):
            line = line.strip()
            if not line:  # 跳过空行
                continue
                
            # 分割CSV行
            values = line.split(',')
            if len(values) != 6:
                print(f"⚠️  警告: 第{i}行格式不正确，跳过: {line}")
                continue
            
            try:
                # 解析值
                x = float(values[0])
                y = float(values[1])
                z = float(values[2])
                roll = float(values[3])
                pitch = float(values[4])
                yaw = float(values[5])
                
                # 修改z值
                z_new = z + z_offset
                
                # 重新组合
                new_line = f"{x:.6f},{y:.6f},{z_new:.6f},{roll:.6f},{pitch:.6f},{yaw:.6f}\n"
                modified_lines.append(new_line)
                
            except ValueError as e:
                print(f"⚠️  警告: 第{i}行解析失败，跳过: {line}")
                print(f"   错误: {e}")
                continue
        
        # 写入输出文件
        with open(output_file, 'w') as fout:
            fout.writelines(modified_lines)
        
        print(f"✅ 成功处理轨迹文件")
        print(f"   输入文件: {input_file}")
        print(f"   输出文件: {output_file}")
        print(f"   处理点数: {len(modified_lines)}")
        print(f"   z轴偏移: +{z_offset} mm ({z_offset/10:.1f} cm)")
        
        return True
        
    except Exception as e:
        print(f"❌ 错误: {e}")
        return False


def main():
    # 默认参数
    default_input = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv"
    default_output = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_plus30.csv"
    default_offset = 300.0  # 300mm = 30cm
    
    # 解析命令行参数
    if len(sys.argv) == 1:
        # 无参数：使用默认值
        input_file = default_input
        output_file = default_output
        z_offset = default_offset
        print("使用默认参数:")
        print(f"  输入: {input_file}")
        print(f"  输出: {output_file}")
        print(f"  偏移: {z_offset} mm")
        print()
    elif len(sys.argv) == 4:
        # 完整参数
        input_file = sys.argv[1]
        output_file = sys.argv[2]
        try:
            z_offset = float(sys.argv[3])
        except ValueError:
            print(f"❌ 错误: z轴偏移量必须是数字 - {sys.argv[3]}")
            sys.exit(1)
    else:
        print("用法:")
        print(f"  {sys.argv[0]} [输入文件] [输出文件] [z偏移mm]")
        print()
        print("示例:")
        print(f"  {sys.argv[0]} input.csv output.csv 300")
        print()
        print("无参数时使用默认值:")
        print(f"  输入: {default_input}")
        print(f"  输出: {default_output}")
        print(f"  偏移: {default_offset} mm (30 cm)")
        sys.exit(1)
    
    # 执行转换
    success = raise_trajectory(input_file, output_file, z_offset)
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
