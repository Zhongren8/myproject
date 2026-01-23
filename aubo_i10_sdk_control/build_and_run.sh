#!/bin/bash

# 机械臂关节精度测试 - 一站式脚本
# 功能：编译、运行测试、自动分析数据

echo "========================================="
echo "  机械臂关节精度测试 - 一站式脚本"
echo "========================================="

# 设置颜色
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# 显示帮助信息
show_help() {
    echo "用法: ./build_and_run.sh [命令] [参数...]"
    echo ""
    echo "命令:"
    echo "  (无参数)        - 仅编译程序"
    echo "  run [参数]      - 编译并运行测试，然后自动分析数据"
    echo "  analyze <目录>  - 仅分析指定目录下的数据"
    echo "  list            - 列出所有测试数据目录"
    echo "  clean           - 清理编译文件"
    echo "  help            - 显示此帮助信息"
    echo ""
    echo "运行测试参数:"
    echo "  关节编号        - 1-6 (默认: 1)"
    echo "  幅值(度)        - 正弦波幅值 (默认: 10)"
    echo "  频率(Hz)        - 正弦波频率 (默认: 0.5)"
    echo "  时长(秒)        - 测试时长 (默认: 10)"
    echo ""
    echo "示例:"
    echo "  ./build_and_run.sh                    # 仅编译"
    echo "  ./build_and_run.sh run                # 使用默认参数运行测试"
    echo "  ./build_and_run.sh run 1 10 0.5 10    # 指定参数运行测试"
    echo "  ./build_and_run.sh analyze data/20260123_095030_j1/  # 分析特定数据"
    echo "  ./build_and_run.sh list               # 查看所有测试记录"
    echo "  ./build_and_run.sh clean              # 清理编译文件"
    echo ""
}

# 列出所有测试目录
list_tests() {
    echo -e "${BLUE}历史测试记录:${NC}"
    echo ""
    if [ -d "data" ] && [ "$(ls -A data 2>/dev/null)" ]; then
        for dir in data/*/; do
            if [ -d "$dir" ]; then
                dir_name=$(basename "$dir")
                csv_file=$(find "$dir" -name "*.csv" -type f | head -1)
                if [ -f "$csv_file" ]; then
                    lines=$(wc -l < "$csv_file")
                    size=$(du -sh "$dir" | cut -f1)
                    echo -e "  📁 ${GREEN}$dir_name${NC}"
                    echo "     数据点: $lines | 大小: $size | 路径: $dir"
                else
                    echo -e "  📁 $dir_name (无CSV数据)"
                fi
            fi
        done
    else
        echo "  (暂无测试记录)"
    fi
    echo ""
}

# 清理编译文件
clean_build() {
    echo -e "${YELLOW}清理编译文件...${NC}"
    rm -rf build bin
    echo -e "${GREEN}清理完成！${NC}"
}

# 编译程序
compile_program() {
    # 创建构建目录
    if [ ! -d "build" ]; then
        echo -e "${YELLOW}创建构建目录...${NC}"
        mkdir build
    fi
    
    # 进入构建目录
    cd build
    
    # 运行CMake
    echo -e "${YELLOW}运行CMake配置...${NC}"
    cmake .. -DCMAKE_BUILD_TYPE=Release > /dev/null 2>&1
    
    if [ $? -ne 0 ]; then
        echo -e "${RED}CMake配置失败！${NC}"
        cmake .. -DCMAKE_BUILD_TYPE=Release
        exit 1
    fi
    
    # 编译
    echo -e "${YELLOW}开始编译...${NC}"
    make -j$(nproc)
    
    if [ $? -ne 0 ]; then
        echo -e "${RED}编译失败！${NC}"
        exit 1
    fi
    
    cd ..
    
    echo -e "${GREEN}✓ 编译成功！${NC}"
    echo ""
}

# 运行测试
run_test() {
    echo "========================================="
    echo "  运行精度测试"
    echo "========================================="
    echo ""
    
    # 设置库路径
    export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$(pwd)/aubo_sdk-0.24.1-rc.3/lib
    
    # 确保data目录存在
    mkdir -p data
    
    # 运行程序
    echo -e "${BLUE}测试参数:${NC}"
    if [ $# -eq 0 ]; then
        echo "  使用默认参数: 关节1, 幅值10°, 频率0.5Hz, 时长10s"
        ./bin/joint_precision_test
    else
        echo "  关节: $1, 幅值: $2°, 频率: $3Hz, 时长: $4s"
        ./bin/joint_precision_test "$@"
    fi
    
    local test_result=$?
    
    if [ $test_result -eq 0 ]; then
        echo ""
        echo -e "${GREEN}✓ 测试完成！${NC}"
        echo ""
        
        # 查找最新生成的测试目录
        latest_dir=$(ls -td data/*/ 2>/dev/null | head -1)
        
        if [ -n "$latest_dir" ]; then
            echo -e "测试数据已保存到: ${GREEN}$latest_dir${NC}"
            echo ""
            echo "========================================="
            echo "  自动分析数据"
            echo "========================================="
            echo ""
            
            # 自动运行分析脚本
            python3 analyze_precision_test.py "$latest_dir"
            
            if [ $? -eq 0 ]; then
                echo ""
                echo -e "${GREEN}✓ 数据分析完成！${NC}"
                echo -e "分析结果已保存到: ${GREEN}$latest_dir${NC}"
            else
                echo ""
                echo -e "${YELLOW}⚠ 自动分析失败${NC}"
                echo "提示：可以手动运行分析："
                echo "  python3 analyze_precision_test.py $latest_dir"
            fi
        else
            echo -e "${YELLOW}未找到测试数据目录${NC}"
        fi
    else
        echo ""
        echo -e "${RED}✗ 测试失败！${NC}"
        return 1
    fi
}

# 仅分析数据
analyze_only() {
    local target_dir="$1"
    
    if [ -z "$target_dir" ]; then
        echo -e "${RED}错误: 请指定要分析的目录${NC}"
        echo "用法: ./build_and_run.sh analyze <目录路径>"
        echo ""
        list_tests
        return 1
    fi
    
    if [ ! -d "$target_dir" ]; then
        echo -e "${RED}错误: 目录不存在: $target_dir${NC}"
        return 1
    fi
    
    echo "========================================="
    echo "  分析测试数据"
    echo "========================================="
    echo ""
    echo "分析目录: $target_dir"
    echo ""
    
    python3 analyze_precision_test.py "$target_dir"
    
    if [ $? -eq 0 ]; then
        echo ""
        echo -e "${GREEN}✓ 数据分析完成！${NC}"
    else
        echo ""
        echo -e "${RED}✗ 数据分析失败！${NC}"
        return 1
    fi
}

# 主逻辑
case "$1" in
    "help"|"-h"|"--help")
        show_help
        ;;
    "list"|"-l")
        list_tests
        ;;
    "clean")
        clean_build
        ;;
    "analyze")
        shift
        analyze_only "$@"
        ;;
    "run")
        compile_program
        shift
        run_test "$@"
        ;;
    "")
        # 默认只编译
        compile_program
        echo "程序已编译到: bin/joint_precision_test"
        echo ""
        echo "运行测试："
        echo "  ./build_and_run.sh run [关节号] [幅值] [频率] [时长]"
        echo ""
        echo "查看帮助："
        echo "  ./build_and_run.sh help"
        echo ""
        ;;
    *)
        echo -e "${RED}未知命令: $1${NC}"
        echo ""
        show_help
        exit 1
        ;;
esac
