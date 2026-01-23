#!/bin/bash

# 正弦波跟踪测试脚本
# 用法: ./build_and_run_sine.sh [命令] [参数]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="$PROJECT_DIR/build"
SRC_FILE="$SCRIPT_DIR/joint_sine_test.cpp"
EXECUTABLE="$PROJECT_DIR/bin/joint_sine_test"
DATA_DIR="$PROJECT_DIR/data"

# 颜色输出
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

# 显示帮助信息
show_help() {
    echo "机械臂关节正弦波跟踪测试工具"
    echo ""
    echo "用法:"
    echo "  $0 build              - 编译测试程序"
    echo "  $0 run [参数]         - 编译并运行测试"
    echo "  $0 analyze <目录>     - 分析测试数据"
    echo "  $0 list               - 列出所有测试数据目录"
    echo "  $0 clean              - 清理编译文件"
    echo "  $0 help               - 显示此帮助信息"
    echo ""
    echo "运行参数:"
    echo "  关节号   - 测试的关节编号 (1-6)，默认: 1"
    echo "  幅值     - 正弦波幅值（度），默认: 30"
    echo "  频率     - 正弦波频率（Hz），默认: 0.2"
    echo "  时长     - 测试时长（秒），默认: 30"
    echo ""
    echo "示例:"
    echo "  $0 run                    # 使用默认参数（关节1，30度，0.2Hz，30秒）"
    echo "  $0 run 1 30 0.2 30        # 关节1，幅值30度，频率0.2Hz，持续30秒"
    echo "  $0 run 2 20 0.5 60        # 关节2，幅值20度，频率0.5Hz，持续60秒"
    echo "  $0 analyze data/20260123_103045_sine_joint1/"
    echo ""
}

# 编译程序
build() {
    echo -e "${YELLOW}正在编译测试程序...${NC}"
    
    # 创建build目录
    mkdir -p "$BUILD_DIR"
    
    # 编译
    cd "$PROJECT_DIR"
    cmake -B build -DCMAKE_BUILD_TYPE=Release
    if [ $? -ne 0 ]; then
        echo -e "${RED}CMake配置失败！${NC}"
        return 1
    fi
    
    cmake --build build --target joint_sine_test -j$(nproc)
    if [ $? -ne 0 ]; then
        echo -e "${RED}编译失败！${NC}"
        return 1
    fi
    
    cd "$SCRIPT_DIR"
    echo -e "${GREEN}编译成功！${NC}"
    return 0
}

# 运行测试
run_test() {
    # 默认参数
    JOINT=${1:-1}
    AMPLITUDE=${2:-30}
    FREQUENCY=${3:-0.2}
    DURATION=${4:-30}
    
    echo -e "${YELLOW}测试参数：${NC}"
    echo "  关节号: $JOINT"
    echo "  正弦波幅值: ${AMPLITUDE}度"
    echo "  正弦波频率: ${FREQUENCY}Hz"
    echo "  测试时长: ${DURATION}秒"
    echo ""
    
    # 先编译
    build
    if [ $? -ne 0 ]; then
        return 1
    fi
    
    # 运行测试
    echo -e "${GREEN}开始运行测试...${NC}"
    "$EXECUTABLE" $JOINT $AMPLITUDE $FREQUENCY $DURATION
    
    if [ $? -ne 0 ]; then
        echo -e "${RED}测试运行失败！${NC}"
        return 1
    fi
    
    # 自动分析最新的数据
    echo -e "${YELLOW}自动分析测试数据...${NC}"
    LATEST_DIR=$(ls -td "$DATA_DIR"/*_sine_joint$JOINT 2>/dev/null | head -1)
    
    if [ -n "$LATEST_DIR" ] && [ -d "$LATEST_DIR" ]; then
        python3 "$SCRIPT_DIR/analyze_sine_test.py" "$LATEST_DIR"
    else
        echo -e "${YELLOW}未找到测试数据目录${NC}"
    fi
}

# 分析数据
analyze_data() {
    if [ -z "$1" ]; then
        echo -e "${RED}错误：请指定数据目录${NC}"
        echo "用法: $0 analyze <数据目录>"
        return 1
    fi
    
    if [ ! -d "$1" ]; then
        echo -e "${RED}错误：目录不存在: $1${NC}"
        return 1
    fi
    
    echo -e "${YELLOW}分析数据目录: $1${NC}"
    python3 "$SCRIPT_DIR/analyze_sine_test.py" "$1"
}

# 列出所有测试数据
list_data() {
    echo -e "${YELLOW}测试数据目录列表：${NC}"
    if [ -d "$DATA_DIR" ]; then
        ls -lht "$DATA_DIR" | grep "^d" | awk '{print $9, "("$6, $7, $8")"}'
    else
        echo "数据目录不存在"
    fi
}

# 清理编译文件
clean() {
    echo -e "${YELLOW}清理编译文件...${NC}"
    rm -rf "$BUILD_DIR"
    echo -e "${GREEN}清理完成${NC}"
}

# 主程序
case "${1:-help}" in
    build)
        build
        ;;
    run)
        run_test $2 $3 $4 $5
        ;;
    analyze)
        analyze_data $2
        ;;
    list)
        list_data
        ;;
    clean)
        clean
        ;;
    help|*)
        show_help
        ;;
esac
