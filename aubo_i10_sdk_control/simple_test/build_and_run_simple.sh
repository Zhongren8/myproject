#!/bin/bash

# 简易关节测试脚本
# 用法: ./build_and_run_simple.sh [命令] [参数]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="$PROJECT_DIR/build"
SRC_FILE="$SCRIPT_DIR/joint_simple_test.cpp"
EXECUTABLE="$PROJECT_DIR/bin/joint_simple_test"
DATA_DIR="$PROJECT_DIR/data"

# 颜色输出
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

# 显示帮助信息
show_help() {
    echo "机械臂关节简易测试工具"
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
    echo "  位置增量 - 位置增量（度），默认: 30"
    echo "  速度     - 运动速度（度/秒），默认: 60"
    echo "  最长等待 - 最长等待时间（秒），默认: 10"
    echo ""
    echo "测试逻辑:"
    echo "  1. 读取机械臂当前位置（初始位置）"
    echo "  2. 发送第一条指令：目标位置 = 初始位置 + 位置增量"
    echo "  3. 等待0.1秒"
    echo "  4. 发送第二条指令：目标位置 = 初始位置"
    echo "  5. 持续采样直到机械臂停止（位置变化小于阈值并持续0.5秒）"
    echo ""
    echo "示例:"
    echo "  $0 run                    # 使用默认参数（关节1，30度，60度/秒）"
    echo "  $0 run 1 30 60 10         # 关节1，增量30度，速度60度/秒，最长等待10秒"
    echo "  $0 run 2 45 90 15         # 关节2，增量45度，速度90度/秒，最长等待15秒"
    echo "  $0 analyze data/20260126_103045_joint1/"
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
    
    cmake --build build --target joint_simple_test -j$(nproc)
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
    STEP_SIZE=${2:-30}
    SPEED=${3:-60}
    MAX_WAIT=${4:-10}
    
    echo -e "${YELLOW}测试参数：${NC}"
    echo "  关节号: $JOINT"
    echo "  位置增量: ${STEP_SIZE}度"
    echo "  运动速度: ${SPEED}度/秒"
    echo "  最长等待: ${MAX_WAIT}秒"
    echo ""
    
    # 先编译
    build
    if [ $? -ne 0 ]; then
        return 1
    fi
    
    # 运行测试
    echo -e "${GREEN}开始运行测试...${NC}"
    "$EXECUTABLE" $JOINT $STEP_SIZE $SPEED $MAX_WAIT
    
    if [ $? -ne 0 ]; then
        echo -e "${RED}测试运行失败！${NC}"
        return 1
    fi
    
    # 自动分析最新的数据
    echo -e "${YELLOW}自动分析测试数据...${NC}"
    LATEST_DIR=$(ls -td "$DATA_DIR"/*_joint$JOINT 2>/dev/null | head -1)
    
    if [ -n "$LATEST_DIR" ] && [ -d "$LATEST_DIR" ]; then
        # 查找CSV文件
        CSV_FILE=$(find "$LATEST_DIR" -name "joint_simple_test_*.csv" | head -1)
        if [ -n "$CSV_FILE" ]; then
            python3 "$SCRIPT_DIR/analyze_simple_test.py" "$CSV_FILE"
        else
            echo -e "${YELLOW}未找到CSV数据文件${NC}"
        fi
    else
        echo -e "${YELLOW}未找到测试数据目录${NC}"
    fi
}

# 分析数据
analyze_data() {
    if [ -z "$1" ]; then
        echo -e "${RED}错误：请指定CSV文件或数据目录${NC}"
        echo "用法: $0 analyze <CSV文件或数据目录>"
        return 1
    fi
    
    # 判断是文件还是目录
    if [ -f "$1" ]; then
        # 直接是CSV文件
        echo -e "${YELLOW}分析数据文件: $1${NC}"
        python3 "$SCRIPT_DIR/analyze_simple_test.py" "$1"
    elif [ -d "$1" ]; then
        # 是目录，查找CSV文件
        CSV_FILE=$(find "$1" -name "joint_simple_test_*.csv" | head -1)
        if [ -n "$CSV_FILE" ]; then
            echo -e "${YELLOW}分析数据文件: $CSV_FILE${NC}"
            python3 "$SCRIPT_DIR/analyze_simple_test.py" "$CSV_FILE"
        else
            echo -e "${RED}错误：目录中未找到CSV文件${NC}"
            return 1
        fi
    else
        echo -e "${RED}错误：文件或目录不存在: $1${NC}"
        return 1
    fi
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
