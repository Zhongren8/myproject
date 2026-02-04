#!/bin/bash
# 自动分析最新的轨迹对：target + actual

TRAJECTORY_DIR="/home/xuhongwei/AUBO_i10/trajectory"
SCRIPT_PATH="/home/xuhongwei/AUBO_i10/trajectory/scripts/sliding_window_analysis.py"

# 颜色定义
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo "=========================================="
echo "轨迹自动分析脚本"
echo "=========================================="

# 查找最新的 target trajectory
LATEST_TARGET=$(ls -t ${TRAJECTORY_DIR}/*_target_trajectory.csv 2>/dev/null | head -1)

if [ -z "$LATEST_TARGET" ]; then
    echo -e "${RED}✗ 未找到 target trajectory 文件${NC}"
    exit 1
fi

echo -e "${GREEN}✓ 找到最新 target trajectory:${NC}"
echo "  $(basename $LATEST_TARGET)"

# 提取时间戳 (HHMMSS 格式)
TARGET_BASENAME=$(basename $LATEST_TARGET)
TARGET_TIME=$(echo $TARGET_BASENAME | grep -oP '^\d{6}')

if [ -z "$TARGET_TIME" ]; then
    echo -e "${RED}✗ 无法解析文件名中的时间戳${NC}"
    exit 1
fi

echo "  时间戳: $TARGET_TIME"

# 计算时间范围（2分钟 = 120秒）
# 将HHMMSS转换为秒数
TARGET_HOUR=${TARGET_TIME:0:2}
TARGET_MIN=${TARGET_TIME:2:2}
TARGET_SEC=${TARGET_TIME:4:2}
TARGET_SECONDS=$((10#$TARGET_HOUR * 3600 + 10#$TARGET_MIN * 60 + 10#$TARGET_SEC))

# 计算2分钟后的时间
END_SECONDS=$((TARGET_SECONDS + 120))
END_HOUR=$((END_SECONDS / 3600 % 24))
END_MIN=$((END_SECONDS / 60 % 60))
END_SEC=$((END_SECONDS % 60))
END_TIME=$(printf "%02d%02d%02d" $END_HOUR $END_MIN $END_SEC)

echo "  搜索范围: ${TARGET_TIME} ~ ${END_TIME}"

# 查找对应的 actual trajectory（在2分钟内）
MATCHING_ACTUAL=""
for actual_file in ${TRAJECTORY_DIR}/*_actual_trajectory.csv; do
    if [ ! -f "$actual_file" ]; then
        continue
    fi
    
    ACTUAL_BASENAME=$(basename $actual_file)
    ACTUAL_TIME=$(echo $ACTUAL_BASENAME | grep -oP '^\d{6}')
    
    if [ -z "$ACTUAL_TIME" ]; then
        continue
    fi
    
    # 将actual时间转换为秒数
    ACTUAL_HOUR=${ACTUAL_TIME:0:2}
    ACTUAL_MIN=${ACTUAL_TIME:2:2}
    ACTUAL_SEC=${ACTUAL_TIME:4:2}
    ACTUAL_SECONDS=$((10#$ACTUAL_HOUR * 3600 + 10#$ACTUAL_MIN * 60 + 10#$ACTUAL_SEC))
    
    # 检查是否在2分钟范围内
    if [ $ACTUAL_SECONDS -ge $TARGET_SECONDS ] && [ $ACTUAL_SECONDS -le $END_SECONDS ]; then
        # 检查frame类型是否匹配
        TARGET_FRAME=$(echo $TARGET_BASENAME | grep -oP '\d{6}_\K[^_]+')
        ACTUAL_FRAME=$(echo $ACTUAL_BASENAME | grep -oP '\d{6}_\K[^_]+')
        
        if [ "$TARGET_FRAME" = "$ACTUAL_FRAME" ]; then
            MATCHING_ACTUAL=$actual_file
            break
        fi
    fi
done

if [ -z "$MATCHING_ACTUAL" ]; then
    echo -e "${YELLOW}⚠ 未找到匹配的 actual trajectory（2分钟内）${NC}"
    exit 1
fi

echo -e "${GREEN}✓ 找到匹配 actual trajectory:${NC}"
echo "  $(basename $MATCHING_ACTUAL)"

# 调用分析脚本
echo ""
echo "=========================================="
echo "开始分析..."
echo "=========================================="

/usr/bin/python3 $SCRIPT_PATH "$LATEST_TARGET" "$MATCHING_ACTUAL"

EXIT_CODE=$?

if [ $EXIT_CODE -eq 0 ]; then
    echo ""
    echo -e "${GREEN}=========================================="
    echo "✓ 分析完成！"
    echo "==========================================${NC}"
else
    echo ""
    echo -e "${RED}=========================================="
    echo "✗ 分析失败"
    echo "==========================================${NC}"
    exit $EXIT_CODE
fi
