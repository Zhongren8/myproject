#!/bin/bash
# Mech-Eye相机参数交互式配置工具
# 通过ROS2服务查看和修改相机参数

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# 激活ROS2环境
source /home/xuhongwei/AUBO_i10/install/setup.bash

# 清屏
clear

# 显示标题
echo -e "${CYAN}======================================================${NC}"
echo -e "${CYAN}       Mech-Eye相机参数交互式配置工具${NC}"
echo -e "${CYAN}======================================================${NC}"
echo ""

# 常用参数列表
declare -A PARAM_TYPES
# 2D扫描参数
PARAM_TYPES["Scan2DExposureMode"]="enum"
PARAM_TYPES["Scan2DExposureTime"]="float"
PARAM_TYPES["Scan2DSharpenFactor"]="float"
PARAM_TYPES["Scan2DExpectedGrayValue"]="int"
PARAM_TYPES["Scan2DToneMappingEnable"]="bool"
PARAM_TYPES["Scan2DHDRExposureSequence"]="float_array"
PARAM_TYPES["Scan2DGain"]="float"
PARAM_TYPES["Scan2DROI"]="roi"

# 3D扫描参数
PARAM_TYPES["Scan3DExposureSequence"]="float_array"
PARAM_TYPES["Scan3DGain"]="float"
PARAM_TYPES["Scan3DROI"]="roi"
PARAM_TYPES["DepthRange"]="range"

# 点云处理参数
PARAM_TYPES["PointCloudSurfaceSmoothing"]="enum"
PARAM_TYPES["PointCloudNoiseRemoval"]="enum"
PARAM_TYPES["PointCloudOutlierRemoval"]="enum"
PARAM_TYPES["PointCloudGapFilling"]="enum"
PARAM_TYPES["PointCloudEdgePreservation"]="enum"
PARAM_TYPES["PointCloudFringeContrastThreshold"]="int"
PARAM_TYPES["PointCloudFringeMinThreshold"]="int"

# 获取参数值函数
get_parameter() {
    local param_name=$1
    local param_type=$2
    
    echo -e "${YELLOW}正在获取参数: ${param_name}${NC}"
    
    case $param_type in
        "int")
            ros2 service call /get_int_parameter mecheye_ros_interface/srv/GetIntParameter "{name: $param_name}"
            ;;
        "float")
            ros2 service call /get_float_parameter mecheye_ros_interface/srv/GetFloatParameter "{name: $param_name}"
            ;;
        "bool")
            ros2 service call /get_bool_parameter mecheye_ros_interface/srv/GetBoolParameter "{name: $param_name}"
            ;;
        "enum")
            ros2 service call /get_enum_parameter mecheye_ros_interface/srv/GetEnumParameter "{name: $param_name}"
            ;;
        "roi")
            ros2 service call /get_roi_parameter mecheye_ros_interface/srv/GetROIParameter "{name: $param_name}"
            ;;
        "range")
            ros2 service call /get_range_parameter mecheye_ros_interface/srv/GetRangeParameter "{name: $param_name}"
            ;;
        "float_array")
            ros2 service call /get_float_array_parameter mecheye_ros_interface/srv/GetFloatArrayParameter "{name: $param_name}"
            ;;
        *)
            echo -e "${RED}未知参数类型: $param_type${NC}"
            ;;
    esac
}

# 设置参数值函数
set_parameter() {
    local param_name=$1
    local param_type=$2
    local value=$3
    
    echo -e "${YELLOW}正在设置参数: ${param_name} = ${value}${NC}"
    
    case $param_type in
        "int")
            ros2 service call /set_int_parameter mecheye_ros_interface/srv/SetIntParameter "{name: $param_name, value: $value}"
            ;;
        "float")
            ros2 service call /set_float_parameter mecheye_ros_interface/srv/SetFloatParameter "{name: $param_name, value: $value}"
            ;;
        "bool")
            ros2 service call /set_bool_parameter mecheye_ros_interface/srv/SetBoolParameter "{name: $param_name, value: $value}"
            ;;
        "enum")
            ros2 service call /set_enum_parameter mecheye_ros_interface/srv/SetEnumParameter "{name: $param_name, value: $value}"
            ;;
        *)
            echo -e "${RED}该参数类型需要特殊设置，请手动调用ROS服务${NC}"
            ;;
    esac
}

# 主菜单
while true; do
    echo ""
    echo -e "${BLUE}====== 主菜单 ======${NC}"
    echo "1. 查看参数"
    echo "2. 修改参数"
    echo "3. 查看所有2D扫描参数"
    echo "4. 查看所有3D扫描参数"
    echo "5. 查看所有点云处理参数"
    echo "6. 自定义参数查询"
    echo "7. 保存当前参数组"
    echo "8. 加载参数组"
    echo "0. 退出"
    echo ""
    read -p "请选择操作 [0-8]: " choice
    
    case $choice in
        1)
            # 查看参数
            echo ""
            echo -e "${GREEN}常用参数列表:${NC}"
            echo "--- 2D扫描参数 ---"
            echo "  Scan2DExposureMode (曝光模式)"
            echo "  Scan2DExposureTime (曝光时间)"
            echo "  Scan2DExpectedGrayValue (期望灰度值)"
            echo "  Scan2DGain (增益)"
            echo ""
            echo "--- 3D扫描参数 ---"
            echo "  Scan3DExposureSequence (曝光序列)"
            echo "  Scan3DGain (增益)"
            echo "  DepthRange (深度范围)"
            echo ""
            echo "--- 点云处理参数 ---"
            echo "  PointCloudSurfaceSmoothing (表面平滑)"
            echo "  PointCloudNoiseRemoval (噪声去除)"
            echo "  PointCloudOutlierRemoval (离群点去除)"
            echo ""
            read -p "请输入参数名称: " param_name
            
            if [ -n "${PARAM_TYPES[$param_name]}" ]; then
                get_parameter "$param_name" "${PARAM_TYPES[$param_name]}"
            else
                echo -e "${RED}未知参数，请使用选项6进行自定义查询${NC}"
            fi
            ;;
            
        2)
            # 修改参数
            echo ""
            read -p "请输入参数名称: " param_name
            
            if [ -n "${PARAM_TYPES[$param_name]}" ]; then
                param_type="${PARAM_TYPES[$param_name]}"
                
                if [ "$param_type" == "roi" ] || [ "$param_type" == "range" ] || [ "$param_type" == "float_array" ]; then
                    echo -e "${YELLOW}该参数类型需要特殊格式，请手动调用ROS服务${NC}"
                    echo "示例:"
                    if [ "$param_type" == "roi" ]; then
                        echo "  ros2 service call /set_roi_parameter mecheye_ros_interface/srv/SetROIParameter \"{name: $param_name, x: 20, y: 20, width: 600, height: 800}\""
                    elif [ "$param_type" == "range" ]; then
                        echo "  ros2 service call /set_range_parameter mecheye_ros_interface/srv/SetRangeParameter \"{name: $param_name, lower: 200, upper: 1000}\""
                    elif [ "$param_type" == "float_array" ]; then
                        echo "  ros2 service call /set_float_array_parameter mecheye_ros_interface/srv/SetFloatArrayParameter \"{name: $param_name, array: [30.0,35.5,40.0]}\""
                    fi
                else
                    read -p "请输入新值: " new_value
                    set_parameter "$param_name" "$param_type" "$new_value"
                fi
            else
                echo -e "${RED}未知参数${NC}"
            fi
            ;;
            
        3)
            # 查看所有2D扫描参数
            echo ""
            echo -e "${GREEN}====== 2D扫描参数 ======${NC}"
            for param in Scan2DExposureMode Scan2DExposureTime Scan2DExpectedGrayValue Scan2DGain; do
                get_parameter "$param" "${PARAM_TYPES[$param]}"
                echo "---"
            done
            ;;
            
        4)
            # 查看所有3D扫描参数
            echo ""
            echo -e "${GREEN}====== 3D扫描参数 ======${NC}"
            for param in Scan3DExposureSequence Scan3DGain DepthRange; do
                get_parameter "$param" "${PARAM_TYPES[$param]}"
                echo "---"
            done
            ;;
            
        5)
            # 查看所有点云处理参数
            echo ""
            echo -e "${GREEN}====== 点云处理参数 ======${NC}"
            for param in PointCloudSurfaceSmoothing PointCloudNoiseRemoval PointCloudOutlierRemoval; do
                get_parameter "$param" "${PARAM_TYPES[$param]}"
                echo "---"
            done
            ;;
            
        6)
            # 自定义参数查询
            echo ""
            echo "参数类型: int, float, bool, enum, roi, range, float_array"
            read -p "请输入参数名称: " param_name
            read -p "请输入参数类型: " param_type
            
            echo ""
            echo "1. 查看参数值"
            echo "2. 设置参数值"
            read -p "选择操作 [1-2]: " op
            
            if [ "$op" == "1" ]; then
                get_parameter "$param_name" "$param_type"
            elif [ "$op" == "2" ]; then
                if [ "$param_type" == "roi" ] || [ "$param_type" == "range" ] || [ "$param_type" == "float_array" ]; then
                    echo -e "${YELLOW}复杂类型参数，请手动调用ROS服务${NC}"
                else
                    read -p "请输入新值: " new_value
                    set_parameter "$param_name" "$param_type" "$new_value"
                fi
            fi
            ;;
            
        7)
            # 保存参数组
            echo ""
            read -p "请输入参数组名称 (例如: my_config): " user_set_name
            echo -e "${YELLOW}保存当前参数到参数组: $user_set_name${NC}"
            ros2 service call /save_current_user_set_to_device mecheye_ros_interface/srv/SaveCurrentUserSetToDevice "{value: $user_set_name}"
            ;;
            
        8)
            # 加载参数组
            echo ""
            read -p "请输入参数组名称 (例如: default): " user_set_name
            echo -e "${YELLOW}加载参数组: $user_set_name${NC}"
            ros2 service call /set_current_user_set mecheye_ros_interface/srv/SetCurrentUserSet "{value: $user_set_name}"
            ;;
            
        0)
            echo -e "${GREEN}退出程序${NC}"
            exit 0
            ;;
            
        *)
            echo -e "${RED}无效选择${NC}"
            ;;
    esac
    
    echo ""
    read -p "按Enter继续..."
done
