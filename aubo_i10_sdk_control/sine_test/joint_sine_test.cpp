#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <sys/types.h>
#include "aubo_sdk/rpc.h"

#ifdef WIN32
#include <windows.h>
#endif

using namespace arcs::common_interface;
using namespace arcs::aubo_sdk;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 配置参数
#define LOCAL_IP "192.168.3.60"
#define RPC_PORT 30004
#define DATA_BASE_DIR "/home/xuhongwei/AUBO_i10/aubo_i10_sdk_control/data"

// 测试参数
struct TestConfig
{
    double amplitude = 30.0 * (M_PI / 180);     // 正弦波幅值：30度
    double frequency = 0.2;                     // 正弦波频率：0.2 Hz
    double test_duration = 30.0;                // 测试时长：30秒
    double sample_rate = 100.0;                 // 采集频率：100 Hz
    double control_rate = 50.0;                 // 控制频率：50 Hz（提高控制频率改善跟踪性能）
    int test_joint = 0;                         // 测试关节编号（0表示第一个关节）
    double speed = 360.0 * (M_PI / 180);        // 运动速度：360度/秒 (放开限制)
    double acceleration = 720.0 * (M_PI / 180); // 加速度：720度/秒² (放开限制)
};

// 全局变量
std::string g_output_dir; // 输出目录路径

// 创建目录（递归）
bool createDirectory(const std::string &path)
{
    struct stat st;
    if (stat(path.c_str(), &st) == 0)
    {
        return true; // 目录已存在
    }

    // 递归创建父目录
    size_t pos = path.find_last_of('/');
    if (pos != std::string::npos)
    {
        std::string parent = path.substr(0, pos);
        if (!createDirectory(parent))
        {
            return false;
        }
    }

    // 创建当前目录
    return mkdir(path.c_str(), 0755) == 0 || errno == EEXIST;
}

// 生成输出目录名（时间戳+关节号）
std::string generateOutputDirectory(int joint_num)
{
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    struct tm *tm_now = std::localtime(&time_t_now);

    std::ostringstream oss;
    oss << DATA_BASE_DIR << "/"
        << std::setfill('0')
        << std::setw(4) << (tm_now->tm_year + 1900)
        << std::setw(2) << (tm_now->tm_mon + 1)
        << std::setw(2) << tm_now->tm_mday
        << "_"
        << std::setw(2) << tm_now->tm_hour
        << std::setw(2) << tm_now->tm_min
        << std::setw(2) << tm_now->tm_sec
        << "_sine_joint" << (joint_num + 1);

    return oss.str();
}

// 获取初始关节位置
std::vector<double> getInitialJointPositions(RobotInterfacePtr robot_interface)
{
    return robot_interface->getRobotState()->getJointPositions();
}

// 单线程正弦波跟踪测试 - 同时记录目标位置、实际位置并发送控制指令
void performSineTest(RobotInterfacePtr robot_interface, const TestConfig &config)
{
    std::cout << "\n========== 开始正弦波跟踪测试 ==========" << std::endl;
    std::cout << "测试关节: Joint " << (config.test_joint + 1) << std::endl;
    std::cout << "正弦波幅值: " << (config.amplitude * 180 / M_PI) << " 度" << std::endl;
    std::cout << "正弦波频率: " << config.frequency << " Hz" << std::endl;
    std::cout << "周期: " << (1.0 / config.frequency) << " 秒" << std::endl;
    std::cout << "运动速度: " << (config.speed * 180 / M_PI) << " 度/秒" << std::endl;
    std::cout << "加速度: " << (config.acceleration * 180 / M_PI) << " 度/秒²" << std::endl;
    std::cout << "测试时长: " << config.test_duration << " 秒" << std::endl;
    std::cout << "采集频率: " << config.sample_rate << " Hz" << std::endl;
    std::cout << "控制频率: " << config.control_rate << " Hz" << std::endl;
    std::cout << "======================================\n"
              << std::endl;

    // 获取初始关节位置
    std::vector<double> initial_positions = getInitialJointPositions(robot_interface);
    std::cout << "初始关节位置 (度): ";
    for (size_t i = 0; i < initial_positions.size(); i++)
    {
        std::cout << (initial_positions[i] * 180 / M_PI);
        if (i < initial_positions.size() - 1)
            std::cout << ", ";
    }
    std::cout << "\n"
              << std::endl;

    std::cout << "中心位置 Joint " << (config.test_joint + 1) << ": "
              << (initial_positions[config.test_joint] * 180 / M_PI) << " 度" << std::endl;
    std::cout << "运动范围: ["
              << ((initial_positions[config.test_joint] - config.amplitude) * 180 / M_PI) << ", "
              << ((initial_positions[config.test_joint] + config.amplitude) * 180 / M_PI) << "] 度\n"
              << std::endl;

    // 生成数据文件路径
    std::ostringstream data_filename;
    data_filename << g_output_dir << "/sine_tracking_data_j" << (config.test_joint + 1) << ".csv";

    // 打开数据文件
    std::ofstream data_file(data_filename.str());
    if (!data_file.is_open())
    {
        std::cerr << "无法打开数据文件: " << data_filename.str() << std::endl;
        return;
    }

    // 写入文件表头
    data_file << "timestamp,actual_position,target_position\n";

    std::cout << "开始正弦波跟踪运动..." << std::endl;

    auto start_time = std::chrono::high_resolution_clock::now();
    double sample_dt = 1.0 / config.sample_rate;   // 采集周期：0.01秒(100Hz)
    double control_dt = 1.0 / config.control_rate; // 控制周期：0.1秒(10Hz)

    int data_count = 0;
    int control_count = 0;
    double last_control_time = 0.0;
    double current_target_position = initial_positions[config.test_joint]; // 当前目标位置

    std::cout << "采集周期: " << (sample_dt * 1000) << " ms, 控制周期: " << (control_dt * 1000) << " ms" << std::endl;

    while (true)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        // 检查是否超过测试时长
        if (elapsed >= config.test_duration)
        {
            break;
        }

        // 1. 读取当前实际位置
        std::vector<double> current_positions = robot_interface->getRobotState()->getJointPositions();
        double actual_position = current_positions[config.test_joint];

        // 2. 判断是否需要更新目标位置并发送控制指令
        bool should_control = (elapsed - last_control_time) >= control_dt;

        if (should_control)
        {
            // 计算新的正弦波目标位置
            double sine_offset = config.amplitude * std::sin(2.0 * M_PI * config.frequency * elapsed);
            std::vector<double> target_positions = initial_positions;
            target_positions[config.test_joint] = initial_positions[config.test_joint] + sine_offset;
            current_target_position = target_positions[config.test_joint];

            // 发送运动指令
            try
            {
                robot_interface->getMotionControl()->moveJoint(
                    target_positions,
                    config.speed,
                    config.acceleration,
                    0, 0);
                control_count++;
                last_control_time = elapsed;
            }
            catch (const std::exception &e)
            {
                std::cerr << "运动控制错误: " << e.what() << std::endl;
            }
        }

        // 3. 每个采集周期都写入数据（使用当前有效的目标位置）
        data_file << std::fixed << std::setprecision(6)
                  << elapsed << ","
                  << (actual_position * 180 / M_PI) << ","
                  << (current_target_position * 180 / M_PI) << "\n";
        data_count++;

        // 显示进度
        if (data_count % 100 == 0)
        {
            std::cout << "\r进度: " << std::fixed << std::setprecision(1)
                      << (elapsed / config.test_duration * 100.0) << "% "
                      << "(" << elapsed << "/" << config.test_duration << "s) "
                      << "数据点: " << data_count << ", 控制指令: " << control_count
                      << std::flush;
        }

        // 4. 控制采集频率
        std::this_thread::sleep_for(std::chrono::duration<double>(sample_dt));
    }

    data_file.close();

    std::cout << "\n完成！" << std::endl;
    std::cout << "共记录 " << data_count << " 个数据点" << std::endl;
    std::cout << "共发送 " << control_count << " 条控制指令" << std::endl;
    std::cout << "实际采集频率: " << (data_count / config.test_duration) << " Hz" << std::endl;
    std::cout << "实际控制频率: " << (control_count / config.test_duration) << " Hz" << std::endl;
    std::cout << "数据已保存到: " << data_filename.str() << std::endl;
}

// 主函数
int main(int argc, char **argv)
{
    // 解析命令行参数
    TestConfig config;

    if (argc >= 2)
        config.test_joint = std::atoi(argv[1]) - 1; // 用户输入1-6，内部使用0-5
    if (argc >= 3)
        config.amplitude = std::atof(argv[2]) * (M_PI / 180); // 转换为弧度
    if (argc >= 4)
        config.frequency = std::atof(argv[3]); // Hz
    if (argc >= 5)
        config.test_duration = std::atof(argv[4]); // 秒

    std::cout << "\n===== 机械臂关节正弦波跟踪测试程序 =====" << std::endl;

    // 创建RPC客户端
    auto rpc_cli = std::make_shared<RpcClient>();

    try
    {
        // 连接到RPC服务
        std::cout << "正在连接到机器人..." << std::endl;
        rpc_cli->setRequestTimeout(1000);
        rpc_cli->connect(LOCAL_IP, RPC_PORT);
        rpc_cli->login("aubo", "123456");
        std::cout << "连接成功！" << std::endl;

        // 获取机器人接口
        auto robot_name = rpc_cli->getRobotNames().front();
        auto robot_interface = rpc_cli->getRobotInterface(robot_name);

        // 检查机器人状态
        auto robot_mode = robot_interface->getRobotState()->getRobotModeType();
        std::cout << "机器人模式: " << robot_mode << std::endl;

        // 生成输出目录
        g_output_dir = generateOutputDirectory(config.test_joint);
        if (!createDirectory(g_output_dir))
        {
            std::cerr << "无法创建输出目录: " << g_output_dir << std::endl;
            rpc_cli->logout();
            rpc_cli->disconnect();
            return -1;
        }
        std::cout << "输出目录: " << g_output_dir << std::endl;

        // 执行测试
        performSineTest(robot_interface, config);

        std::cout << "\n========== 测试完成 ==========" << std::endl;
        std::cout << "输出目录: " << g_output_dir << std::endl;

        // 断开连接
        rpc_cli->logout();
        rpc_cli->disconnect();
        std::cout << "已断开连接" << std::endl;
    }
    catch (const std::exception &e)
    {
        std::cerr << "测试过程中发生错误: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
