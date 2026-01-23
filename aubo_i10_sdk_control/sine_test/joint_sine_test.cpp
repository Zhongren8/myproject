#include <iostream>
#include <fstream>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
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
#define LOCAL_IP "192.168.1.60"
#define RPC_PORT 30004
#define DATA_BASE_DIR "/home/xuhongwei/AUBO_i10/aubo_i10_sdk_control/data"

// 测试参数
struct TestConfig
{
    double amplitude = 30.0 * (M_PI / 180);     // 正弦波幅值：30度
    double frequency = 0.2;                     // 正弦波频率：0.2 Hz
    double test_duration = 30.0;                // 测试时长：30秒
    double sample_rate = 100.0;                 // 采样频率：100 Hz
    double control_rate = 50.0;                 // 控制频率：50 Hz
    int test_joint = 0;                         // 测试关节编号（0表示第一个关节）
    double speed = 360.0 * (M_PI / 180);        // 运动速度：360度/秒 (放开限制)
    double acceleration = 720.0 * (M_PI / 180); // 加速度：720度/秒² (放开限制)
};

// 全局变量
std::atomic<bool> g_sampling(false); // 采样标志
std::atomic<bool> g_running(true);   // 运行标志
std::string g_output_dir;            // 输出目录路径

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

// 位置采样线程 - 记录实际关节位置到文件
void positionSamplingThread(RobotInterfacePtr robot_interface,
                            const TestConfig &config,
                            const std::string &actual_file_path,
                            std::chrono::high_resolution_clock::time_point start_time)
{
    double dt = 1.0 / config.sample_rate;

    std::cout << "位置采样线程已启动，采样频率: " << config.sample_rate << " Hz" << std::endl;

    // 打开实际位置记录文件
    std::ofstream actual_file(actual_file_path);
    if (!actual_file.is_open())
    {
        std::cerr << "无法打开实际位置文件: " << actual_file_path << std::endl;
        return;
    }

    // 写入文件表头
    actual_file << "timestamp,actual_position\n";

    int sample_count = 0;
    while (g_sampling)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        // 读取当前关节位置
        std::vector<double> all_positions = robot_interface->getRobotState()->getJointPositions();
        double actual_position = all_positions[config.test_joint];

        // 直接写入文件
        actual_file << std::fixed << std::setprecision(6)
                    << elapsed << ","
                    << (actual_position * 180 / M_PI) << "\n";

        sample_count++;

        // 控制采样频率
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    actual_file.close();
    std::cout << "位置采样线程已停止，共记录 " << sample_count << " 个采样点" << std::endl;
    std::cout << "实际位置已保存到: " << actual_file_path << std::endl;
}

// 正弦波跟踪线程 - 生成并发送正弦波目标位置，记录到文件
void sineTrackingThread(RobotInterfacePtr robot_interface,
                        const TestConfig &config,
                        const std::vector<double> &initial_positions,
                        const std::string &target_file_path,
                        std::chrono::high_resolution_clock::time_point start_time)
{
    double dt = 1.0 / config.control_rate;

    std::cout << "正弦波跟踪线程已启动，控制频率: " << config.control_rate << " Hz" << std::endl;

    // 打开目标位置记录文件
    std::ofstream target_file(target_file_path);
    if (!target_file.is_open())
    {
        std::cerr << "无法打开目标位置文件: " << target_file_path << std::endl;
        return;
    }

    // 写入文件表头
    target_file << "timestamp,target_position\n";

    int command_count = 0;
    while (g_running)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        // 检查是否超过测试时长
        if (elapsed >= config.test_duration)
        {
            g_running = false;
            break;
        }

        // 计算正弦波增量
        double sine_offset = config.amplitude * std::sin(2.0 * M_PI * config.frequency * elapsed);

        // 计算目标位置
        std::vector<double> target_positions = initial_positions;
        target_positions[config.test_joint] = initial_positions[config.test_joint] + sine_offset;

        // 记录目标位置到文件
        target_file << std::fixed << std::setprecision(6)
                    << elapsed << ","
                    << (target_positions[config.test_joint] * 180 / M_PI) << "\n";

        // 发送运动指令
        try
        {
            robot_interface->getMotionControl()->moveJoint(
                target_positions,
                config.speed,
                config.acceleration,
                0, 0);
            command_count++;
        }
        catch (const std::exception &e)
        {
            std::cerr << "运动控制错误: " << e.what() << std::endl;
        }

        // 控制控制频率
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    target_file.close();
    std::cout << "正弦波跟踪线程已停止，共发送 " << command_count << " 条指令" << std::endl;
    std::cout << "目标位置已保存到: " << target_file_path << std::endl;
}

// 执行正弦波跟踪测试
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
    std::cout << "采样频率: " << config.sample_rate << " Hz" << std::endl;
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

    // 生成文件路径
    std::ostringstream target_filename;
    target_filename << g_output_dir << "/target_positions_j" << (config.test_joint + 1) << ".csv";

    std::ostringstream actual_filename;
    actual_filename << g_output_dir << "/actual_positions_j" << (config.test_joint + 1) << ".csv";

    // 创建共享的起始时间点，确保两个线程同步开始计时
    std::cout << "准备启动线程..." << std::endl;
    g_sampling = true;
    g_running = true;

    // 创建统一的起始时间点
    auto shared_start_time = std::chrono::high_resolution_clock::now();

    // 几乎同时启动两个线程，使用相同的起始时间
    std::thread sampling_thread(positionSamplingThread, robot_interface, config, actual_filename.str(), shared_start_time);
    std::thread tracking_thread(sineTrackingThread, robot_interface, config,
                                initial_positions, target_filename.str(), shared_start_time);

    std::cout << "开始正弦波跟踪运动..." << std::endl;
    auto start_time = std::chrono::high_resolution_clock::now();

    // 等待测试完成，显示进度
    while (g_running)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        std::cout << "\r进度: " << std::fixed << std::setprecision(1)
                  << (elapsed / config.test_duration * 100.0) << "% "
                  << "(" << elapsed << "/" << config.test_duration << "s)"
                  << std::flush;

        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    std::cout << "\n完成！" << std::endl;

    // 等待跟踪线程结束
    if (tracking_thread.joinable())
    {
        tracking_thread.join();
    }

    // 停止采样线程
    g_sampling = false;
    if (sampling_thread.joinable())
    {
        sampling_thread.join();
    }

    std::cout << "\n数据记录完成！" << std::endl;
    std::cout << "目标位置文件: " << target_filename.str() << std::endl;
    std::cout << "实际位置文件: " << actual_filename.str() << std::endl;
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
