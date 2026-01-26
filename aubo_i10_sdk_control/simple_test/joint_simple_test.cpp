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
#define LOCAL_IP "192.168.3.60"
#define RPC_PORT 30004
#define DATA_BASE_DIR "/home/xuhongwei/AUBO_i10/aubo_i10_sdk_control/data"

// 测试参数
struct TestConfig
{
    double step_size = 30.0 * (M_PI / 180);      // 位置增量：30度
    double sample_rate = 100.0;                  // 采样频率：100 Hz
    int test_joint = 0;                          // 测试关节编号（0表示第一个关节）
    double speed = 60.0 * (M_PI / 180);          // 运动速度：60度/秒
    double acceleration = 60.0 * (M_PI / 180);   // 加速度：60度/秒²
    double hold_time = 0.1;                      // 第一次指令保持时间：0.1秒
    double stop_window = 0.5;                    // 判定停止的连续静止时间：0.5秒
    double stop_threshold = 0.05 * (M_PI / 180); // 判定停止的阈值：0.05度
    double max_wait = 10.0;                      // 最长等待停止时间：10秒
};

// 数据记录结构
struct DataRecord
{
    double timestamp;       // 时间戳
    double target_position; // 目标位置（单关节）
    double actual_position; // 实际位置（单关节）
};

// 全局变量
std::vector<DataRecord> g_data_records;   // 数据记录
std::mutex g_data_mutex;                  // 数据互斥锁
std::atomic<bool> g_sampling(false);      // 采样标志
std::string g_output_dir;                 // 输出目录路径
double g_target_position = 0.0;           // 当前目标位置
std::mutex g_target_mutex;                // 目标位置互斥锁
std::atomic<bool> g_robot_stopped(false); // 机械臂是否停止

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
        << "_joint" << (joint_num + 1);

    return oss.str();
}

// 获取初始关节位置
std::vector<double> getInitialJointPositions(RobotInterfacePtr robot_interface)
{
    return robot_interface->getRobotState()->getJointPositions();
}

// 位置采样线程
void positionSamplingThread(RobotInterfacePtr robot_interface, const TestConfig &config)
{
    auto start_time = std::chrono::high_resolution_clock::now();
    double dt = 1.0 / config.sample_rate;

    std::cout << "位置采样线程已启动，采样频率: " << config.sample_rate << " Hz" << std::endl;

    double last_position = 0.0;
    int stable_count = 0;
    int required_stable_samples = static_cast<int>(config.stop_window * config.sample_rate);
    if (required_stable_samples < 1)
    {
        required_stable_samples = 1;
    }

    while (g_sampling)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        // 读取当前关节位置
        std::vector<double> all_positions = robot_interface->getRobotState()->getJointPositions();
        double actual_position = all_positions[config.test_joint];

        // 获取当前目标位置
        double target_position;
        {
            std::lock_guard<std::mutex> lock(g_target_mutex);
            target_position = g_target_position;
        }

        // 记录采样数据
        {
            std::lock_guard<std::mutex> lock(g_data_mutex);
            DataRecord record;
            record.timestamp = elapsed;
            record.target_position = target_position;
            record.actual_position = actual_position;
            g_data_records.push_back(record);
        }

        // 检测机械臂是否停止（位置变化小于阈值）
        double delta = std::abs(actual_position - last_position);
        if (delta < config.stop_threshold)
        {
            stable_count++;
        }
        else
        {
            stable_count = 0;
        }

        if (stable_count >= required_stable_samples)
        {
            g_robot_stopped = true;
        }

        last_position = actual_position;

        // 控制采样频率
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    std::cout << "位置采样线程已停止" << std::endl;
}

// 执行简易测试（仅发送两条指令）
void performSimpleTest(RobotInterfacePtr robot_interface, const TestConfig &config)
{
    std::cout << "\n========== 开始简易关节测试 ==========" << std::endl;
    std::cout << "测试关节: Joint " << (config.test_joint + 1) << std::endl;
    std::cout << "位置增量: " << (config.step_size * 180 / M_PI) << " 度" << std::endl;
    std::cout << "运动速度: " << (config.speed * 180 / M_PI) << " 度/秒" << std::endl;
    std::cout << "加速度: " << (config.acceleration * 180 / M_PI) << " 度/秒²" << std::endl;
    std::cout << "采样频率: " << config.sample_rate << " Hz" << std::endl;
    std::cout << "保持时间: " << config.hold_time << " 秒" << std::endl;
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

    // 计算目标位置
    std::vector<double> target_positions = initial_positions;
    target_positions[config.test_joint] += config.step_size;

    std::cout << "目标位置 Joint " << (config.test_joint + 1) << ": "
              << (target_positions[config.test_joint] * 180 / M_PI) << " 度" << std::endl;
    std::cout << "位置增量: " << (config.step_size * 180 / M_PI) << " 度\n"
              << std::endl;

    // 设置初始目标位置
    {
        std::lock_guard<std::mutex> lock(g_target_mutex);
        g_target_position = initial_positions[config.test_joint];
    }

    // 清空数据记录
    {
        std::lock_guard<std::mutex> lock(g_data_mutex);
        g_data_records.clear();
    }

    // 重置停止标志
    g_robot_stopped = false;

    // 启动采样线程
    g_sampling = true;
    std::thread sampling_thread(positionSamplingThread, robot_interface, config);

    std::cout << "开始简易运动..." << std::endl;
    auto start_time = std::chrono::high_resolution_clock::now();

    // 第一次指令：目标位置 = 初始位置 + 指定角度
    {
        std::lock_guard<std::mutex> lock(g_target_mutex);
        g_target_position = target_positions[config.test_joint];
    }

    robot_interface->getMotionControl()->moveJoint(
        target_positions,
        config.speed,
        config.acceleration,
        0, 0);

    // 等待0.1s后发送第二次指令
    std::this_thread::sleep_for(std::chrono::duration<double>(config.hold_time));

    // 第二次指令：目标位置 = 初始位置
    {
        std::lock_guard<std::mutex> lock(g_target_mutex);
        g_target_position = initial_positions[config.test_joint];
    }

    robot_interface->getMotionControl()->moveJoint(
        initial_positions,
        config.speed,
        config.acceleration,
        0, 0);

    // 等待机械臂停止（由采样线程监控）
    std::cout << "记录响应数据中";
    auto start_time_loop = std::chrono::high_resolution_clock::now();

    while (!g_robot_stopped)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        if (elapsed >= config.max_wait)
        {
            std::cout << "\n达到最长等待时间，停止采样。" << std::endl;
            break;
        }

        std::cout << "." << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    std::cout << "\n完成！" << std::endl;

    // 停止采样线程
    g_sampling = false;
    if (sampling_thread.joinable())
    {
        sampling_thread.join();
    }

    std::cout << "采集数据点数: " << g_data_records.size() << std::endl;
}

// 保存数据到CSV文件
void saveDataToCSV(const std::string &filename, const TestConfig &config)
{
    std::ofstream file(filename);
    if (!file.is_open())
    {
        std::cerr << "无法打开文件: " << filename << std::endl;
        return;
    }

    // 写入表头
    file << "timestamp,target_position,actual_position\n";

    // 写入数据
    std::lock_guard<std::mutex> lock(g_data_mutex);
    for (const auto &record : g_data_records)
    {
        file << std::fixed << std::setprecision(6)
             << record.timestamp << ","
             << (record.target_position * 180 / M_PI) << ","
             << (record.actual_position * 180 / M_PI) << "\n";
    }

    file.close();
    std::cout << "数据已保存到: " << filename << std::endl;
}

// 主函数
int main(int argc, char **argv)
{
    // 解析命令行参数
    TestConfig config;

    if (argc >= 2)
        config.test_joint = std::atoi(argv[1]) - 1; // 用户输入1-6，内部使用0-5
    if (argc >= 3)
        config.step_size = std::atof(argv[2]) * (M_PI / 180); // 转换为弧度
    if (argc >= 4)
        config.speed = std::atof(argv[3]) * (M_PI / 180);
    if (argc >= 5)
        config.max_wait = std::atof(argv[4]);

    std::cout << "\n===== 机械臂关节简易测试程序 =====" << std::endl;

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
        performSimpleTest(robot_interface, config);

        // 保存数据
        std::ostringstream filename;
        filename << g_output_dir << "/joint_simple_test_j" << (config.test_joint + 1)
                 << "_" << std::fixed << std::setprecision(0)
                 << (config.step_size * 180 / M_PI) << "deg.csv";

        saveDataToCSV(filename.str(), config);

        std::cout << "\n========== 测试完成 ==========" << std::endl;
        std::cout << "数据文件: " << filename.str() << std::endl;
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
