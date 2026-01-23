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
    double sine_amplitude = 10.0 * (M_PI / 180); // 正弦幅值：10度
    double sine_frequency = 0.5;                 // 正弦频率：0.5 Hz
    double test_duration = 10.0;                 // 测试时长：10秒
    double control_rate = 50.0;                  // 控制频率：50 Hz
    double sample_rate = 100.0;                  // 采样频率：100 Hz
    int test_joint = 0;                          // 测试关节编号（0表示第一个关节）
    double speed_fraction = 0.3;                 // 速度比率
};

// 数据记录结构
struct DataRecord
{
    double timestamp;                     // 时间戳
    std::vector<double> target_positions; // 目标位置
    std::vector<double> actual_positions; // 实际位置
};

// 全局变量
std::vector<DataRecord> g_data_records; // 数据记录
std::mutex g_data_mutex;                // 数据互斥锁
std::atomic<bool> g_running(false);     // 运行标志
std::atomic<bool> g_sampling(false);    // 采样标志
std::string g_output_dir;               // 输出目录路径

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

    while (g_sampling)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        // 读取当前关节位置
        std::vector<double> actual_positions = robot_interface->getRobotState()->getJointPositions();

        // 记录数据（注意：这里target_positions会在主线程中更新）
        {
            std::lock_guard<std::mutex> lock(g_data_mutex);
            if (!g_data_records.empty())
            {
                // 更新最新记录的实际位置
                g_data_records.back().actual_positions = actual_positions;
            }
        }

        // 控制采样频率
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    std::cout << "位置采样线程已停止" << std::endl;
}

// 生成正弦目标位置
std::vector<double> generateSineTarget(const std::vector<double> &initial_positions,
                                       double time,
                                       int joint_index,
                                       const TestConfig &config)
{
    std::vector<double> target = initial_positions;

    // 对指定关节添加正弦偏移
    double sine_offset = config.sine_amplitude * std::sin(2 * M_PI * config.sine_frequency * time);
    target[joint_index] += sine_offset;

    return target;
}

// 执行精度测试
void performPrecisionTest(RobotInterfacePtr robot_interface, const TestConfig &config)
{
    std::cout << "\n========== 开始关节精度测试 ==========" << std::endl;
    std::cout << "测试关节: Joint " << (config.test_joint + 1) << std::endl;
    std::cout << "正弦幅值: " << (config.sine_amplitude * 180 / M_PI) << " 度" << std::endl;
    std::cout << "正弦频率: " << config.sine_frequency << " Hz" << std::endl;
    std::cout << "测试时长: " << config.test_duration << " 秒" << std::endl;
    std::cout << "控制频率: " << config.control_rate << " Hz" << std::endl;
    std::cout << "采样频率: " << config.sample_rate << " Hz" << std::endl;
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
    std::cout << std::endl
              << std::endl;

    // 设置速度比率
    robot_interface->getMotionControl()->setSpeedFraction(config.speed_fraction);

    // 清空数据记录
    {
        std::lock_guard<std::mutex> lock(g_data_mutex);
        g_data_records.clear();
    }

    // 启动采样线程
    g_sampling = true;
    std::thread sampling_thread(positionSamplingThread, robot_interface, config);

    // 开始测试
    auto start_time = std::chrono::high_resolution_clock::now();
    double dt = 1.0 / config.control_rate;
    int iteration = 0;

    g_running = true;

    while (g_running)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        // 检查是否超时
        if (elapsed >= config.test_duration)
        {
            g_running = false;
            break;
        }

        // 生成正弦目标位置
        std::vector<double> target_positions = generateSineTarget(
            initial_positions, elapsed, config.test_joint, config);

        // 发送运动指令（使用moveJoint进行关节运动）
        // 注意：这里使用较高的速度和加速度以提高响应性
        robot_interface->getMotionControl()->moveJoint(
            target_positions,
            200 * (M_PI / 180), // 速度 200度/秒
            200 * (M_PI / 180), // 加速度 200度/秒²
            0, 0);

        // 记录目标位置和时间戳
        {
            std::lock_guard<std::mutex> lock(g_data_mutex);
            DataRecord record;
            record.timestamp = elapsed;
            record.target_positions = target_positions;
            record.actual_positions = initial_positions; // 先用初始值，会在采样线程中更新
            g_data_records.push_back(record);
        }

        // 进度显示
        if (iteration % 10 == 0)
        {
            std::cout << "\r进度: " << std::fixed << std::setprecision(1)
                      << (elapsed / config.test_duration * 100) << "% "
                      << "时间: " << std::setprecision(2) << elapsed << "s   " << std::flush;
        }

        iteration++;

        // 控制发送频率
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    std::cout << std::endl
              << "\n测试运动完成，等待采样线程停止..." << std::endl;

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
    file << "timestamp,";
    for (int i = 0; i < 6; i++)
    {
        file << "target_j" << (i + 1) << ",";
    }
    for (int i = 0; i < 6; i++)
    {
        file << "actual_j" << (i + 1);
        if (i < 5)
            file << ",";
    }
    file << "\n";

    // 写入数据
    std::lock_guard<std::mutex> lock(g_data_mutex);
    for (const auto &record : g_data_records)
    {
        file << std::fixed << std::setprecision(6) << record.timestamp << ",";

        // 目标位置（转换为度）
        for (size_t i = 0; i < record.target_positions.size(); i++)
        {
            file << (record.target_positions[i] * 180 / M_PI) << ",";
        }

        // 实际位置（转换为度）
        for (size_t i = 0; i < record.actual_positions.size(); i++)
        {
            file << (record.actual_positions[i] * 180 / M_PI);
            if (i < record.actual_positions.size() - 1)
                file << ",";
        }
        file << "\n";
    }

    file.close();
    std::cout << "数据已保存到: " << filename << std::endl;
}

// 计算并显示统计信息
void calculateStatistics(const TestConfig &config)
{
    std::lock_guard<std::mutex> lock(g_data_mutex);

    if (g_data_records.empty())
    {
        std::cout << "没有数据记录" << std::endl;
        return;
    }

    int joint_idx = config.test_joint;
    std::vector<double> errors;
    double max_error = 0.0;
    double min_error = 0.0;
    double sum_error = 0.0;
    double sum_squared_error = 0.0;

    for (const auto &record : g_data_records)
    {
        if (joint_idx < record.target_positions.size() &&
            joint_idx < record.actual_positions.size())
        {
            double error = record.actual_positions[joint_idx] - record.target_positions[joint_idx];
            errors.push_back(error);
            sum_error += error;
            sum_squared_error += error * error;

            if (error > max_error)
                max_error = error;
            if (error < min_error)
                min_error = error;
        }
    }

    double mean_error = sum_error / errors.size();
    double variance = (sum_squared_error / errors.size()) - (mean_error * mean_error);
    double std_dev = std::sqrt(variance);

    std::cout << "\n========== 统计结果 ==========" << std::endl;
    std::cout << "测试关节: Joint " << (joint_idx + 1) << std::endl;
    std::cout << "数据点数: " << errors.size() << std::endl;
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "平均误差: " << (mean_error * 180 / M_PI) << " 度" << std::endl;
    std::cout << "标准差: " << (std_dev * 180 / M_PI) << " 度" << std::endl;
    std::cout << "最大误差: " << (max_error * 180 / M_PI) << " 度" << std::endl;
    std::cout << "最小误差: " << (min_error * 180 / M_PI) << " 度" << std::endl;
    std::cout << "均方根误差(RMSE): " << (std::sqrt(sum_squared_error / errors.size()) * 180 / M_PI) << " 度" << std::endl;
    std::cout << "==============================\n"
              << std::endl;
}

int main(int argc, char **argv)
{
#ifdef WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif

    // 测试配置
    TestConfig config;

    // 可以从命令行参数修改配置
    if (argc > 1)
    {
        config.test_joint = std::atoi(argv[1]) - 1; // 从1开始计数转换为0开始
    }
    if (argc > 2)
    {
        config.sine_amplitude = std::atof(argv[2]) * (M_PI / 180);
    }
    if (argc > 3)
    {
        config.sine_frequency = std::atof(argv[3]);
    }
    if (argc > 4)
    {
        config.test_duration = std::atof(argv[4]);
    }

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

        // 创建输出目录
        g_output_dir = generateOutputDirectory(config.test_joint);
        if (!createDirectory(g_output_dir))
        {
            std::cerr << "错误：无法创建输出目录 " << g_output_dir << std::endl;
            return -1;
        }
        std::cout << "\n输出目录: " << g_output_dir << "\n"
                  << std::endl;

        // 执行精度测试
        performPrecisionTest(robot_interface, config);

        // 保存数据
        std::string filename = g_output_dir + "/joint_precision_test_j" +
                               std::to_string(config.test_joint + 1) +
                               "_" + std::to_string(static_cast<int>(config.sine_frequency * 10)) +
                               "Hz.csv";
        saveDataToCSV(filename, config);

        // 计算统计信息
        calculateStatistics(config);

        // 断开连接
        rpc_cli->logout();
        rpc_cli->disconnect();
        std::cout << "已断开连接" << std::endl;
    }
    catch (const std::exception &e)
    {
        std::cerr << "错误: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
