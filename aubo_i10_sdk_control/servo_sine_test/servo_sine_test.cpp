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
    double amplitude = 10.0 * (M_PI / 180); // 正弦波幅值：10度
    double frequency = 0.2;                 // 正弦波频率：0.2Hz
    double servo_time = 0.01;               // 伺服周期：10ms（100Hz控制频率）
    double sample_rate = 200.0;             // 采样频率：200 Hz
    double test_duration = 10.0;            // 测试时长：10秒（至少2个完整周期）
    int test_joint = 0;                     // 测试关节编号（0表示第一个关节）
    double lookahead_time = 0.1;            // 前瞻时间：0.1s [0.03, 0.2]
    double gain = 200.0;                    // 比例增益：200 [100, 200]
};

// 数据记录结构
struct DataRecord
{
    double timestamp;       // 时间戳
    double target_position; // 目标位置（单关节）
    double actual_position; // 实际位置（单关节）
};

// 全局变量
std::vector<DataRecord> g_data_records; // 数据记录
std::mutex g_data_mutex;                // 数据互斥锁
std::atomic<bool> g_sampling(false);    // 采样标志
std::string g_output_dir;               // 输出目录路径
double g_target_position = 0.0;         // 当前目标位置
std::mutex g_target_mutex;              // 目标位置互斥锁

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
std::string generateOutputDirectory(int joint_num, double freq, double amp)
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
        << "_servo_sine_joint" << (joint_num + 1)
        << "_" << std::fixed << std::setprecision(2) << freq << "Hz"
        << "_" << std::fixed << std::setprecision(0) << (amp * 180 / M_PI) << "deg";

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

        // 控制采样频率
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    std::cout << "位置采样线程已停止" << std::endl;
}

// 执行正弦波伺服测试
int performServoSineTest(RobotInterfacePtr robot_interface, const TestConfig &config)
{
    std::cout << "\n========== 开始正弦波伺服跟踪测试 ==========" << std::endl;
    std::cout << "测试关节: Joint " << (config.test_joint + 1) << std::endl;
    std::cout << "正弦幅值: " << (config.amplitude * 180 / M_PI) << " 度" << std::endl;
    std::cout << "正弦频率: " << config.frequency << " Hz" << std::endl;
    std::cout << "伺服周期: " << (config.servo_time * 1000) << " ms" << std::endl;
    std::cout << "前瞻时间: " << config.lookahead_time << " s" << std::endl;
    std::cout << "比例增益: " << config.gain << std::endl;
    std::cout << "测试时长: " << config.test_duration << " 秒" << std::endl;
    std::cout << "采样频率: " << config.sample_rate << " Hz" << std::endl;
    std::cout << "完整周期数: " << (config.test_duration * config.frequency) << std::endl;
    std::cout << "=============================================\n"
              << std::endl;

    // 获取初始关节位置（作为正弦波中心点）
    std::vector<double> center_positions = getInitialJointPositions(robot_interface);
    double center_position = center_positions[config.test_joint];

    std::cout << "初始关节位置 (度): ";
    for (size_t i = 0; i < center_positions.size(); i++)
    {
        std::cout << (center_positions[i] * 180 / M_PI);
        if (i < center_positions.size() - 1)
            std::cout << ", ";
    }
    std::cout << "\n"
              << std::endl;

    std::cout << "正弦波中心位置 Joint " << (config.test_joint + 1) << ": "
              << (center_position * 180 / M_PI) << " 度" << std::endl;
    std::cout << "位置范围: [" << ((center_position - config.amplitude) * 180 / M_PI)
              << ", " << ((center_position + config.amplitude) * 180 / M_PI) << "] 度\n"
              << std::endl;

    // 设置初始目标位置
    {
        std::lock_guard<std::mutex> lock(g_target_mutex);
        g_target_position = center_position;
    }

    // 清空数据记录
    {
        std::lock_guard<std::mutex> lock(g_data_mutex);
        g_data_records.clear();
    }

    // 开启伺服模式 (使用新API: 2-透传模式，直接控制电机)
    std::cout << "开启透传伺服模式..." << std::endl;
    int ret = robot_interface->getMotionControl()->setServoModeSelect(2);
    if (ret != 0)
    {
        std::cerr << "setServoModeSelect(2) 返回错误码: " << ret << std::endl;
    }

    // 等待进入伺服模式
    int wait_count = 0;
    while (robot_interface->getMotionControl()->getServoModeSelect() != 2)
    {
        if (wait_count++ > 50)
        {
            std::cerr << "伺服模式使能失败！" << std::endl;
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "伺服模式已开启" << std::endl;

    // 启动采样线程
    g_sampling = true;
    std::thread sampling_thread(positionSamplingThread, robot_interface, config);

    // 短暂延时确保采样开始
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::cout << "开始正弦波运动..." << std::endl;
    auto start_time = std::chrono::high_resolution_clock::now();

    // 伺服控制循环
    std::cout << "伺服控制中";
    int servo_count = 0;
    std::vector<double> target_positions = center_positions;

    while (true)
    {
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();

        if (elapsed >= config.test_duration)
        {
            break;
        }

        // 计算正弦波目标位置: center + amplitude * sin(2*PI*frequency*t)
        double sine_offset = config.amplitude * std::sin(2.0 * M_PI * config.frequency * elapsed);
        double target_joint_position = center_position + sine_offset;

        // 更新目标位置（用于采样记录）
        {
            std::lock_guard<std::mutex> lock(g_target_mutex);
            g_target_position = target_joint_position;
        }

        // 更新目标位置数组
        target_positions[config.test_joint] = target_joint_position;

        // 发送伺服指令
        ret = robot_interface->getMotionControl()->servoJoint(
            target_positions,
            0.0,                   // a: 加速度（目前不可用）
            0.0,                   // v: 速度（目前不可用）
            config.servo_time,     // t: 运行时间
            config.lookahead_time, // lookahead_time: 前瞻时间
            config.gain);          // gain: 比例增益

        if (ret != 0 && ret != 2 && ret != 3) // 2=队列满, 3=忙
        {
            std::cerr << "\nservoJoint 返回错误码: " << ret << std::endl;
        }

        servo_count++;
        if (servo_count % 200 == 0)
        {
            std::cout << "." << std::flush;
        }

        // 伺服周期等待
        std::this_thread::sleep_for(std::chrono::duration<double>(config.servo_time));
    }

    std::cout << "\n伺服指令发送次数: " << servo_count << std::endl;

    // 等待机械臂稳定
    std::cout << "等待机械臂稳定..." << std::endl;
    while (!robot_interface->getRobotState()->isSteady())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "机械臂已稳定" << std::endl;

    // 停止采样线程
    g_sampling = false;
    if (sampling_thread.joinable())
    {
        sampling_thread.join();
    }

    // 关闭伺服模式 (使用新API: 0-退出伺服模式)
    std::cout << "关闭伺服模式..." << std::endl;
    robot_interface->getMotionControl()->setServoModeSelect(0);

    // 等待退出伺服模式
    wait_count = 0;
    while (robot_interface->getMotionControl()->getServoModeSelect() != 0)
    {
        if (wait_count++ > 50)
        {
            std::cerr << "伺服模式失能失败！" << std::endl;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "伺服模式已关闭" << std::endl;

    std::cout << "采集数据点数: " << g_data_records.size() << std::endl;

    return 0;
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
        config.amplitude = std::atof(argv[2]) * (M_PI / 180); // 转换为弧度
    if (argc >= 4)
        config.frequency = std::atof(argv[3]);
    if (argc >= 5)
        config.lookahead_time = std::atof(argv[4]);
    if (argc >= 6)
        config.gain = std::atof(argv[5]);
    if (argc >= 7)
        config.test_duration = std::atof(argv[6]);

    std::cout << "\n===== 机械臂关节正弦波伺服跟踪测试程序 =====" << std::endl;
    std::cout << "使用 servoJoint 接口直接控制关节电机" << std::endl;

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
        g_output_dir = generateOutputDirectory(config.test_joint, config.frequency, config.amplitude);
        if (!createDirectory(g_output_dir))
        {
            std::cerr << "无法创建输出目录: " << g_output_dir << std::endl;
            rpc_cli->logout();
            rpc_cli->disconnect();
            return -1;
        }
        std::cout << "输出目录: " << g_output_dir << std::endl;

        // 执行测试
        int ret = performServoSineTest(robot_interface, config);
        if (ret != 0)
        {
            std::cerr << "测试执行失败" << std::endl;
        }

        // 保存数据
        std::ostringstream filename;
        filename << g_output_dir << "/servo_sine_test_j" << (config.test_joint + 1)
                 << "_" << std::fixed << std::setprecision(2) << config.frequency << "Hz"
                 << "_" << std::fixed << std::setprecision(0) << (config.amplitude * 180 / M_PI) << "deg.csv";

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
