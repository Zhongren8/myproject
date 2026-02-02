# AUBO i10 SDK 控制测试工具集

本工具集用于测试 AUBO i10 机械臂的关节控制性能，包括**透传伺服模式**测试和**规划运动模式**测试，真实评估机械臂的动态响应特性。

## 📦 系统概述

基于 **AUBO SDK 0.24.1-rc.3** 开发的 C++ 测试工具集，直接调用底层 SDK 接口，支持：
- ✅ **透传伺服模式** (Servo Mode): 直接控制关节电机，绕过规划器
- ✅ **规划运动模式** (Joint Mode): 通过控制柜规划器执行轨迹
- ✅ **阶跃响应测试**: 评估系统响应速度、超调量、稳态误差
- ✅ **正弦波跟踪测试**: 评估频率响应、相位延迟、幅值衰减
- ✅ **自动数据采集**: 200Hz 高频采样，独立线程记录
- ✅ **Python 分析脚本**: 自动生成性能分析图表和统计指标

---

## ⚠️ 重要说明

### 透传伺服模式 (setServoModeSelect(2))
- **直接控制电机**，不经过规划器平滑处理
- 测试**从当前位置开始**，无需预先移动到初始位置
- 真实反映电机本身的响应特性和动态性能
- **无碰撞检测**，需确保运动范围安全
- 超过 5×servo_time 未收到指令自动退出

### 规划运动模式 (moveJoint)
- 通过控制柜规划器平滑处理
- 包含碰撞检测和轨迹优化
- 测试整体系统的运动性能

---

## 📁 目录结构

```
aubo_i10_sdk_control/
├── servo_step_test/              # 伺服阶跃响应测试（透传模式）
│   ├── servo_step_test.cpp                # C++ 测试程序
│   ├── analyze_servo_step_test.py         # Python 分析脚本
│   └── build_and_run_servo_step.sh        # 一键构建运行脚本
│
├── servo_sine_test/              # 正弦波伺服跟踪测试（透传模式）
│   ├── servo_sine_test.cpp                # C++ 测试程序
│   ├── analyze_servo_sine_test.py         # Python 分析脚本
│   └── build_and_run_servo_sine.sh        # 一键构建运行脚本
│
├── bin/                          # 编译生成的可执行文件
│   ├── servo_step_test                    # 伺服阶跃测试
│   ├── servo_sine_test                    # 伺服正弦测试
│   ├── joint_step_test                    # 规划阶跃测试（未集成脚本）
│   ├── joint_sine_test                    # 规划正弦测试（未集成脚本）
│   └── joint_simple_test                  # 简单关节测试（未集成脚本）
│
├── data/                         # 测试数据存储目录（自动生成时间戳子目录）
│   └── YYYYMMDD_HHMMSS_servo_[type]_joint[N]/
│
├── aubo_sdk-0.24.1-rc.3/        # AUBO SDK 库文件
│   ├── include/                          # SDK 头文件
│   ├── lib/                              # SDK 动态库
│   └── share/                            # SDK 资源文件
│
├── build/                        # CMake 编译临时文件
├── CMakeLists.txt                # CMake 构建配置
├── COLCON_IGNORE                 # ROS2 忽略标记
└── README.md                     # 本文档
```

---

## 🚀 快速启动

### 环境要求

- **OS**: Ubuntu 22.04 LTS (推荐) 或 Ubuntu 20.04
- **编译器**: g++ 支持 C++14 标准
- **CMake**: 3.5+
- **Python**: 3.x
- **网络**: 机械臂与计算机同网段（默认 192.168.3.x）

### 依赖安装

```bash
# 安装编译工具
sudo apt update
sudo apt install -y build-essential cmake

# 安装 Python 分析依赖
pip3 install pandas matplotlib numpy
```

### 1. 伺服阶跃响应测试（推荐）

```bash
cd servo_step_test

# 编译程序
./build_and_run_servo_step.sh build

# 运行测试（默认参数：关节1，10度，前瞻0.1s，增益200，3秒）
./build_and_run_servo_step.sh run

# 自定义参数：关节号 阶跃幅值(度) 前瞻时间(s) 比例增益 时长(s)
./build_and_run_servo_step.sh run 1 10 0.1 200 3
./build_and_run_servo_step.sh run 2 5 0.05 150 5

# 列出所有测试数据
./build_and_run_servo_step.sh list

# 分析指定测试数据
./build_and_run_servo_step.sh analyze ../data/20260127_servo_step_joint1/
```

### 2. 正弦波伺服跟踪测试（推荐）

```bash
cd servo_sine_test

# 编译程序
./build_and_run_servo_sine.sh build

# 运行测试（默认参数：关节1，10度，0.2Hz，前瞻0.1s，增益200，10秒）
./build_and_run_servo_sine.sh run

# 自定义参数：关节号 幅值(度) 频率(Hz) 前瞻时间(s) 比例增益 时长(s)
./build_and_run_servo_sine.sh run 1 10 0.2 0.1 200 10
./build_and_run_servo_sine.sh run 5 10 0.5 0.1 200 20

# 列出所有测试数据
./build_and_run_servo_sine.sh list

# 分析指定测试数据
./build_and_run_servo_sine.sh analyze ../data/20260127_servo_sine_joint1_0.20Hz_10deg/
```

### 3. 测试工作流程

1. **网络连接**: 确保机械臂与计算机在同一网段（检查 192.168.3.60 是否可达）
2. **启动机械臂**: 打开控制柜电源，等待系统初始化完成
3. **手动定位**: 将机械臂移动到合适的测试位置（建议中间位置，避免关节限位）
4. **运行测试**: 执行测试脚本，程序从当前位置开始测试
5. **自动保存**: 测试数据自动保存到 `data/YYYYMMDD_HHMMSS_*/` 目录
6. **自动分析**: 测试完成后自动调用 Python 脚本生成分析图表

---

## 📊 参数配置详解

### 伺服阶跃响应测试参数

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| **关节号** | 1 | 1-6 | 要测试的关节编号（1=基座，6=腕部） |
| **阶跃幅值** | 10° | 1-30° | 阶跃信号幅度（从当前位置开始） |
| **前瞻时间** | 0.1s | 0.03-0.2s | 越小响应越快，超调量越大 |
| **比例增益** | 200 | 100-200 | 越大到达时间越长，超调量越小 |
| **测试时长** | 3s | 2-10s | 测试持续时间，建议3-5秒 |

**使用示例**:
```bash
# 关节1，阶跃10度，快速响应（前瞻0.05s，增益150）
./build_and_run_servo_step.sh run 1 10 0.05 150 5

# 关节5，阶跃5度，稳定响应（前瞻0.15s，增益200）
./build_and_run_servo_step.sh run 5 5 0.15 200 3
```

### 正弦波伺服跟踪测试参数

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| **关节号** | 1 | 1-6 | 要测试的关节编号 |
| **幅值** | 10° | 1-30° | 正弦波幅值（以当前位置为中心） |
| **频率** | 0.2Hz | 0.1-1.0Hz | 正弦波频率，建议≤0.5Hz |
| **前瞻时间** | 0.1s | 0.03-0.2s | 影响跟踪精度和相位延迟 |
| **比例增益** | 200 | 100-200 | 影响跟踪误差和稳定性 |
| **测试时长** | 10s | 5-30s | 建议至少2-3个完整周期 |

**使用示例**:
```bash
# 关节1，0.1Hz低频，幅值10度（20个周期）
./build_and_run_servo_sine.sh run 1 10 0.1 0.1 200 20

# 关节5，0.5Hz中频，幅值5度（10个周期）
./build_and_run_servo_sine.sh run 5 5 0.5 0.1 200 20
```

### 固定参数（代码内配置）

| 参数 | 值 | 说明 |
|------|-----|------|
| **伺服频率** | 50Hz | servo_time = 0.02s，固定控制周期 |
| **采样频率** | 200Hz | 独立采样线程，不影响伺服控制 |
| **IP地址** | 192.168.3.60 | 机械臂控制柜IP（可在源码修改） |
| **RPC端口** | 30004 | SDK通信端口 |
| **数据目录** | data/ | 测试数据保存路径 |

---

## 📈 性能分析指标

### 阶跃响应分析 (analyze_servo_step_test.py)

自动计算以下指标：

| 指标 | 定义 | 工程意义 |
|------|------|----------|
| **上升时间** | 从10%到90%目标值的时间 | 系统响应速度 |
| **峰值时间** | 到达最大值的时间 | 最快到达时间 |
| **稳定时间** | 进入±2%误差带并保持的时间 | 系统稳定性 |
| **超调量** | 超出目标值的百分比 | 系统阻尼特性 |
| **稳态误差** | 最后10%数据的平均误差 | 控制精度 |

**生成图表**:
- 位置跟踪曲线（目标 vs 实际）
- 位置误差曲线
- 性能指标标注

### 正弦波跟踪分析 (analyze_servo_sine_test.py)

自动计算以下指标：

| 指标 | 定义 | 工程意义 |
|------|------|----------|
| **平均误差** | 跟踪误差的均值 | 系统偏差 |
| **误差标准差** | 跟踪误差的波动 | 跟踪稳定性 |
| **RMSE** | 均方根误差 | 综合跟踪精度 |
| **相位延迟** | 实际相对目标的时间延迟 | 系统响应滞后 |
| **幅值比** | 实际幅值/目标幅值 | 频率响应衰减 |

**生成图表**:
- 位置跟踪曲线（目标 vs 实际）
- 位置误差曲线
- 频率响应分析
- FFT频谱分析（可选）

---

## ⚙️ 技术实现细节

### 伺服模式说明（新版 API）

| 模式 | setServoModeSelect | 说明 |
|------|-------------------|------|
| **退出伺服** | 0 | 退出伺服模式，返回正常控制 |
| **规划伺服** | 1 | SDK对轨迹进行规划平滑 |
| **透传模式** | **2** | **直接控制电机，本工具使用** |

**API 版本对比**:
- **新版 API（本工具使用）**: `setServoModeSelect(mode)` / `getServoModeSelect()`
- **旧版 API（官方文档）**: `setServoMode(true/false)` / `isServoModeEnabled()`

### 控制架构

```
主程序线程 (50Hz)              采样线程 (200Hz)
     │                             │
     ├─> 连接机器人                │
     ├─> setServoModeSelect(2)    │
     │                             │
     ├─> 伺服控制循环              ├─> 采样循环
     │   ├─ 计算目标位置           │   ├─ 读取当前位置
     │   ├─ servoJoint(...)        │   ├─ 记录时间戳
     │   └─ sleep(20ms)            │   └─ 保存到缓冲区
     │                             │
     ├─> 等待稳定 (0.5s)           │
     ├─> setServoModeSelect(0)    │
     └─> 保存CSV数据               └─> 线程结束
```

### 核心参数

| 参数 | 值 | 说明 |
|------|-----|------|
| **伺服频率** | 50Hz | servo_time = 0.02s，固定控制周期 |
| **采样频率** | 200Hz | 独立采样线程，不影响伺服控制 |
| **超时保护** | 100ms | 超过 5×servo_time 未收到指令自动退出 |
| **透传模式** | mode=2 | 直接控制电机，无规划器平滑 |

### 程序执行流程

1. **初始化连接**: RPC 连接机械臂（IP: 192.168.3.60, Port: 30004），登录认证
2. **读取初始状态**: 获取当前关节位置，创建带时间戳的数据目录
3. **启动伺服模式**: `setServoModeSelect(2)` 进入透传模式，启动 200Hz 采样线程
4. **伺服控制循环** (50Hz): 阶跃测试立即跳变，正弦测试实时计算 `sin(2πft)`
5. **测试结束**: 等待稳定 (0.5s)，`setServoModeSelect(0)` 退出，保存 CSV 数据
6. **数据分析**: 自动调用 Python 脚本生成分析图表

### 数据存储格式

**目录命名**: `data/YYYYMMDD_HHMMSS_servo_[step|sine]_joint[N]_[params]/`

**CSV 格式**: `timestamp, target_position, actual_position` (单位：秒, 度, 度)

---

## 🔌 网络与依赖配置

### 连接配置（源码可修改）

| 配置项 | 默认值 | 修改位置 |
|--------|--------|----------|
| **IP地址** | 192.168.3.60 | `LOCAL_IP` 宏定义 |
| **RPC端口** | 30004 | `RPC_PORT` 宏定义 |
| **用户名** | aubo | login() 函数参数 |
| **密码** | 123456 | login() 函数参数 |
| **数据目录** | data/ | `DATA_BASE_DIR` 宏定义 |

**网络验证**:
```bash
ping 192.168.3.60          # 检查连通性
nc -zv 192.168.3.60 30004  # 检查 RPC 端口
```

### 系统依赖安装

```bash
# 编译工具（Ubuntu 22.04/20.04）
sudo apt update
sudo apt install -y build-essential cmake g++ make

# Python 分析依赖
pip3 install pandas matplotlib numpy scipy

# 或使用 apt 安装（Ubuntu）
sudo apt install -y python3-pandas python3-matplotlib python3-numpy python3-scipy
```

### AUBO SDK

- **版本**: 0.24.1-rc.3（包含在项目中）
- **路径**: `aubo_sdk-0.24.1-rc.3/`
- **内容**: `include/` (头文件), `lib/` (libaubo_sdk.so), `share/` (资源)

---

## 📝 安全与使用规范

### ⚠️ 透传模式风险

| 风险项 | 说明 | 防护措施 |
|--------|------|----------|
| **无碰撞检测** | 直接控制电机，绕过安全检查 | 确保测试区域无障碍物 |
| **无轨迹规划** | 无平滑处理，可能突变 | 合理设置幅值和频率 |
| **超时风险** | >100ms 无指令自动退出 | 网络稳定，建议有线连接 |

### ✅ 测试前检查清单

- [ ] 机械臂周围 1米范围无障碍物
- [ ] 当前关节位置远离限位（建议中间位置）
- [ ] 测试幅值合理（阶跃 5-15°，正弦 5-20°）
- [ ] 网络延迟 <10ms（ping 检测）
- [ ] 急停按钮易于触及
- [ ] 示教器已准备好

### 推荐参数范围

| 测试类型 | 幅值 | 频率 | 前瞻时间 | 增益 |
|----------|------|------|----------|------|
| **阶跃（快速）** | 5-10° | - | 0.05s | 150 |
| **阶跃（稳定）** | 5-15° | - | 0.15s | 200 |
| **正弦（低频）** | 10-20° | 0.1-0.2Hz | 0.1s | 200 |
| **正弦（中频）** | 5-10° | 0.3-0.5Hz | 0.1s | 200 |

---

## 🔧 编译与构建

### 使用 CMake 手动编译

```bash
cd /home/xuhongwei/AUBO_i10/aubo_i10_sdk_control
mkdir -p build && cd build
cmake ..
make -j4
ls -l ../bin/  # 查看生成的可执行文件
```

### 使用脚本快速编译

```bash
# 伺服阶跃测试
cd servo_step_test
./build_and_run_servo_step.sh build

# 伺服正弦测试
cd servo_sine_test
./build_and_run_servo_sine.sh build
```

### 清理编译文件

```bash
cd servo_step_test
./build_and_run_servo_step.sh clean

# 或手动删除
rm -rf build/ bin/
```

---

## 📚 参考资料与版本信息

### 官方文档

- [AUBO SDK 官方文档](https://docs.aubo-robotics.cn/aubo_sdk_docs/)
- [servoJoint 接口使用指南](https://docs.aubo-robotics.cn/application_notes/53-servoj/)
- [AUBO 机械臂用户手册](https://www.aubo-robotics.cn/support/)

### 技术说明

- 本工具使用**新版 API** (`setServoModeSelect`)，与官方文档部分示例不同
- 透传伺服模式 (mode=2) 是 SDK 0.24.x 版本新增功能
- 采样线程与伺服线程分离，确保数据采集精度

### 版本历史

| 版本 | 日期 | 更新内容 |
|------|------|----------|
| **v1.0** | 2026-01-27 | 初始版本：伺服阶跃和正弦测试 |
|  |  | 集成自动化脚本和 Python 分析工具 |
|  |  | 200Hz 采样 + 50Hz 伺服控制 |

**当前配置**: AUBO SDK 0.24.1-rc.3 | Ubuntu 22.04 | GCC 11.4.0 | Python 3.10+

---

## 📧 项目信息

- **项目路径**: `/home/xuhongwei/AUBO_i10/aubo_i10_sdk_control`
- **数据目录**: `/home/xuhongwei/AUBO_i10/aubo_i10_sdk_control/data`
- **许可证**: 基于 AUBO SDK 开发，仅供学习和测试使用


