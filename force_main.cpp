
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include "modbus_controller.h"

// =========================
// 标幺换算函数
// =========================

// 力值(N) -> 标幺值(0~16384)
// 手册给出：16384 对应 200N
uint16_t convert_force_to_unnormalized_value(double target_force_n,
                                             double max_force_n = 200.0,
                                             double max_ump = 16384.0) 
{
    double clamped_force = target_force_n;
    if (clamped_force < 0.0) {
        clamped_force = 0.0;
    }
    if (clamped_force > max_force_n) {
        clamped_force = max_force_n;
    }

    return static_cast<uint16_t>(std::lround((clamped_force / max_force_n) * max_ump));
}

// 标幺值 -> 力值(N)
double convert_unnormalized_value_to_force(uint16_t force_ump,
                                           double max_force_n = 200.0,
                                           double max_ump = 16384.0) {
    return (static_cast<double>(force_ump) / max_ump) * max_force_n;
}

// 读取寄存器并按有符号16位解释
int16_t read_signed_register(ModbusController& controller, uint16_t reg_addr) {
    uint16_t raw = controller.read_register(reg_addr);
    return static_cast<int16_t>(raw);
}

// 打印故障码 bit 含义
void print_fault_info(uint16_t fault_code) {
    if (fault_code == 0) {
        std::cout << "[INFO] fault_code = 0, no fault." << std::endl;
        return;
    }

    std::cout << "[WARN] fault_code = 0x"
              << std::hex << std::setw(4) << std::setfill('0') << fault_code
              << std::dec << std::setfill(' ') << std::endl;

    if (fault_code & (1u << 0))  std::cout << "  - bit0 : 堵转" << std::endl;
    if (fault_code & (1u << 1))  std::cout << "  - bit1 : 过温" << std::endl;
    if (fault_code & (1u << 2))  std::cout << "  - bit2 : 过流" << std::endl;
    if (fault_code & (1u << 3))  std::cout << "  - bit3 : 电机异常" << std::endl;
    if (fault_code & (1u << 4))  std::cout << "  - bit4 : Flash参数错误或未保存" << std::endl;
    if (fault_code & (1u << 5))  std::cout << "  - bit5 : 驱动系统故障" << std::endl;
    if (fault_code & (1u << 6))  std::cout << "  - bit6 : 编码器信号异常" << std::endl;
    if (fault_code & (1u << 7))  std::cout << "  - bit7 : 电流采样电路异常" << std::endl;
    if (fault_code & (1u << 11)) std::cout << "  - bit11: 位置传感器异常" << std::endl;
    if (fault_code & (1u << 15)) std::cout << "  - bit15: 高温报警" << std::endl;
}

int main() {
    // =========================
    // 默认参数
    // =========================
    const char* port_name = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG00SO49-if00-port0";
    const int baudrate = 115200;

    const double target_force_n = 60.0;     // 目标力，单位 N
    const int force_direction = 1;          // 0: 挤压为正, 1: 拉伸为正
    const int monitor_count = 15;          // 监测次数
    const int monitor_period_ms = 100;      // 监测周期

    // 寄存器地址
    const uint16_t REG_CLEAR_FAULT      = 0x08;
    const uint16_t REG_FORCE_DIRECTION  = 0x15;
    const uint16_t REG_WORK_MODE        = 0x20;
    const uint16_t REG_FORCE_TARGET     = 0x22;
    const uint16_t REG_ACTUAL_POSITION  = 0x26;
    const uint16_t REG_ACTUAL_CURRENT   = 0x27;
    const uint16_t REG_ACTUAL_SPEED     = 0x28;
    const uint16_t REG_ACTUAL_FORCE     = 0x29;
    const uint16_t REG_FAULT_CODE       = 0x2A;
    const uint16_t REG_TEMPERATURE      = 0x2B;

    const uint16_t MODE_FORCE_CONTROL = 0x04;

    ModbusController controller(port_name, baudrate);

    if (!controller.connect()) {
        std::cerr << "[ERROR] Failed to connect to the Modbus device!" << std::endl;
        return -1;
    }

    // 1. 先读故障码
    {
        uint16_t fault_code = controller.read_register(REG_FAULT_CODE);
        print_fault_info(fault_code);

        // 若有故障，可尝试清故障
        if (fault_code != 0) {
            std::cout << "[INFO] Try clear fault..." << std::endl;
            if (!controller.set_register(REG_CLEAR_FAULT, 0x0001)) {
                std::cerr << "[ERROR] Failed to clear fault!" << std::endl;
                controller.disconnect();
                return -1;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            fault_code = controller.read_register(REG_FAULT_CODE);
            print_fault_info(fault_code);

            if (fault_code != 0) {
                std::cerr << "[ERROR] Fault still exists, stop running." << std::endl;
                controller.disconnect();
                return -1;
            }
        }
    }

    // 2. 设置力控方向
    // 0: 挤压为正
    // 1: 拉伸为正
    if (!controller.set_register(REG_FORCE_DIRECTION, static_cast<uint16_t>(force_direction))) {
        std::cerr << "[ERROR] Failed to set force direction!" << std::endl;
        controller.disconnect();
        return -1;
    }

    // 3. 设置工作模式为力控模式
    if (!controller.set_register(REG_WORK_MODE, MODE_FORCE_CONTROL)) {
        std::cerr << "[ERROR] Failed to set force control mode!" << std::endl;
        controller.disconnect();
        return -1;
    }

    // 4. 写入力控目标值
    uint16_t target_force_ump = convert_force_to_unnormalized_value(target_force_n);

    std::cout << "[INFO] target_force_n      = " << target_force_n << " N" << std::endl;
    std::cout << "[INFO] target_force_ump    = " << target_force_ump << std::endl;
    std::cout << "[INFO] force_direction     = " << force_direction
              << (force_direction == 0 ? " (挤压为正)" : " (拉伸为正)") << std::endl;

    if (!controller.set_register(REG_FORCE_TARGET, target_force_ump)) {
        std::cerr << "[ERROR] Failed to set force target!" << std::endl;
        controller.disconnect();
        return -1;
    }

    std::cout << "[INFO] Force control started." << std::endl;

    // 5. 周期性读取状态
    for (int i = 0; i < monitor_count; ++i) {
        int16_t  pos_raw   = read_signed_register(controller, REG_ACTUAL_POSITION);
        int16_t  cur_raw   = read_signed_register(controller, REG_ACTUAL_CURRENT);
        uint16_t spd_raw   = controller.read_register(REG_ACTUAL_SPEED);
        int16_t  frc_raw   = read_signed_register(controller, REG_ACTUAL_FORCE);
        uint16_t err_raw   = controller.read_register(REG_FAULT_CODE);
        int16_t  temp_raw  = read_signed_register(controller, REG_TEMPERATURE);

        double actual_force_n = convert_unnormalized_value_to_force(static_cast<uint16_t>(std::abs(frc_raw)));

        std::cout << "[MONITOR] "
                  << "pos_raw=" << pos_raw
                  << ", cur_raw=" << cur_raw
                  << ", spd_raw=" << spd_raw
                  << ", frc_raw=" << frc_raw
                  << ", approx_force=" << actual_force_n << " N"
                  << ", fault=0x" << std::hex << std::setw(4) << std::setfill('0') << err_raw
                  << std::dec << std::setfill(' ')
                  << ", temp=" << temp_raw << " C"
                  << std::endl;

        if (err_raw != 0) {
            std::cerr << "[ERROR] Fault detected during force control." << std::endl;
            print_fault_info(err_raw);
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(monitor_period_ms));
    }

    // 6. 退出时将目标力清零
    if (!controller.set_register(REG_FORCE_TARGET, 0x0000)) {
        std::cerr << "[WARN] Failed to reset force target to zero." << std::endl;
    } else {
        std::cout << "[INFO] Force target reset to zero." << std::endl;
    }

    controller.disconnect();
    return 0;
}


// #include <iostream>
// #include <iomanip>
// #include <thread>
// #include <chrono>
// #include <cstdint>
// #include <cmath>
// #include "modbus_controller.h"

// // ============================================================
// // BLA 微型伺服电缸力控安全版
// //
// // 默认逻辑：
// //   1. 连接 Modbus
// //   2. 读取并清除故障
// //   3. 目标力先清零
// //   4. 检查无负载力传感器零点
// //   5. 设置力控方向
// //   6. 设置力控模式
// //   7. 采用斜坡方式逐步加载目标力
// //   8. 实时监测电流、速度、力、温度、故障码
// //   9. 发现过流、卡死、过温、故障立即清零目标力并退出
// //
// // 注意：
// //   - 默认目标力为 8N
// //   - 不再使用 std::clamp()，兼容 C++11/C++14
// // ============================================================


// // =========================
// // 力值与标幺值换算
// // =========================

// // 手册/原程序使用关系：
// //   16384 对应 200N
// static const double FORCE_MAX_N   = 200.0;
// static const double FORCE_MAX_UMP = 16384.0;

// // 力值 N -> 标幺值
// uint16_t force_to_ump(double force_n)
// {
//     if (force_n < 0.0) {
//         force_n = 0.0;
//     }

//     if (force_n > FORCE_MAX_N) {
//         force_n = FORCE_MAX_N;
//     }

//     return static_cast<uint16_t>(
//         std::lround((force_n / FORCE_MAX_N) * FORCE_MAX_UMP)
//     );
// }

// // 标幺值 -> 力值 N
// double ump_to_force(uint16_t force_ump)
// {
//     return (static_cast<double>(force_ump) / FORCE_MAX_UMP) * FORCE_MAX_N;
// }

// // 有符号力传感器原始值 -> 力值 N
// double signed_force_raw_to_n(int16_t raw)
// {
//     return (static_cast<double>(raw) / FORCE_MAX_UMP) * FORCE_MAX_N;
// }

// // 读取寄存器，并按 int16_t 解释
// int16_t read_s16(ModbusController& controller, uint16_t reg_addr)
// {
//     uint16_t raw = controller.read_register(reg_addr);
//     return static_cast<int16_t>(raw);
// }


// // =========================
// // 故障码打印
// // =========================

// void print_fault_info(uint16_t fault_code)
// {
//     if (fault_code == 0) {
//         std::cout << "[INFO] fault_code = 0, no fault." << std::endl;
//         return;
//     }

//     std::cout << "[WARN] fault_code = 0x"
//               << std::hex << std::setw(4) << std::setfill('0') << fault_code
//               << std::dec << std::setfill(' ') << std::endl;

//     if (fault_code & (1u << 0)) {
//         std::cout << "  - bit0 : 堵转" << std::endl;
//     }

//     if (fault_code & (1u << 1)) {
//         std::cout << "  - bit1 : 过温" << std::endl;
//     }

//     if (fault_code & (1u << 2)) {
//         std::cout << "  - bit2 : 过流" << std::endl;
//     }

//     if (fault_code & (1u << 3)) {
//         std::cout << "  - bit3 : 电机异常" << std::endl;
//     }

//     if (fault_code & (1u << 4)) {
//         std::cout << "  - bit4 : Flash参数错误或未保存" << std::endl;
//     }

//     if (fault_code & (1u << 5)) {
//         std::cout << "  - bit5 : 驱动系统故障" << std::endl;
//     }

//     if (fault_code & (1u << 6)) {
//         std::cout << "  - bit6 : 编码器信号异常" << std::endl;
//     }

//     if (fault_code & (1u << 7)) {
//         std::cout << "  - bit7 : 电流采样电路异常" << std::endl;
//     }

//     if (fault_code & (1u << 11)) {
//         std::cout << "  - bit11: 位置传感器异常" << std::endl;
//     }

//     if (fault_code & (1u << 15)) {
//         std::cout << "  - bit15: 高温报警" << std::endl;
//     }
// }


// // =========================
// // 主程序
// // =========================

// int main()
// {
//     // ========================================================
//     // 默认参数
//     // ========================================================

//     const char* port_name =
//         "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG00SO49-if00-port0";

//     const int baudrate = 115200;

//     // 目标力，单位 N
//     // 调试阶段不建议直接 50N。
//     // 当前默认 8N，对应寄存器值约为 655。
//     const double target_force_n = 50.0;

//     // 力控方向：
//     // 0: 挤压为正
//     // 1: 拉伸为正
//     const int force_direction = 0;

//     // 力斜坡参数
//     const double ramp_step_n = 0.5;       // 每次增加 0.5N
//     const int ramp_period_ms = 100;       // 每 100ms 增加一次

//     // 监测参数
//     const int monitor_count = 200;
//     const int monitor_period_ms = 100;

//     // 安全阈值
//     const double force_zero_limit_n = 30.0;    // 无负载零点应在 ±4N 内
//     const double temperature_limit_c = 50.0;  // 工作环境/温度限制

//     // 电流阈值：
//     // 该值与驱动器返回的电流标定有关，当前先采用保守经验值。
//     // 如果误触发，可结合实际 cur_raw 日志适当调大。
//     const int current_limit_raw = 800;

//     // 卡死判断：
//     // 速度接近 0 且电流持续偏大，认为存在卡死趋势。
//     const int speed_stop_threshold_raw = 2;
//     const int jam_detect_limit_count = 5;

//     // ========================================================
//     // 寄存器地址
//     // ========================================================

//     const uint16_t REG_CLEAR_FAULT      = 0x08;
//     const uint16_t REG_FORCE_DIRECTION  = 0x15;
//     const uint16_t REG_WORK_MODE        = 0x20;
//     const uint16_t REG_FORCE_TARGET     = 0x22;
//     const uint16_t REG_ACTUAL_POSITION  = 0x26;
//     const uint16_t REG_ACTUAL_CURRENT   = 0x27;
//     const uint16_t REG_ACTUAL_SPEED     = 0x28;
//     const uint16_t REG_ACTUAL_FORCE     = 0x29;
//     const uint16_t REG_FAULT_CODE       = 0x2A;
//     const uint16_t REG_TEMPERATURE      = 0x2B;

//     const uint16_t MODE_FORCE_CONTROL = 0x04;

//     // ========================================================
//     // 连接设备
//     // ========================================================

//     ModbusController controller(port_name, baudrate);

//     if (!controller.connect()) {
//         std::cerr << "[ERROR] Failed to connect to the Modbus device."
//                   << std::endl;
//         return -1;
//     }

//     std::cout << "============================================================"
//               << std::endl;
//     std::cout << " BLA force control safe version" << std::endl;
//     std::cout << " port              : " << port_name << std::endl;
//     std::cout << " baudrate          : " << baudrate << std::endl;
//     std::cout << " target_force_n    : " << target_force_n << " N" << std::endl;
//     std::cout << " target_force_ump  : " << force_to_ump(target_force_n) << std::endl;
//     std::cout << " force_direction   : " << force_direction
//               << (force_direction == 0 ? " compress-positive" : " stretch-positive")
//               << std::endl;
//     std::cout << " ramp_step_n       : " << ramp_step_n << " N" << std::endl;
//     std::cout << " ramp_period_ms    : " << ramp_period_ms << " ms" << std::endl;
//     std::cout << "============================================================"
//               << std::endl;

//     // 安全停机函数：只清目标力，不乱改模式
//     auto safe_stop = [&controller, REG_FORCE_TARGET]() {
//         bool ok = controller.set_register(REG_FORCE_TARGET, 0x0000);
//         if (ok) {
//             std::cout << "[SAFE_STOP] Force target reset to zero." << std::endl;
//         } else {
//             std::cerr << "[SAFE_STOP] Failed to reset force target." << std::endl;
//         }

//         std::this_thread::sleep_for(std::chrono::milliseconds(200));
//     };

//     // ========================================================
//     // 1. 读取并清除已有故障
//     // ========================================================

//     uint16_t fault_code = controller.read_register(REG_FAULT_CODE);
//     print_fault_info(fault_code);

//     if (fault_code != 0) {
//         std::cout << "[INFO] Try clear fault..." << std::endl;

//         if (!controller.set_register(REG_CLEAR_FAULT, 0x0001)) {
//             std::cerr << "[ERROR] Failed to clear fault." << std::endl;
//             controller.disconnect();
//             return -1;
//         }

//         std::this_thread::sleep_for(std::chrono::milliseconds(300));

//         fault_code = controller.read_register(REG_FAULT_CODE);
//         print_fault_info(fault_code);

//         if (fault_code != 0) {
//             std::cerr << "[ERROR] Fault still exists. Stop running."
//                       << std::endl;
//             controller.disconnect();
//             return -1;
//         }
//     }

//     // ========================================================
//     // 2. 启动前强制目标力清零
//     // ========================================================

//     if (!controller.set_register(REG_FORCE_TARGET, 0x0000)) {
//         std::cerr << "[ERROR] Failed to reset force target before start."
//                   << std::endl;
//         controller.disconnect();
//         return -1;
//     }

//     std::this_thread::sleep_for(std::chrono::milliseconds(200));

//     // ========================================================
//     // 3. 零点检查
//     // ========================================================

//     {
//         int16_t force_raw = read_s16(controller, REG_ACTUAL_FORCE);
//         double force_n = signed_force_raw_to_n(force_raw);

//         std::cout << "[ZERO_CHECK] force_raw = " << force_raw
//                   << ", force_n = " << force_n << " N" << std::endl;

//         if (std::fabs(force_n) > force_zero_limit_n) {
//             std::cerr << "[ERROR] Force sensor zero drift is too large."
//                       << std::endl;
//             std::cerr << "        abs(force_n) = " << std::fabs(force_n)
//                       << " N, limit = " << force_zero_limit_n << " N"
//                       << std::endl;
//             std::cerr << "        Please release external load or recalibrate zero."
//                       << std::endl;

//             controller.disconnect();
//             return -1;
//         }
//     }

//     // ========================================================
//     // 4. 设置力控方向
//     // ========================================================

//     if (!controller.set_register(
//             REG_FORCE_DIRECTION,
//             static_cast<uint16_t>(force_direction))) {

//         std::cerr << "[ERROR] Failed to set force direction." << std::endl;
//         controller.disconnect();
//         return -1;
//     }

//     std::this_thread::sleep_for(std::chrono::milliseconds(100));

//     // ========================================================
//     // 5. 设置工作模式为力控模式
//     // ========================================================

//     if (!controller.set_register(REG_WORK_MODE, MODE_FORCE_CONTROL)) {
//         std::cerr << "[ERROR] Failed to set force control mode." << std::endl;
//         controller.disconnect();
//         return -1;
//     }

//     std::this_thread::sleep_for(std::chrono::milliseconds(100));

//     // ========================================================
//     // 6. 力斜坡加载
//     // ========================================================

//     std::cout << "[INFO] Start force ramp..." << std::endl;

//     double command_force_n = 0.0;

//     while (command_force_n < target_force_n) {
//         command_force_n += ramp_step_n;

//         if (command_force_n > target_force_n) {
//             command_force_n = target_force_n;
//         }

//         uint16_t command_ump = force_to_ump(command_force_n);

//         if (!controller.set_register(REG_FORCE_TARGET, command_ump)) {
//             std::cerr << "[ERROR] Failed to write force target during ramp."
//                       << std::endl;
//             safe_stop();
//             controller.disconnect();
//             return -1;
//         }

//         std::this_thread::sleep_for(std::chrono::milliseconds(ramp_period_ms));

//         int16_t pos_raw  = read_s16(controller, REG_ACTUAL_POSITION);
//         int16_t cur_raw  = read_s16(controller, REG_ACTUAL_CURRENT);
//         int16_t spd_raw  = read_s16(controller, REG_ACTUAL_SPEED);
//         int16_t frc_raw  = read_s16(controller, REG_ACTUAL_FORCE);
//         int16_t temp_raw = read_s16(controller, REG_TEMPERATURE);
//         uint16_t err_raw = controller.read_register(REG_FAULT_CODE);

//         double actual_force_n = signed_force_raw_to_n(frc_raw);

//         std::cout << "[RAMP] "
//                   << "cmd_force=" << command_force_n << " N"
//                   << ", cmd_ump=" << command_ump
//                   << ", pos=" << pos_raw
//                   << ", cur=" << cur_raw
//                   << ", spd=" << spd_raw
//                   << ", force_raw=" << frc_raw
//                   << ", force_n=" << actual_force_n
//                   << ", temp=" << temp_raw
//                   << ", fault=0x"
//                   << std::hex << std::setw(4) << std::setfill('0') << err_raw
//                   << std::dec << std::setfill(' ')
//                   << std::endl;

//         if (err_raw != 0) {
//             std::cerr << "[ERROR] Fault detected during ramp." << std::endl;
//             print_fault_info(err_raw);
//             safe_stop();
//             controller.disconnect();
//             return -1;
//         }

//         if (std::abs(cur_raw) > current_limit_raw) {
//             std::cerr << "[ERROR] Over-current risk during ramp." << std::endl;
//             std::cerr << "        cur_raw = " << cur_raw
//                       << ", limit = " << current_limit_raw << std::endl;
//             safe_stop();
//             controller.disconnect();
//             return -1;
//         }

//         if (temp_raw > temperature_limit_c) {
//             std::cerr << "[ERROR] Over-temperature during ramp." << std::endl;
//             std::cerr << "        temp = " << temp_raw
//                       << ", limit = " << temperature_limit_c << std::endl;
//             safe_stop();
//             controller.disconnect();
//             return -1;
//         }
//     }

//     std::cout << "[INFO] Force ramp finished. Enter monitor stage."
//               << std::endl;

//     // ========================================================
//     // 7. 运行监测
//     // ========================================================

//     int jam_count = 0;

//     for (int i = 0; i < monitor_count; ++i) {
//         int16_t pos_raw  = read_s16(controller, REG_ACTUAL_POSITION);
//         int16_t cur_raw  = read_s16(controller, REG_ACTUAL_CURRENT);
//         int16_t spd_raw  = read_s16(controller, REG_ACTUAL_SPEED);
//         int16_t frc_raw  = read_s16(controller, REG_ACTUAL_FORCE);
//         int16_t temp_raw = read_s16(controller, REG_TEMPERATURE);
//         uint16_t err_raw = controller.read_register(REG_FAULT_CODE);

//         double actual_force_n = signed_force_raw_to_n(frc_raw);

//         std::cout << "[MONITOR] "
//                   << "i=" << i
//                   << ", pos=" << pos_raw
//                   << ", cur=" << cur_raw
//                   << ", spd=" << spd_raw
//                   << ", force_raw=" << frc_raw
//                   << ", force_n=" << actual_force_n
//                   << ", temp=" << temp_raw
//                   << ", fault=0x"
//                   << std::hex << std::setw(4) << std::setfill('0') << err_raw
//                   << std::dec << std::setfill(' ')
//                   << std::endl;

//         // 故障码保护
//         if (err_raw != 0) {
//             std::cerr << "[ERROR] Fault detected during monitor." << std::endl;
//             print_fault_info(err_raw);
//             safe_stop();
//             break;
//         }

//         // 过流保护
//         if (std::abs(cur_raw) > current_limit_raw) {
//             std::cerr << "[ERROR] Over-current risk during monitor."
//                       << std::endl;
//             std::cerr << "        cur_raw = " << cur_raw
//                       << ", limit = " << current_limit_raw << std::endl;
//             safe_stop();
//             break;
//         }

//         // 过温保护
//         if (temp_raw > temperature_limit_c) {
//             std::cerr << "[ERROR] Over-temperature during monitor."
//                       << std::endl;
//             std::cerr << "        temp = " << temp_raw
//                       << ", limit = " << temperature_limit_c << std::endl;
//             safe_stop();
//             break;
//         }

//         // 卡死趋势判断
//         if ((std::abs(spd_raw) <= speed_stop_threshold_raw) &&
//             (std::abs(cur_raw) > current_limit_raw * 0.7)) {

//             jam_count++;
//         } else {
//             jam_count = 0;
//         }

//         if (jam_count >= jam_detect_limit_count) {
//             std::cerr << "[ERROR] Jam risk detected." << std::endl;
//             std::cerr << "        speed approximately zero while current is high."
//                       << std::endl;
//             safe_stop();
//             break;
//         }

//         std::this_thread::sleep_for(
//             std::chrono::milliseconds(monitor_period_ms)
//         );
//     }

//     // ========================================================
//     // 8. 正常退出前清零目标力
//     // ========================================================

//     safe_stop();

//     controller.disconnect();

//     std::cout << "[INFO] Program finished." << std::endl;

//     return 0;
// }