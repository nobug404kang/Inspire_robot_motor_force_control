#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <cstdint>
#include <cmath>
#include "modbus_controller.h"

// ============================================================
// 读取 BLA 电缸当前力值
//
// 功能：
//   1. 连接 Modbus
//   2. 读取当前力寄存器 0x29
//   3. 按 int16_t 解释原始值
//   4. 换算为 N
//   5. 循环打印当前力
//
// 注意：
//   本程序只读，不写任何寄存器。
// ============================================================


// =========================
// 默认参数
// =========================

const char* PORT_NAME =
    "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG00SO49-if00-port0";

const int BAUDRATE = 115200;

// 读取周期
const int READ_PERIOD_MS = 200;

// 读取次数
// -1 表示无限循环
const int READ_COUNT = -1;


// =========================
// 力值换算
// =========================

// 你当前程序采用的换算关系：
// 16384 -> 200N
const double FORCE_MAX_N   = 200.0;
const double FORCE_MAX_UMP = 16384.0;

double signed_force_raw_to_n(int16_t raw)
{
    return static_cast<double>(raw) / FORCE_MAX_UMP * FORCE_MAX_N;
}

int16_t read_s16(ModbusController& controller, uint16_t reg_addr)
{
    uint16_t raw = controller.read_register(reg_addr);
    return static_cast<int16_t>(raw);
}


// =========================
// 故障码打印
// =========================

void print_fault_info(uint16_t fault_code)
{
    if (fault_code == 0) {
        std::cout << "fault=0x0000";
        return;
    }

    std::cout << "fault=0x"
              << std::hex << std::setw(4) << std::setfill('0') << fault_code
              << std::dec << std::setfill(' ');

    if (fault_code & (1u << 0))  std::cout << " [堵转]";
    if (fault_code & (1u << 1))  std::cout << " [过温]";
    if (fault_code & (1u << 2))  std::cout << " [过流]";
    if (fault_code & (1u << 3))  std::cout << " [电机异常]";
    if (fault_code & (1u << 4))  std::cout << " [Flash参数错误或未保存]";
    if (fault_code & (1u << 5))  std::cout << " [驱动系统故障]";
    if (fault_code & (1u << 6))  std::cout << " [编码器信号异常]";
    if (fault_code & (1u << 7))  std::cout << " [电流采样电路异常]";
    if (fault_code & (1u << 11)) std::cout << " [位置传感器异常]";
    if (fault_code & (1u << 15)) std::cout << " [高温报警]";
}


// =========================
// 主函数
// =========================

int main()
{
    // 寄存器地址
    const uint16_t REG_ACTUAL_POSITION = 0x26;
    const uint16_t REG_ACTUAL_CURRENT  = 0x27;
    const uint16_t REG_ACTUAL_SPEED    = 0x28;
    const uint16_t REG_ACTUAL_FORCE    = 0x29;
    const uint16_t REG_FAULT_CODE      = 0x2A;
    const uint16_t REG_TEMPERATURE     = 0x2B;

    ModbusController controller(PORT_NAME, BAUDRATE);

    if (!controller.connect()) {
        std::cerr << "[ERROR] Failed to connect to Modbus device." << std::endl;
        std::cerr << "        port = " << PORT_NAME << std::endl;
        return -1;
    }

    std::cout << "============================================================" << std::endl;
    std::cout << " BLA read current force" << std::endl;
    std::cout << " port          : " << PORT_NAME << std::endl;
    std::cout << " baudrate      : " << BAUDRATE << std::endl;
    std::cout << " force register: 0x29" << std::endl;
    std::cout << " scale         : 16384 -> 200N" << std::endl;
    std::cout << " period        : " << READ_PERIOD_MS << " ms" << std::endl;
    std::cout << " read_count    : "
              << (READ_COUNT < 0 ? std::string("infinite") : std::to_string(READ_COUNT))
              << std::endl;
    std::cout << "============================================================" << std::endl;

    int i = 0;

    while (READ_COUNT < 0 || i < READ_COUNT) {
        int16_t pos_raw  = read_s16(controller, REG_ACTUAL_POSITION);
        int16_t cur_raw  = read_s16(controller, REG_ACTUAL_CURRENT);
        int16_t spd_raw  = read_s16(controller, REG_ACTUAL_SPEED);
        int16_t frc_raw  = read_s16(controller, REG_ACTUAL_FORCE);
        int16_t temp_raw = read_s16(controller, REG_TEMPERATURE);
        uint16_t fault   = controller.read_register(REG_FAULT_CODE);

        double force_n = signed_force_raw_to_n(frc_raw);

        std::cout << "[READ] "
                  << "i=" << i
                  << ", force_raw=" << frc_raw
                  << ", force_n=" << std::fixed << std::setprecision(4) << force_n << " N"
                  << ", pos=" << pos_raw
                  << ", cur=" << cur_raw
                  << ", spd=" << spd_raw
                  << ", temp=" << temp_raw
                  << ", ";

        print_fault_info(fault);

        std::cout << std::endl;

        ++i;

        std::this_thread::sleep_for(
            std::chrono::milliseconds(READ_PERIOD_MS)
        );
    }

    controller.disconnect();

    return 0;
}