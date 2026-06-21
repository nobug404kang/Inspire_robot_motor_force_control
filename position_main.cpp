#include <iostream>
#include "modbus_controller.h"

// 转换目标位置（单位：mm）为标幺值
uint16_t convert_to_unnormalized_value(double target_position_mm, double max_travel_mm = 30.0, double max_ump = 16384.0) {
    return static_cast<uint16_t>((target_position_mm / max_travel_mm) * max_ump);
}

// 转换速度（单位：mm/s）为标幺速度
uint16_t convert_to_speed_unnormalized_value(double target_speed_mm_per_s, double max_speed_mm_per_s = 30.0, double max_ump = 16384.0) {
    return static_cast<uint16_t>((target_speed_mm_per_s / max_speed_mm_per_s) * max_ump);
}

int main() {
    ModbusController controller("/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG00SO49-if00-port0", 115200);

    if (!controller.connect()) {
        std::cerr << "Failed to connect to the Modbus device!" << std::endl;
        return -1;
    }

    // 设置工作模式为位置控制模式
    if (!controller.set_register(0x20, 0x00)) {  // 寄存器地址 0x20，值为 0x00
        std::cerr << "Failed to set work mode!" << std::endl;
        controller.disconnect();
        return -1;
    }

    // 设置目标位置：0.3mm 到 2.5mm 范围内的目标
    double target_position_mm = 0.8;  // 目标位置 2.5mm
    uint16_t target_position_unnormalized = convert_to_unnormalized_value(target_position_mm);

    std::cout << "Setting target position to " << target_position_mm << "mm, corresponding unnormalized value: " << target_position_unnormalized << std::endl;

    // 设置目标位置寄存器（0x24）
    if (!controller.set_register(0x24, target_position_unnormalized)) {
        std::cerr << "Failed to set target position!" << std::endl;
        controller.disconnect();
        return -1;
    }

    // 设置目标速度：例如 10mm/s
    double target_speed_mm_per_s = 10.0;  // 目标速度 10mm/s
    uint16_t target_speed_unnormalized = convert_to_speed_unnormalized_value(target_speed_mm_per_s);

    std::cout << "Setting target speed to " << target_speed_mm_per_s << "mm/s, corresponding unnormalized speed value: " << target_speed_unnormalized << std::endl;

    // 设置目标速度寄存器（0x23）
    if (!controller.set_register(0x23, target_speed_unnormalized)) {
        std::cerr << "Failed to set target speed!" << std::endl;
        controller.disconnect();
        return -1;
    }

    // 读取当前位置
    uint16_t position = controller.read_register(0x26);  // 读取实际位置寄存器 0x26
    std::cout << "Current position: " << position << std::endl;

    controller.disconnect();
    return 0;
}
