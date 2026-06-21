#include "modbus_controller.h"

ModbusController::ModbusController(const std::string& port, int baud_rate)
    : port(port), baud_rate(baud_rate), ctx(nullptr) {}

ModbusController::~ModbusController() {
    if (ctx != nullptr) {
        modbus_close(ctx);
        modbus_free(ctx);
    }
}

bool ModbusController::connect() {
    // 创建 Modbus RTU 上下文
    ctx = modbus_new_rtu(port.c_str(), baud_rate, 'N', 8, 1);
    if (ctx == nullptr) {
        std::cerr << "Unable to create the libmodbus context." << std::endl;
        return false;
    }

    // 设置从站 ID，默认 ID 是 1
    if (modbus_set_slave(ctx, 1) == -1) {  // 设置从站 ID 为 1
        std::cerr << "Failed to set slave ID: " << modbus_strerror(errno) << std::endl;
        modbus_free(ctx);
        ctx = nullptr;
        return false;
    }

    // 连接到设备
    if (modbus_connect(ctx) == -1) {
        std::cerr << "Unable to connect to the Modbus server: " << modbus_strerror(errno) << std::endl;
        modbus_free(ctx);
        ctx = nullptr;
        return false;
    }

    return true;
}

void ModbusController::disconnect() {
    if (ctx != nullptr) {
        modbus_close(ctx);
        modbus_free(ctx);
        ctx = nullptr;
    }
}

bool ModbusController::set_register(int register_address, uint16_t value) {
    if (ctx == nullptr) {
        std::cerr << "Modbus connection is not established." << std::endl;
        return false;
    }

    int rc = modbus_write_register(ctx, register_address, value);
    if (rc == -1) {
        std::cerr << "Failed to write register: " << modbus_strerror(errno) << std::endl;
        return false;
    }

    return true;
}

uint16_t ModbusController::read_register(int register_address) {
    if (ctx == nullptr) {
        std::cerr << "Modbus connection is not established." << std::endl;
        return 0;
    }

    uint16_t value;
    int rc = modbus_read_registers(ctx, register_address, 1, &value);
    if (rc == -1) {
        std::cerr << "Failed to read register: " << modbus_strerror(errno) << std::endl;
        return 0;
    }

    return value;
}