#ifndef MODBUS_CONTROLLER_H
#define MODBUS_CONTROLLER_H

#include <modbus.h>
#include <string>
#include <iostream>

class ModbusController {
public:
    ModbusController(const std::string& port, int baud_rate);
    ~ModbusController();

    bool connect();
    void disconnect();
    bool set_register(int register_address, uint16_t value);
    uint16_t read_register(int register_address);

private:
    modbus_t* ctx;  // Modbus 连接上下文
    std::string port;
    int baud_rate;
};

#endif // MODBUS_CONTROLLER_H