cmake_minimum_required(VERSION 3.10)
project(ElectricCylinderControl)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(PkgConfig REQUIRED)
pkg_check_modules(MODBUS REQUIRED libmodbus)

include_directories(${MODBUS_INCLUDE_DIRS})
link_directories(${MODBUS_LIBRARY_DIRS})

# 位置控制程序
add_executable(position_control
    position_main.cpp
    modbus_controller.cpp
)

target_include_directories(position_control PRIVATE ${MODBUS_INCLUDE_DIRS})
target_link_libraries(position_control ${MODBUS_LIBRARIES})


# 力控程序
add_executable(force_control
    force_main.cpp
    modbus_controller.cpp
)

target_include_directories(force_control PRIVATE ${MODBUS_INCLUDE_DIRS})
target_link_libraries(force_control ${MODBUS_LIBRARIES})


# 当前力读取程序
add_executable(read_force
    read_force.cpp
    modbus_controller.cpp
)

target_include_directories(read_force PRIVATE ${MODBUS_INCLUDE_DIRS})
target_link_libraries(read_force ${MODBUS_LIBRARIES})