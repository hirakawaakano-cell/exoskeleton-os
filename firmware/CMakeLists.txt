cmake_minimum_required(VERSION 3.20)
project(ExoskeletonOS C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 目标 MCU
set(MCU_FAMILY STM32G4xx)
set(MCU_MODEL  STM32G431CB)

# CMSIS + HAL (需要手动下载 STM32CubeG4 或使用 PlatformIO)
# 如果用 CMake 编译，参考:
#   cmake -DTOOLCHAIN_PREFIX=arm-none-eabi- \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
#         -DNODE_ID=0x03 \
#         -B build && cmake --build build

add_executable(${PROJECT_NAME}
    src/main.cpp
    src/sensors/imu.cpp
    src/sensors/encoder.cpp
    src/sensors/sensor_fusion.cpp
    src/motors/motor_driver.cpp
    src/motors/pid_controller.cpp
    src/motors/foc_control.cpp
    src/control/gait_detector.cpp
    src/control/admittance_control.cpp
    src/control/state_machine.cpp
    src/comm/can_protocol.cpp
    src/comm/uart_protocol.cpp
    src/edge_bridge.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
    src
    src/sensors
    src/motors
    src/control
    src/comm
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    ${MCU_FAMILY}
    NODE_ID=${NODE_ID}
)

target_compile_options(${PROJECT_NAME} PRIVATE
    -mcpu=cortex-m4
    -mthumb
    -mfloat-abi=hard
    -mfpu=fpv4-sp-d16
    -Wall -Wextra -O2
    -ffunction-sections -fdata-sections
)

target_link_options(${PROJECT_NAME} PRIVATE
    -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
    -Wl,--gc-sections -Wl,-Map=${PROJECT_NAME}.map
    -T linker/${MCU_MODEL}.ld
    -nostartfiles -specs=nano.specs -specs=nosys.specs
)
