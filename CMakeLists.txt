cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# CMake 在配置期固定板型，并选择 Application/Device/Task 源码；硬件接线由
# BoardConfig 管理，跨板 CAN 映射由 TransportConfig 管理。所有板型统一使用 H7_Framework 产物名称。
set(H7_BOARD "SingleBoard" CACHE STRING "Firmware board role")
set_property(CACHE H7_BOARD PROPERTY STRINGS SingleBoard GimbalBoard ChassisBoard)
if(NOT H7_BOARD STREQUAL "SingleBoard" AND
   NOT H7_BOARD STREQUAL "GimbalBoard" AND
   NOT H7_BOARD STREQUAL "ChassisBoard")
    message(FATAL_ERROR "Unknown H7_BOARD: ${H7_BOARD}")
endif()
set(CMAKE_PROJECT_NAME H7_Framework)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

set(CMAKE_C_FLAGS_DEBUG "-Og -g3")
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3")

set(H7_FREERTOS_DTCM_HEAP_SIZE "49152" CACHE STRING
    "FreeRTOS heap bytes retained in DTCMRAM; the remainder is placed in RAM_D1")
if(NOT H7_FREERTOS_DTCM_HEAP_SIZE MATCHES "^[0-9]+$")
    message(FATAL_ERROR "H7_FREERTOS_DTCM_HEAP_SIZE must be an unsigned integer")
endif()
if(H7_FREERTOS_DTCM_HEAP_SIZE LESS 1024 OR
   H7_FREERTOS_DTCM_HEAP_SIZE GREATER_EQUAL 65536)
    message(FATAL_ERROR
        "H7_FREERTOS_DTCM_HEAP_SIZE must be in [1024, 65535]")
endif()
math(EXPR H7_FREERTOS_DTCM_HEAP_REMAINDER
    "${H7_FREERTOS_DTCM_HEAP_SIZE} % 8")
if(NOT H7_FREERTOS_DTCM_HEAP_REMAINDER EQUAL 0)
    message(FATAL_ERROR
        "H7_FREERTOS_DTCM_HEAP_SIZE must be 8-byte aligned")
endif()
message(STATUS
    "FreeRTOS heap: ${H7_FREERTOS_DTCM_HEAP_SIZE} bytes in DTCMRAM, remainder in RAM_D1")

# Enable CMake support for ASM and C languages
enable_language(C ASM)

include_directories(
    ${CMAKE_SOURCE_DIR}/SystemView/SEGGER
    ${CMAKE_SOURCE_DIR}/SystemView/FreeRTOS
    ${CMAKE_SOURCE_DIR}/SystemView/Config
    ${CMAKE_SOURCE_DIR}/SystemView/FreeRTOS/Config

)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
   
)
include("${CMAKE_SOURCE_DIR}/User_Config/Linker/h7_linker.cmake")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

get_target_property(RTOS_SRC FreeRTOS SOURCES)

list(FILTER RTOS_SRC EXCLUDE REGEX "port\\.c$")

list(APPEND RTOS_SRC
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/port_patched.c"
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/heap_regions_patched.c"
)

set_target_properties(FreeRTOS PROPERTIES SOURCES "${RTOS_SRC}")
target_compile_definitions(FreeRTOS PRIVATE
    configHEAP_5_REGIONS=SYS_FreeRTOS_Heap_Regions
    H7_FREERTOS_DTCM_HEAP_SIZE=${H7_FREERTOS_DTCM_HEAP_SIZE}U
)

# CMSIS-DSP prebuilt library
set(CMSIS_DSP_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM7lfsp_math.a"
)

if(NOT EXISTS "${CMSIS_DSP_LIBRARY}")
    message(FATAL_ERROR
        "CMSIS-DSP library is missing: ${CMSIS_DSP_LIBRARY}"
    )
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/ADRC/alg_adrc.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Basic/alg_basic.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/DOB/alg_dob.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/ESO/alg_eso.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/AlphaBeta/alg_filter_alpha_beta.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/EKF/alg_filter_ekf.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/FSM/alg_fsm.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Fuzzy/alg_fuzzy.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/OneEuro/alg_filter_one_euro.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Polynomial/alg_filter_polynomial.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Matrix/alg_matrix.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/PID/alg_pid.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Complex/alg_complex.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Quaternion/alg_quaternion.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Queue/alg_queue.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/RLS/alg_rls.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Slope/alg_slope.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Trajectory/alg_trajectory.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/SMC/alg_smc.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/ADC/bsp_adc.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/SPI/bsp_spi.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/callback/callback.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Timestamp/sys_timestamp.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/IMU/sys_imu.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Daemon/daemon.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/MessageCenter/message_center.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_Config/Board/board_tasks_common.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Transport/transport_protocol.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Power/bsp_power.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/bsp_bmi088.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_SYSVIEW.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT_printf.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/FreeRTOS/SEGGER_SYSVIEW_FreeRTOS.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/FreeRTOS/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT_ASM_ARMv7M.S
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Init/Init.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/CanTxTask.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/StatusTask.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/debug/sys_debug.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/CAN/bsp_can.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/UART/bsp_uart.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/USB/bsp_usb.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/OSPI/bsp_ospi.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Buzzer/bsp_buzzer.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Key/bsp_key.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/WS2812/bsp_ws2812.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/EricTool/dvc_erictool.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/SuperCap/super_cap.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/DJImotor/dji_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/LKmotor/lk_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/VESCmotor/vesc_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/RobStride/robstride_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Pulse/alg_pulse.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CRC/crc8.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CRC/crc16.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Application/PowerControl/power_control.cpp
)

option(H7_APP_GIMBAL "Build the Gimbal application" OFF)
option(H7_APP_CHASSIS "Build the Chassis application" OFF)
option(H7_APP_SHOOT "Build the Shoot application" OFF)
option(H7_APP_CLIENT_UI "Build the referee HUD example" OFF)
option(H7_REMOTE_WFLY "Use the WFLY channel mapping for UART5 S.BUS input" OFF)
option(H7_INPUT_KEYBOARD "Enable CH5 selection of VTM keyboard/mouse on GimbalBoard" OFF)
if(H7_INPUT_KEYBOARD AND NOT H7_BOARD STREQUAL "GimbalBoard")
    message(FATAL_ERROR "H7_INPUT_KEYBOARD requires GimbalBoard (USART1 VTM)")
endif()
option(H7_CAN1_EXTENDED "Enable extended Classic CAN frames on CAN1" OFF)
option(H7_CAN2_EXTENDED "Enable extended Classic CAN frames on CAN2" OFF)
option(H7_CAN3_EXTENDED "Enable extended Classic CAN frames on CAN3" OFF)
if(H7_BOARD STREQUAL "GimbalBoard")
    set(H7_APP_CLIENT_UI OFF) # 云台板只接图传，裁判 HUD 由底盘板绘制。
    set(H7_APP_GIMBAL ON)
    set(H7_APP_CHASSIS OFF)
    set(H7_APP_SHOOT ON)
elseif(H7_BOARD STREQUAL "ChassisBoard")
    set(H7_APP_GIMBAL OFF)
    set(H7_APP_CHASSIS ON)
    set(H7_APP_SHOOT OFF)
endif()

set(H7_GIMBAL_TASK_DEVICE_SOURCES
    User_File/Task/TransportTask.cpp
    User_File/Task/TIM_1ms_Task.cpp
    User_File/Task/BMI088_Task.cpp
    User_File/Task/StorageTask.cpp
    User_File/Device/Peripheral/Motor/DMmotor/dmmotor.cpp
    User_File/Device/Peripheral/Remote/remote_control.c
    User_File/Device/Peripheral/Remote/sbus.cpp
    User_File/Device/Peripheral/Remote/wfly.cpp)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User_File/Device/Peripheral/Referee/referee_daemon.cpp
    User_File/Device/Peripheral/Referee/crc_ref.c
    User_File/Device/Peripheral/Referee/referee_26.c
    User_File/Device/Peripheral/Referee/referee_UI_26.c
    User_File/Device/Peripheral/Referee/referee_ui_sender.c
    User_File/Device/Peripheral/Referee/vtm_26.c)

if(NOT H7_BOARD STREQUAL "ChassisBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/RobotCmd/RobotCmd.cpp
        User_File/Application/Input/Remote/remote_input.cpp
        User_File/Application/Input/Vision/vision_input.cpp
        User_File/Application/Input/Core/input_state.cpp
        User_File/Application/Input/Core/source_arbitration.cpp)
endif()
if(H7_INPUT_KEYBOARD)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User_File/Application/Input/Keyboard/keyboard_input.cpp)
endif()

if(H7_BOARD STREQUAL "SingleBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_Config/Board/single_board_config.cpp
        User_Config/Board/board_tasks_single.c
        User_File/Task/InsTask.cpp
        ${H7_GIMBAL_TASK_DEVICE_SOURCES}
        User_File/Task/Control_Task.cpp)
elseif(H7_BOARD STREQUAL "GimbalBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_Config/Board/gimbal_board_config.cpp
        User_Config/Board/board_tasks_gimbal.c
        ${H7_GIMBAL_TASK_DEVICE_SOURCES}
        User_File/System/Transport/transport_gimbal.cpp
        User_File/Task/Control_Task_Gimbal.cpp)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_Config/Board/chassis_board_config.cpp
        User_Config/Board/board_tasks_chassis.c
        User_File/System/Transport/transport_chassis.cpp
        User_File/Task/Control_Task_Chassis.cpp)
endif()

if(H7_APP_CLIENT_UI)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        H7_CLIENT_UI_LOCAL_INPUT=$<NOT:$<STREQUAL:${H7_BOARD},ChassisBoard>>)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/ClientUI/ClientUI.cpp
        User_File/Application/ClientUI/ClientUI_Capture.cpp)
endif()

if(H7_APP_GIMBAL)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Gimbal/Gimbal.cpp)
endif()
if(H7_APP_CHASSIS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Chassis/Chassis.cpp)
endif()
if(H7_APP_SHOOT)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Shoot/Shoot.cpp)
endif()

# 构建期由 Lua 单一数据源生成静态 C++ 配置头文件，无运行时解析开销。
find_program(H7_LUA_EXECUTABLE NAMES lua luajit REQUIRED)
set(H7_ROBOT_PARAMS_LUA "${CMAKE_CURRENT_SOURCE_DIR}/Config/robot_params.lua")
set(H7_CONFIG_GEN_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/Tools/ConfigGen/generate_config.lua")
set(H7_GENERATED_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(H7_GENERATED_CONFIG_HEADERS
    "${H7_GENERATED_INCLUDE_DIR}/Input_Config.h"
    "${H7_GENERATED_INCLUDE_DIR}/Gimbal_Config.h"
    "${H7_GENERATED_INCLUDE_DIR}/Shoot_Config.h"
    "${H7_GENERATED_INCLUDE_DIR}/Chassis_Config.h"
    "${H7_GENERATED_INCLUDE_DIR}/ClientUI_Config.h"
)
file(MAKE_DIRECTORY "${H7_GENERATED_INCLUDE_DIR}")
set(H7_NEED_CONFIG_GEN OFF)
foreach(H7_CFG_HDR IN LISTS H7_GENERATED_CONFIG_HEADERS)
    if(NOT EXISTS "${H7_CFG_HDR}")
        set(H7_NEED_CONFIG_GEN ON)
    endif()
endforeach()
if(H7_NEED_CONFIG_GEN)
    execute_process(
        COMMAND "${H7_LUA_EXECUTABLE}" "${H7_CONFIG_GEN_SCRIPT}"
                "${H7_ROBOT_PARAMS_LUA}" "${H7_GENERATED_INCLUDE_DIR}"
        RESULT_VARIABLE H7_CONFIG_GEN_RESULT
    )
    if(NOT H7_CONFIG_GEN_RESULT EQUAL 0)
        message(FATAL_ERROR "Failed to generate robot config headers from ${H7_ROBOT_PARAMS_LUA}")
    endif()
endif()
add_custom_command(
    OUTPUT ${H7_GENERATED_CONFIG_HEADERS}
    COMMAND "${H7_LUA_EXECUTABLE}" "${H7_CONFIG_GEN_SCRIPT}"
            "${H7_ROBOT_PARAMS_LUA}" "${H7_GENERATED_INCLUDE_DIR}"
    DEPENDS "${H7_ROBOT_PARAMS_LUA}" "${H7_CONFIG_GEN_SCRIPT}"
    COMMENT "Generating Application config headers from Config/robot_params.lua"
    VERBATIM
)
add_custom_target(generate_robot_config DEPENDS ${H7_GENERATED_CONFIG_HEADERS})
add_dependencies(${CMAKE_PROJECT_NAME} generate_robot_config)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${H7_GENERATED_INCLUDE_DIR}"
    # Add user defined include paths
        User_File/Middleware/Algorithm/ADRC
        User_File/Middleware/Algorithm/Basic
        User_File/Middleware/Algorithm/CBF
        User_File/Middleware/Algorithm/Complex
        User_File/Middleware/Algorithm/DOB
        User_File/Middleware/Algorithm/ESO
        User_File/Middleware/Algorithm/Filter/AlphaBeta
        User_File/Middleware/Algorithm/Filter/EKF
        User_File/Middleware/Algorithm/Filter/Frequency
        User_File/Middleware/Algorithm/Filter/IIR
        User_File/Middleware/Algorithm/Filter/Kalman
        User_File/Middleware/Algorithm/Filter/OneEuro
        User_File/Middleware/Algorithm/Filter/Polynomial
        User_File/Middleware/Algorithm/Filter/VQF
        User_File/Middleware/Algorithm/FSM
        User_File/Middleware/Algorithm/Fuzzy
        User_File/Middleware/Algorithm/LQR
        User_File/Middleware/Algorithm/Matrix
        User_File/Middleware/Algorithm/MPC
        User_File/Middleware/Algorithm/PID
        User_File/Middleware/Algorithm/QP
        User_File/Middleware/Algorithm/Quaternion
        User_File/Middleware/Algorithm/Queue
        User_File/Middleware/Algorithm/RLS
        User_File/Middleware/Algorithm/Slope
        User_File/Middleware/Algorithm/Trajectory
        User_File/Middleware/Algorithm/SMC
        User_File/Middleware/BSP/ADC
        User_File/Middleware/BSP/SPI
        User_File/System/callback
        User_File/System/Critical
        User_File/System/Timestamp
        User_File/System/IMU
        User_File/System/Daemon
        User_File/System/MessageCenter
        User_File/System/Transport
        User_Config/Board
        User_File/Device/Onboard/Power
        User_File/Device/Onboard/BMI088
        User_File/Device/Onboard/BMI088/Accel
        User_File/Device/Onboard/BMI088/Gyro
        Middlewares/ST/ARM/DSP/Inc
        User_File/System/Init
        User_File/Task
        User_File/System/debug
        User_File/Middleware/BSP/CAN
        User_File/Middleware/BSP/UART
        User_File/Middleware/BSP/USB
        User_File/Middleware/BSP/OSPI
        User_File/Device/Onboard/W25Q64JV
        User_File/Device/Onboard/Buzzer
        User_File/Device/Onboard/Key
        User_File/Device/Onboard/WS2812
        User_File/Device/Peripheral/EricTool
        User_File/Device/Peripheral/SuperCap
        User_File/Device/Peripheral/Motor/DMmotor
        User_File/Device/Peripheral/Motor/DJImotor
        User_File/Device/Peripheral/Motor/LKmotor
        User_File/Device/Peripheral/Motor/VESCmotor
        User_File/Device/Peripheral/Motor/RobStride
        User_File/Middleware/Algorithm/Pulse/
        User_File/Middleware/Algorithm/CRC/
        User_File/Device/Peripheral/Remote/
        User_File/Device/Peripheral/Referee/
        User_File/Application/
        User_File/Application/RobotCmd/
        User_File/Application/Gimbal/
        User_File/Application/Chassis/
        User_File/Application/Shoot/
        User_File/Application/Input/Core/
        User_File/Application/Input/Remote/
        User_File/Application/Input/Keyboard/
        User_File/Application/Input/Vision/
        User_File/Application/PowerControl/
        User_File/Application/ClientUI/
        User_File/Application/Balance/
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    BALANCE=1
    GIMBAL=$<BOOL:${H7_APP_GIMBAL}>
    CHASSIS=$<BOOL:${H7_APP_CHASSIS}>
    SHOOT=$<BOOL:${H7_APP_SHOOT}>
    H7_CLIENT_UI=$<BOOL:${H7_APP_CLIENT_UI}>
    H7_INPUT_KEYBOARD=$<BOOL:${H7_INPUT_KEYBOARD}>
    H7_REMOTE_WFLY=$<BOOL:${H7_REMOTE_WFLY}>
    H7_CAN1_EXTENDED=$<BOOL:${H7_CAN1_EXTENDED}>
    H7_CAN2_EXTENDED=$<BOOL:${H7_CAN2_EXTENDED}>
    H7_CAN3_EXTENDED=$<BOOL:${H7_CAN3_EXTENDED}>
    H7_HAS_DM_MOTOR=$<NOT:$<STREQUAL:${H7_BOARD},ChassisBoard>>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    "${CMSIS_DSP_LIBRARY}"
)
