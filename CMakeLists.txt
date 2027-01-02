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

# 模块组合、硬件绑定和板间通信均由 QYG 清单（Config/modules/*.yaml）管理；
# 构建类型由 Debug/Release 预设或 CMAKE_BUILD_TYPE 指定。所有配置统一使用 H7_Framework 产物名称。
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

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
   
)
include("${CMAKE_SOURCE_DIR}/User_Config/Linker/h7_linker.cmake")

option(H7_RTOS_MONITOR "Collect RTOS and application performance data for QYG" ON)
add_compile_definitions(H7_RTOS_MONITOR=$<BOOL:${H7_RTOS_MONITOR}>)
if(H7_RTOS_MONITOR)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User_File/System/debug/rtos_monitor.cpp)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

target_sources(FreeRTOS PRIVATE
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/heap_regions_patched.c"
)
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
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Power/bsp_power.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/bsp_bmi088.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/SEGGER_RTT/SEGGER_RTT.c
        ${CMAKE_CURRENT_LIST_DIR}/SEGGER_RTT/SEGGER_RTT_printf.c
        ${CMAKE_CURRENT_LIST_DIR}/SEGGER_RTT/SEGGER_RTT_ASM_ARMv7M.S
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Init/Init.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/CanTxTask.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/StatusTask.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/debug/sys_debug.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/CAN/bsp_can.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/UART/bsp_uart.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/OSPI/bsp_ospi.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Key/bsp_key.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/WS2812/bsp_ws2812.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Pulse/alg_pulse.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CRC/crc8.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CRC/crc16.c
)

# 通过 QYG 模块清单解析源码列表、硬件绑定、任务创建、Control_Task 与板间传输实现。
find_program(H7_PYTHON_EXECUTABLE NAMES python3 python REQUIRED)
set(H7_CONFIG_GEN_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/Tools/ConfigGen/qyg.py")
set(H7_GENERATED_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(H7_MODULE_MANIFEST "" CACHE STRING "Optional override for active QYG module manifest under Config/modules/<name>.yaml")
set(H7_ACTIVE_MANIFEST_FILE "${CMAKE_CURRENT_SOURCE_DIR}/Config/.qyg_active")
if(NOT EXISTS "${H7_ACTIVE_MANIFEST_FILE}")
    file(WRITE "${H7_ACTIVE_MANIFEST_FILE}" "default\n")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${H7_ACTIVE_MANIFEST_FILE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/H7_BSP.ioc"
    "${H7_CONFIG_GEN_SCRIPT}"
    "${CMAKE_CURRENT_SOURCE_DIR}/Tools/ConfigGen/qyg_modules.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/Tools/ConfigGen/qyg_bsp.py"
)
if(H7_MODULE_MANIFEST)
    set(H7_ACTIVE_MANIFEST "${H7_MODULE_MANIFEST}")
else()
    file(READ "${H7_ACTIVE_MANIFEST_FILE}" H7_ACTIVE_MANIFEST_RAW)
    string(STRIP "${H7_ACTIVE_MANIFEST_RAW}" H7_ACTIVE_MANIFEST)
    if(NOT H7_ACTIVE_MANIFEST)
        set(H7_ACTIVE_MANIFEST "default")
    endif()
endif()
set(H7_ACTIVE_MANIFEST "${H7_ACTIVE_MANIFEST}" CACHE INTERNAL "Resolved QYG module manifest name" FORCE)
set(H7_ACTIVE_MANIFEST_PATH "${CMAKE_CURRENT_SOURCE_DIR}/Config/modules/${H7_ACTIVE_MANIFEST}.yaml")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${H7_ACTIVE_MANIFEST_PATH}")

execute_process(
    COMMAND "${H7_PYTHON_EXECUTABLE}" "${H7_CONFIG_GEN_SCRIPT}"
            gen-modules "${H7_GENERATED_INCLUDE_DIR}" --manifest "${H7_ACTIVE_MANIFEST}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    RESULT_VARIABLE H7_GEN_MODULES_RESULT
    OUTPUT_VARIABLE H7_GEN_MODULES_STDOUT
    ERROR_VARIABLE H7_GEN_MODULES_STDERR
)
if(NOT H7_GEN_MODULES_RESULT EQUAL 0)
    message(FATAL_ERROR
        "Failed to resolve QYG module manifest '${H7_ACTIVE_MANIFEST}':\n"
        "${H7_GEN_MODULES_STDERR}${H7_GEN_MODULES_STDOUT}"
    )
endif()
message(STATUS "QYG module manifest: ${H7_ACTIVE_MANIFEST}")
include("${H7_GENERATED_INCLUDE_DIR}/h7_modules.cmake")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${H7_MODULE_SOURCES})

# 按 QYG 清单的 peripherals.usb.stack 切换 USB 协议栈（st_usb / cherryusb / none）。
if(NOT H7_USB_STACK STREQUAL "st_usb")
    get_target_property(H7_APP_SRC ${CMAKE_PROJECT_NAME} SOURCES)
    list(FILTER H7_APP_SRC EXCLUDE REGEX "USB_DEVICE/.*\\.c$")
    set_property(TARGET ${CMAKE_PROJECT_NAME} PROPERTY SOURCES "${H7_APP_SRC}")

    get_target_property(H7_CUBEMX_INCLUDE_DIRS stm32cubemx INTERFACE_INCLUDE_DIRECTORIES)
    list(FILTER H7_CUBEMX_INCLUDE_DIRS EXCLUDE REGEX "STM32_USB_Device_Library|USB_DEVICE")
    set_property(TARGET stm32cubemx PROPERTY INTERFACE_INCLUDE_DIRECTORIES "${H7_CUBEMX_INCLUDE_DIRS}")

    # CubeMX 生成的 main.c 仍包含 usb_device.h，用兼容头隔离，无需修改生成文件。
    set(H7_CUBEMX_USB_COMPAT_DIR "${CMAKE_CURRENT_BINARY_DIR}/cubemx_usb_compat")
    file(CONFIGURE OUTPUT "${H7_CUBEMX_USB_COMPAT_DIR}/usb_device.h"
         CONTENT "/* USB device initialization is managed by bsp_usb and Transport_Task. */\n")
    set_property(SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/main.c"
        APPEND PROPERTY INCLUDE_DIRECTORIES "${H7_CUBEMX_USB_COMPAT_DIR}")

    set_property(TARGET USB_Device_Library PROPERTY SOURCES "")
    if(H7_USB_STACK STREQUAL "cherryusb")
        set(H7_CHERRYUSB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/CherryUSB")
        set(H7_USB_BSP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/User_File/Middleware/BSP/USB")
        target_sources(USB_Device_Library PRIVATE
            "${H7_CHERRYUSB_DIR}/core/usbd_core.c"
            "${H7_CHERRYUSB_DIR}/class/cdc/usbd_cdc_acm.c"
            "${H7_CHERRYUSB_DIR}/port/dwc2/usb_dc_dwc2.c"
            "${H7_USB_BSP_DIR}/bsp_usb_dwc2_glue.c"
        )
        target_include_directories(USB_Device_Library PUBLIC
            "${H7_CHERRYUSB_DIR}/common"
            "${H7_CHERRYUSB_DIR}/core"
            "${H7_CHERRYUSB_DIR}/class/cdc"
            "${H7_CHERRYUSB_DIR}/port/dwc2"
            "${H7_USB_BSP_DIR}"
            "${H7_GENERATED_INCLUDE_DIR}"
        )
    else()
        set(H7_USB_NONE_STUB "${H7_CUBEMX_USB_COMPAT_DIR}/usb_none_stub.c")
        file(CONFIGURE OUTPUT "${H7_USB_NONE_STUB}"
             CONTENT "/* Empty translation unit for USB_Device_Library when H7_USB_STACK=none. */\ntypedef int h7_usb_none_stub_t;\n")
        target_sources(USB_Device_Library PRIVATE "${H7_USB_NONE_STUB}")
    endif()
endif()
message(STATUS "QYG USB stack: ${H7_USB_STACK}")

# YAML 调参后由构建自动生成配置，只有显式 qyg sync 才会更新源配置。
if(NOT H7_ROBOT_PARAMS)
    set(H7_ROBOT_PARAMS "${CMAKE_CURRENT_SOURCE_DIR}/Config/robot_params.yaml")
endif()
set(H7_ROBOT_PARAMS "${H7_ROBOT_PARAMS}" CACHE INTERNAL "Resolved QYG robot params YAML path" FORCE)
file(GLOB H7_CUSTOM_CONFIG_INPUTS CONFIGURE_DEPENDS
    "User_File/Application/Builtin/*/module.yaml"
    "User_File/Application/Builtin/*/*_Config.hpp"
    "User_File/Application/Custom/*/module.yaml"
    "User_File/Application/Custom/*/*_Config.hpp"
)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${H7_CUSTOM_CONFIG_INPUTS})
set(H7_GENERATED_CONFIG_HEADERS
    ${H7_CUSTOM_CONFIG_HEADERS}
    "${H7_GENERATED_INCLUDE_DIR}/keyboard_config_values.hpp"
    "${H7_GENERATED_INCLUDE_DIR}/gimbal_config_values.hpp"
    "${H7_GENERATED_INCLUDE_DIR}/shoot_config_values.hpp"
    "${H7_GENERATED_INCLUDE_DIR}/chassis_config_values.hpp"
    "${H7_GENERATED_INCLUDE_DIR}/client_ui_config_values.hpp"
)
add_custom_command(
    OUTPUT ${H7_GENERATED_CONFIG_HEADERS}
    COMMAND "${H7_PYTHON_EXECUTABLE}" "${H7_CONFIG_GEN_SCRIPT}" gen "${H7_GENERATED_INCLUDE_DIR}" --params "${H7_ROBOT_PARAMS}" --manifest "${H7_ACTIVE_MANIFEST}"
    DEPENDS "${H7_ROBOT_PARAMS}" "${H7_CONFIG_GEN_SCRIPT}" "${H7_ACTIVE_MANIFEST_PATH}"
            ${H7_CUSTOM_CONFIG_INPUTS} Tools/ConfigGen/qyg_modules.py
            User_File/Application/Input/Keyboard/Input_Config.hpp
            User_File/Application/Gimbal/Gimbal_Config.hpp
            User_File/Application/Shoot/Shoot_Config.hpp
            User_File/Application/Chassis/Chassis_Config.hpp
            User_File/Application/ClientUI/ClientUI_Config.hpp
    COMMENT "Generating Application config headers from ${H7_ROBOT_PARAMS}"
    VERBATIM
)
add_custom_target(generate_robot_config DEPENDS ${H7_GENERATED_CONFIG_HEADERS})
add_dependencies(${CMAKE_PROJECT_NAME} generate_robot_config)

option(H7_ENABLE_BOARD_CHECK "Run qyg board check during build" ON)
if(H7_ENABLE_BOARD_CHECK)
    # 每次构建直接执行只读检查（约 0.1s），直接校验 H7_BSP.ioc 与 Config/modules/*.yaml。
    add_custom_target(check_board_config
        COMMAND "${H7_PYTHON_EXECUTABLE}" "${H7_CONFIG_GEN_SCRIPT}" board check --manifest "${H7_ACTIVE_MANIFEST}"
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        COMMENT "Checking CubeMX IOC and board bindings (qyg board check)"
        VERBATIM
    )
    add_dependencies(${CMAKE_PROJECT_NAME} check_board_config)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${H7_GENERATED_INCLUDE_DIR}"
    # Add user defined include paths
        SEGGER_RTT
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
        User_File/Application/BuzzerMusic/
        User_File/Application/Diagnostics/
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
    ${H7_MODULE_COMPILE_DEFINITIONS}
)

# Optional downstream project overlay. The overlay is the supported extension
# point for an independent robot repository. The framework remains the CMake
# project and the overlay contributes only project-owned sources and settings.
set(H7_PROJECT_CMAKE "" CACHE FILEPATH
    "Optional CMake overlay supplied by a downstream robot project")
if(H7_PROJECT_CMAKE)
    get_filename_component(H7_PROJECT_CMAKE_PATH "${H7_PROJECT_CMAKE}" ABSOLUTE
        BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    if(NOT EXISTS "${H7_PROJECT_CMAKE_PATH}")
        message(FATAL_ERROR
            "H7_PROJECT_CMAKE does not exist: ${H7_PROJECT_CMAKE_PATH}")
    endif()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${H7_PROJECT_CMAKE_PATH}")

    get_filename_component(H7_PROJECT_CMAKE_DIR "${H7_PROJECT_CMAKE_PATH}" DIRECTORY)

    function(_h7_project_resolve_paths output)
        set(resolved_paths)
        foreach(path IN LISTS ARGN)
            if(IS_ABSOLUTE "${path}")
                set(resolved "${path}")
            else()
                get_filename_component(resolved "${path}" ABSOLUTE
                    BASE_DIR "${H7_PROJECT_CMAKE_DIR}")
            endif()
            list(APPEND resolved_paths "${resolved}")
        endforeach()
        set(${output} "${resolved_paths}" PARENT_SCOPE)
    endfunction()

    function(h7_project_add_sources)
        _h7_project_resolve_paths(resolved_paths ${ARGN})
        foreach(path IN LISTS resolved_paths)
            if(NOT EXISTS "${path}")
                message(FATAL_ERROR "Project source does not exist: ${path}")
            endif()
        endforeach()
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${resolved_paths})
    endfunction()

    function(h7_project_add_includes)
        _h7_project_resolve_paths(resolved_paths ${ARGN})
        target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${resolved_paths})
    endfunction()

    function(h7_project_add_compile_definitions)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ${ARGN})
    endfunction()

    function(h7_project_add_link_libraries)
        target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE ${ARGN})
    endfunction()

    function(_h7_project_replace_sources pattern)
        set(replacement_sources ${ARGN})
        get_target_property(existing_sources ${CMAKE_PROJECT_NAME} SOURCES)
        list(FILTER existing_sources EXCLUDE REGEX "${pattern}")
        list(APPEND existing_sources ${replacement_sources})
        set_property(TARGET ${CMAKE_PROJECT_NAME} PROPERTY SOURCES "${existing_sources}")
    endfunction()

    function(h7_project_replace_control_task source)
        _h7_project_resolve_paths(resolved_source "${source}")
        list(GET resolved_source 0 resolved_source)
        if(NOT EXISTS "${resolved_source}")
            message(FATAL_ERROR "Project control task does not exist: ${resolved_source}")
        endif()
        _h7_project_replace_sources("control_task_generated\\.cpp$" "${resolved_source}")
    endfunction()

    function(h7_project_replace_transport_source source)
        _h7_project_resolve_paths(resolved_source "${source}")
        list(GET resolved_source 0 resolved_source)
        if(NOT EXISTS "${resolved_source}")
            message(FATAL_ERROR "Project transport source does not exist: ${resolved_source}")
        endif()
        _h7_project_replace_sources(
            "(transport_generated|sentinel_link)\\.cpp$" "${resolved_source}")
    endfunction()

    message(STATUS "H7 project overlay: ${H7_PROJECT_CMAKE_PATH}")
    include("${H7_PROJECT_CMAKE_PATH}")
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    "${CMSIS_DSP_LIBRARY}"
)
