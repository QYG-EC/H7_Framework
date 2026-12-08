cmake_minimum_required(VERSION 3.22)
project(H7_BSP_Audit_20261130 LANGUAGES C CXX)

get_filename_component(DEFAULT_BSP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(BSP_ROOT "${DEFAULT_BSP_ROOT}" CACHE PATH "Firmware source tree for this audit build")
set(ALGORITHM "${BSP_ROOT}/User_File/Middleware/Algorithm")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror=return-type
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
    $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)

enable_testing()
add_subdirectory(estimators)
add_subdirectory(storage)
add_subdirectory(devices)
add_subdirectory(usb)
