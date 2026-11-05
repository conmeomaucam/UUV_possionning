cmake_minimum_required(VERSION 3.15)

# QUAN TRỌNG: dùng NONE thay vì C.
# CMakeLists.txt này KHÔNG tự biên dịch gì cả — nó chỉ là lớp vỏ gọi ra
# make.bat / gmake.exe (vốn mới thực sự gọi cl2000.exe của TI).
# Nếu để "C" ở đây, ngay khi configure CMake sẽ cố tự tìm một C compiler
# của HOST (MSVC/MinGW/gcc) để kiểm tra — và rất dễ FAIL thẳng nếu máy chỉ
# cài CCS (không có MSVC/MinGW), dù compiler đó chẳng được dùng tới.
# set(CMAKE_SYSTEM_NAME ...) đặt SAU project() cũng vô nghĩa, vì CMake đã
# chọn/validate compiler ngay trong lệnh project() rồi — muốn cross-compile
# thật sự phải dùng toolchain file (-DCMAKE_TOOLCHAIN_FILE=...), không phải
# set() trong CMakeLists.txt chính.
project(TMS320F28379D_ESEKF19_DualCore NONE)

# TI C2000 CGT Paths (chỉ để tham chiếu / hiển thị trong cache, KHÔNG gán
# vào CMAKE_C_COMPILER vì toàn bộ việc gọi cl2000 đã nằm trong Makefile)
set(TI_CGT_DIR "C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS" CACHE PATH "TI C2000 CGT Path")
set(DSLITE_PATH "C:/ti/ccs2101/ccs/ccs_base/DebugServer/bin/DSLite.exe" CACHE FILEPATH "TI DSLite Path")
set(CCXML_PATH "${CMAKE_CURRENT_SOURCE_DIR}/target_config/TMS320F28379D_XDS100v2.ccxml")

# Directories
set(COMMON_DIR "${CMAKE_CURRENT_SOURCE_DIR}/common")
set(CPU1_DIR   "${CMAKE_CURRENT_SOURCE_DIR}/cpu1_master")
set(CPU2_DIR   "${CMAKE_CURRENT_SOURCE_DIR}/cpu2_esekf")
set(CODEGEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../codegen_src")
set(BUILD_BIN   "${CMAKE_CURRENT_SOURCE_DIR}/build/bin")

# Gom danh sách file nguồn chỉ để IDE (CLion / VS Code CMake Tools) hiển thị
# cây thư mục và cho phép "Go to definition" — KHÔNG dùng để biên dịch.
file(GLOB_RECURSE FW_SOURCES_FOR_IDE
    "${CPU1_DIR}/*.c" "${CPU1_DIR}/*.h"
    "${CPU2_DIR}/*.c" "${CPU2_DIR}/*.h"
    "${COMMON_DIR}/*.c" "${COMMON_DIR}/*.h"
)

# "ALL" -> đây là target mặc định khi chạy "cmake --build ." không kèm --target,
# giống hệt gõ "make" trần không tham số.
add_custom_target(build_all ALL
    COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/make.bat" all
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    SOURCES ${FW_SOURCES_FOR_IDE}
    COMMENT "Building CPU1 and CPU2 dual-core firmware via TI cl2000"
)

add_custom_target(build_cpu1
    COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/make.bat" cpu1
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Building CPU1 Master Subsystem"
)

add_custom_target(build_cpu2
    COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/make.bat" cpu2
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Building CPU2 Dedicated ES-EKF Subsystem"
)

add_custom_target(flash
    COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/make.bat" flash
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Flashing CPU1 and CPU2 via JTAG XDS100v2 (DSLite)"
)

add_custom_target(clean_build
    COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/make.bat" clean
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Cleaning build artifacts in build/"
)
