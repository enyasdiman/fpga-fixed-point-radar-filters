cmake_minimum_required(VERSION 3.16)
project(fpga_fixed_point_radar_emulator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(fixed_point_emulator cpp/fixed_point_emulator.cpp)
if(MSVC)
    target_compile_options(fixed_point_emulator PRIVATE /O2 /W4)
else()
    target_compile_options(fixed_point_emulator PRIVATE -O3 -Wall -Wextra)
endif()
