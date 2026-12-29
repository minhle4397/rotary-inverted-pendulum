# Gazebo (gz-sim 8, Harmonic) plugin that runs the unmodified firmware on the
# Gazebo physics engine. Separate from host/ because CI has no Gazebo.
#
#   cmake -S gazebo -B build/gazebo && cmake --build build/gazebo
#   (gazebo/run.sh does this and sets GZ_SIM_SYSTEM_PLUGIN_PATH)
cmake_minimum_required(VERSION 3.20)
project(rip_gazebo C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)

set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(APP ${ROOT}/firmware/App)

# all hardware-independent firmware (same set as rip_core in host/), never the target BSP
file(GLOB RIP_FW_SOURCES CONFIGURE_DEPENDS
    ${APP}/app/*.c ${APP}/control/*.c ${APP}/drivers/*.c ${APP}/services/*.c)
set_source_files_properties(${RIP_FW_SOURCES} PROPERTIES COMPILE_OPTIONS
    "-Wall;-Wextra;-Wpedantic;-Wshadow;-Wdouble-promotion;-Wfloat-conversion;-Wcast-align;-Wmissing-prototypes;-Wstrict-prototypes;-Werror")

add_library(RipFirmwareSystem SHARED
    src/rip_firmware_system.cc
    ${ROOT}/host/sil/bsp_sim.c
    ${RIP_FW_SOURCES})
target_include_directories(RipFirmwareSystem PRIVATE
    ${APP}/config ${APP}/bsp ${APP}/drivers ${APP}/control ${APP}/services ${APP}/app ${ROOT}/host/sil)
target_link_libraries(RipFirmwareSystem PRIVATE
    gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13 m)
target_compile_options(RipFirmwareSystem PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Werror>)
# keep the firmware's global symbols (app_init, crc16_update, ...) private to the plugin
set_target_properties(RipFirmwareSystem PROPERTIES C_VISIBILITY_PRESET hidden CXX_VISIBILITY_PRESET hidden)
