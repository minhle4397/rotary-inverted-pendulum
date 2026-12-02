cmake_minimum_required(VERSION 3.20)
project(rip_host C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(APP ${CMAKE_CURRENT_SOURCE_DIR}/../firmware/App)

#Warning
set(RIP_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion
    -Wfloat-conversion -Wcast-align -Wmissing-prototypes -Wstrict-prototypes -Werror)

#Bat loi bo nho va hanh vi khong xac dinh khi chay test
add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
add_link_options(-fsanitize=address,undefined)

#firmware core
add_library(rip_core STATIC
    ${APP}/drivers/encoder.c
    ${APP}/services/crc16.c
    ${APP}/drivers/button.c
    ${APP}/control/ctrl_filter.c
    ${APP}/services/ringbuf.c
    ${APP}/services/strfmt.c
    ${APP}/drivers/motor.c
    ${APP}/drivers/current_sense.c
    ${APP}/drivers/lcd1602.c
    ${APP}/services/safety.c
    ${APP}/services/telemetry.c
    ${APP}/services/cmd.c
    ${APP}/control/rip_controller.c
    ${APP}/app/app_params.c
    ${APP}/app/app_fsm.c
    ${APP}/app/app_hmi.c
    ${APP}/app/app_cmd.c
    ${APP}/app/app.c
)
target_include_directories(rip_core PUBLIC
    ${APP}/config ${APP}/bsp ${APP}/drivers ${APP}/control ${APP}/services ${APP}/app)
target_compile_options(rip_core PRIVATE ${RIP_WARNINGS})
target_link_libraries(rip_core PUBLIC m)

#fake BSP for tests (link only into tests that need it)
add_library(bsp_fake STATIC tests/bsp_fake.c)
target_include_directories(bsp_fake PUBLIC tests ${APP}/bsp)
target_compile_options(bsp_fake PRIVATE ${RIP_WARNINGS})

#unit tests
enable_testing()
foreach(t test_encoder test_crc16 test_ringbuf test_button test_ctrl_filter test_strfmt test_safety test_motor_current test_telemetry test_cmd test_controller test_fsm test_params_cmd test_app)
    add_executable(${t} tests/${t}.c)
    target_include_directories(${t} PRIVATE tests)
    target_link_libraries(${t} PRIVATE rip_core)
    add_test(NAME ${t} COMMAND ${t})
endforeach()

#tests that need the fake BSP
target_link_libraries(test_motor_current PRIVATE bsp_fake)
target_link_libraries(test_telemetry PRIVATE bsp_fake)
target_link_libraries(test_cmd PRIVATE bsp_fake)
target_link_libraries(test_params_cmd PRIVATE bsp_fake)
target_link_libraries(test_app PRIVATE bsp_fake)

#controller replay tool (offline, not a test)
add_executable(rip_ctrl_replay sil/ctrl_replay.c)
target_compile_options(rip_ctrl_replay PRIVATE -Wall -Wextra -Werror)
target_link_libraries(rip_ctrl_replay PRIVATE rip_core)
target_sources(rip_ctrl_replay PRIVATE tests/bsp_fake.c)
target_include_directories(rip_ctrl_replay PRIVATE tests)

#software-in-the-loop: unmodified firmware + simulated BSP + nonlinear plant
add_executable(rip_sil sil/sil_main.c sil/bsp_sim.c sil/plant.c)
target_include_directories(rip_sil PRIVATE sil)
target_compile_options(rip_sil PRIVATE -Wall -Wextra -Werror)
target_link_libraries(rip_sil PRIVATE rip_core)
