# Attach the hardware-independent application (firmware/App) to the CubeMX
# executable. Usage in firmware/CMakeLists.txt, after add_executable():
#
#   include(${CMAKE_CURRENT_SOURCE_DIR}/App/app.cmake)
#   rip_app_attach(${CMAKE_PROJECT_NAME})
#
# The strict warnings apply to the App sources only, not to HAL/CubeMX code.

set(RIP_APP_DIR ${CMAKE_CURRENT_LIST_DIR})

function(rip_app_attach target)
    file(GLOB_RECURSE RIP_APP_SOURCES CONFIGURE_DEPENDS ${RIP_APP_DIR}/*.c)

    target_sources(${target} PRIVATE ${RIP_APP_SOURCES})
    target_include_directories(${target} PRIVATE
        ${RIP_APP_DIR}/app
        ${RIP_APP_DIR}/bsp
        ${RIP_APP_DIR}/config
        ${RIP_APP_DIR}/control
        ${RIP_APP_DIR}/drivers
        ${RIP_APP_DIR}/services
    )
    set_source_files_properties(${RIP_APP_SOURCES} PROPERTIES COMPILE_OPTIONS
        "-Wall;-Wextra;-Wpedantic;-Wshadow;-Wdouble-promotion;-Wfloat-conversion;-Wcast-align;-Wmissing-prototypes;-Wstrict-prototypes;-Werror"
    )
endfunction()
