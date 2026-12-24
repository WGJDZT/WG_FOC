cmake_minimum_required(VERSION 3.16)
project(WG_FOC VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(FOC_USE_FLOAT "Use single-precision float (ON) or IQ fixed-point (OFF)" ON)
option(FOC_BUILD_TESTS "Build PC unit tests and PMSM closed-loop simulation" ON)
option(FOC_BUILD_BSP_TEMPLATE "Compile BSP template for syntax verification" ON)

set(WG_FOC_SOURCES
    core/math_util.c
    core/transform.c
    core/svpwm.c
    core/pid.c
    core/comp.c
    core/current_loop.c
    core/speed_pos_loop.c
    core/fsm.c
    core/controller.c
    observer/speed_est.c
    observer/encoder.c
    observer/hall.c
    observer/linear_hall.c
    observer/obs_smo.c
    observer/obs_flux.c
    observer/obs_hfi.c
    calibration/calib_offset.c
    calibration/calib_motor.c
    calibration/calib_encoder.c
    calibration/calib_anticog.c
    protection/fault.c
    protection/monitor.c
    comm/kpcd_regmap.c
    comm/kpcd_protocol.c
    comm/scope.c
    app/param_store.c
    app/motor_app.c
)

add_library(wg_foc_core STATIC ${WG_FOC_SOURCES})

# 仅暴露工程根目录，强制使用 "core/xxx.h"、"observer/xxx.h" 等分层路径引用，避免与标准库同名冲突
target_include_directories(wg_foc_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_definitions(wg_foc_core PUBLIC
    FOC_USE_FLOAT=$<BOOL:${FOC_USE_FLOAT}>
)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(wg_foc_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(wg_foc_core PUBLIC m)
endif()

if(FOC_BUILD_BSP_TEMPLATE)
    add_library(wg_foc_bsp_template STATIC
        bsp/template/bsp_pwm.c
        bsp/template/bsp_adc.c
        bsp/template/bsp_encoder.c
        bsp/template/bsp_time.c
    )
    target_include_directories(wg_foc_bsp_template PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/bsp/template
    )
    target_link_libraries(wg_foc_bsp_template PUBLIC wg_foc_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(wg_foc_bsp_template PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

if(FOC_BUILD_TESTS)
    enable_testing()

    add_executable(test_transform_svpwm
        tests/test_transform_svpwm.c
    )
    target_link_libraries(test_transform_svpwm PRIVATE wg_foc_core)
    add_test(NAME test_transform_svpwm COMMAND test_transform_svpwm)

    add_executable(test_closedloop
        tests/sim_pmsm.c
        tests/test_closedloop.c
    )
    target_link_libraries(test_closedloop PRIVATE wg_foc_core)
    add_test(NAME test_closedloop COMMAND test_closedloop)

    add_executable(test_kpcd_protocol
        tests/test_kpcd_protocol.c
    )
    target_link_libraries(test_kpcd_protocol PRIVATE wg_foc_core)
    add_test(NAME test_kpcd_protocol COMMAND test_kpcd_protocol)
endif()
