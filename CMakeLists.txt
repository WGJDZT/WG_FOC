cmake_minimum_required(VERSION 3.16)
project(WG_FOC VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(FOC_USE_FLOAT "Use single-precision float (ON) or IQ fixed-point (OFF)" ON)
option(FOC_BUILD_TESTS "Build PC unit tests and PMSM closed-loop simulation" ON)
option(FOC_BUILD_BSP_TEMPLATE "Compile BSP template for syntax verification" ON)

set(FOC_CTRL_PATH "CASCADE_PID" CACHE STRING
    "Control algorithm path: CASCADE_PID (default), HYBRID_LQR (LQI/LQR + FOC), or ADRC (LADRC + FOC)")
set_property(CACHE FOC_CTRL_PATH PROPERTY STRINGS "CASCADE_PID" "HYBRID_LQR" "ADRC")

if(FOC_CTRL_PATH STREQUAL "CASCADE_PID")
    set(FOC_CTRL_PATH_ID 1)
    set(WG_FOC_CTRL_PATH_SOURCES
        control/pid.c
        control/current_loop.c
        control/path_cascade_pid.c
    )
elseif(FOC_CTRL_PATH STREQUAL "HYBRID_LQR")
    set(FOC_CTRL_PATH_ID 2)
    set(WG_FOC_CTRL_PATH_SOURCES
        control/pid.c
        control/current_loop.c
        control/lqr.c
        control/path_hybrid_lqr.c
    )
elseif(FOC_CTRL_PATH STREQUAL "ADRC")
    set(FOC_CTRL_PATH_ID 3)
    set(WG_FOC_CTRL_PATH_SOURCES
        control/pid.c
        control/current_loop.c
        control/adrc.c
        control/path_adrc.c
    )
else()
    message(FATAL_ERROR "Unsupported FOC_CTRL_PATH='${FOC_CTRL_PATH}'. Choose CASCADE_PID, HYBRID_LQR, or ADRC.")
endif()

message(STATUS "WG_FOC build config: FOC_USE_FLOAT=${FOC_USE_FLOAT}, FOC_CTRL_PATH=${FOC_CTRL_PATH}")

set(WG_FOC_SOURCES
    core/math_util.c
    core/transform.c
    core/svpwm.c
    core/comp.c
    core/traj.c
    core/fsm.c
    core/motor_model.c
    core/single_shunt.c
    core/controller.c
    control/notch.c
    control/harmonic_pr.c
    ${WG_FOC_CTRL_PATH_SOURCES}
    observer/speed_est.c
    observer/encoder.c
    observer/hall.c
    observer/linear_hall.c
    observer/obs_smo.c
    observer/obs_flux.c
    observer/obs_hfi.c
    observer/sensor_redundancy.c
    calibration/calib_offset.c
    calibration/calib_motor.c
    calibration/calib_encoder.c
    calibration/calib_anticog.c
    calibration/calib_inertia.c
    protection/fault.c
    protection/monitor.c
    protection/blackbox.c
    comm/kpcd_regmap.c
    comm/kpcd_protocol.c
    comm/wg_cdnp.c
    comm/scope.c
    comm/can_mit.c
    app/param_store.c
    app/motor_app.c
    app/dual_motor.c
)

add_library(wg_foc_core STATIC ${WG_FOC_SOURCES})

# 仅暴露工程根目录，强制使用 "core/xxx.h"、"control/xxx.h"、"observer/xxx.h" 等分层路径引用
target_include_directories(wg_foc_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_definitions(wg_foc_core PUBLIC
    FOC_USE_FLOAT=$<BOOL:${FOC_USE_FLOAT}>
    FOC_CTRL_PATH=${FOC_CTRL_PATH_ID}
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
    add_library(wg_foc_bsp_cdfoc_v4 STATIC
        bsp/cdfoc_v4/bsp_cdfoc_v4_foc.c
        bsp/cdfoc_v4/bsp_cdfoc_v4_cdbus.c
        bsp/cdfoc_v4/bsp_cdfoc_v4_flash.c
        bsp/cdfoc_v4/cdfoc_v4_app_example.c
    )
    target_include_directories(wg_foc_bsp_cdfoc_v4 PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/bsp/cdfoc_v4
    )
    target_link_libraries(wg_foc_bsp_cdfoc_v4 PUBLIC wg_foc_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(wg_foc_bsp_cdfoc_v4 PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion)
    endif()
    add_library(wg_foc_bsp_wg_dual_r5 STATIC
        bsp/wg_dual_r5/bsp_wg_dual_r5_foc.c
        bsp/wg_dual_r5/bsp_wg_dual_r5_comm.c
        bsp/wg_dual_r5/bsp_wg_dual_r5_can.c
        bsp/wg_dual_r5/bsp_wg_dual_r5_flash.c
        bsp/wg_dual_r5/wg_dual_r5_app.c
        bsp/wg_dual_r5/wg_dual_r5_main_example.c
    )
    target_include_directories(wg_foc_bsp_wg_dual_r5 PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/bsp/wg_dual_r5
    )
    target_link_libraries(wg_foc_bsp_wg_dual_r5 PUBLIC wg_foc_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(wg_foc_bsp_wg_dual_r5 PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion)
    endif()
endif()

if(FOC_BUILD_TESTS)
    enable_testing()

    add_executable(test_transform_svpwm
        tests/test_transform_svpwm.c
    )
    target_link_libraries(test_transform_svpwm PRIVATE wg_foc_core)
    if(TARGET wg_foc_bsp_cdfoc_v4)
        target_link_libraries(test_transform_svpwm PRIVATE wg_foc_bsp_cdfoc_v4)
        target_compile_definitions(test_transform_svpwm PRIVATE WG_FOC_TEST_CDFOC_V4=1)
    endif()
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

    add_executable(test_sensorless_calib
        tests/sim_pmsm.c
        tests/test_sensorless_calib.c
        observer/obs_flux.c
        observer/obs_smo.c
    )
    target_compile_definitions(test_sensorless_calib PRIVATE
        FOC_ENABLE_FLUX_OBS=1
        FOC_ENABLE_SMO=1
    )
    target_link_libraries(test_sensorless_calib PRIVATE wg_foc_core)
    add_test(NAME test_sensorless_calib COMMAND test_sensorless_calib)

    if(TARGET wg_foc_bsp_wg_dual_r5)
        add_executable(test_wg_dual_r5
            tests/sim_pmsm.c
            tests/test_wg_dual_r5.c
        )
        target_link_libraries(test_wg_dual_r5 PRIVATE wg_foc_bsp_wg_dual_r5 wg_foc_core)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_wg_dual_r5 PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion)
        endif()
        add_test(NAME test_wg_dual_r5 COMMAND test_wg_dual_r5)

        if(UNIX AND NOT CMAKE_CROSSCOMPILING)
            add_executable(wg_dual_r5_hil_bridge
                tests/sim_pmsm.c
                tools/wg_dual_r5_hil_bridge.c
            )
            target_link_libraries(wg_dual_r5_hil_bridge PRIVATE wg_foc_bsp_wg_dual_r5 wg_foc_core)
            if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
                target_compile_options(wg_dual_r5_hil_bridge PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion)
            endif()
        endif()
    endif()
endif()
