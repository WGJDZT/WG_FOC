cmake_minimum_required(VERSION 3.16)
project(WG_FOC VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(FOC_USE_FLOAT "Use single-precision float (ON) or IQ fixed-point (OFF)" ON)
option(FOC_BUILD_TESTS "Build PC unit tests and PMSM closed-loop simulation" ON)
option(FOC_BUILD_BSP_TEMPLATE "Compile BSP template for syntax verification" ON)

set(WG_FOC_SOURCES
    core/foc_math.c
    core/foc_transform.c
    core/foc_svpwm.c
    core/foc_pid.c
    core/foc_comp.c
    core/foc_current_loop.c
    core/foc_speed_pos_loop.c
    core/foc_fsm.c
    core/foc_controller.c
    observer/foc_encoder.c
    observer/foc_hall.c
    observer/foc_linear_hall.c
    observer/foc_obs_smo.c
    observer/foc_obs_flux.c
    observer/foc_obs_hfi.c
    calibration/foc_calib_offset.c
    calibration/foc_calib_motor.c
    calibration/foc_calib_encoder.c
    calibration/foc_calib_anticog.c
    protection/foc_fault.c
    protection/foc_monitor.c
    comm/kpcd_regmap.c
    comm/foc_protocol.c
    comm/foc_scope.c
    app/foc_param_store.c
    app/foc_app.c
)

add_library(wg_foc_core STATIC ${WG_FOC_SOURCES})

target_include_directories(wg_foc_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/observer
    ${CMAKE_CURRENT_SOURCE_DIR}/calibration
    ${CMAKE_CURRENT_SOURCE_DIR}/protection
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/comm
    ${CMAKE_CURRENT_SOURCE_DIR}/app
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

    add_executable(test_foc_closedloop
        tests/sim_pmsm.c
        tests/test_foc_closedloop.c
    )
    target_include_directories(test_foc_closedloop PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_link_libraries(test_foc_closedloop PRIVATE wg_foc_core)
    add_test(NAME test_foc_closedloop COMMAND test_foc_closedloop)

    add_executable(test_kpcd_protocol
        tests/test_kpcd_protocol.c
    )
    target_link_libraries(test_kpcd_protocol PRIVATE wg_foc_core)
    add_test(NAME test_kpcd_protocol COMMAND test_kpcd_protocol)
endif()
