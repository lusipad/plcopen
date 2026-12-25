add_library(plcopen_core INTERFACE)
add_library(plcopen::core ALIAS plcopen_core)
if(NOT TARGET plcopen::plcopen)
    add_library(plcopen::plcopen ALIAS plcopen_core)
endif()

target_include_directories(
    plcopen_core
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/plcopen>)
target_compile_features(plcopen_core INTERFACE cxx_std_17)
target_compile_options(
    plcopen_core
    INTERFACE
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:MSVC>>:/fp:strict>"
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:GNU>>:-fno-fast-math>"
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:GNU>>:-ffp-contract=off>"
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:GNU>>:-frounding-math>"
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:Clang,AppleClang>>:-ffp-model=strict>")
set_target_properties(plcopen_core PROPERTIES EXPORT_NAME plcopen)

function(plcopen_core_rt_compile_options target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /GR- /EHs-c-)
        target_compile_definitions(${target} PRIVATE _HAS_EXCEPTIONS=0)
    else()
        target_compile_options(${target} PRIVATE -fno-exceptions -fno-rtti)
    endif()
endfunction()

set(PLCOPEN_DEFAULT_BUILD_CORE_TESTS ${PLCOPEN_BUILD_TESTS})
option(PLCOPEN_BUILD_CORE_TESTS "Build plcopen rewrite core tests" ${PLCOPEN_DEFAULT_BUILD_CORE_TESTS})
unset(PLCOPEN_DEFAULT_BUILD_CORE_TESTS)

if(BUILD_TESTING AND PLCOPEN_BUILD_CORE_TESTS)
    add_executable(plcopen_core_rt_tests test/core_rt_tests.cpp)
    target_link_libraries(plcopen_core_rt_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_rt_tests)
    add_test(NAME plcopen_core_rt_tests COMMAND plcopen_core_rt_tests)

    add_executable(plcopen_core_ipc_transport_tests test/ipc_transport_tests.cpp)
    target_link_libraries(plcopen_core_ipc_transport_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_ipc_transport_tests)
    add_test(NAME plcopen_core_ipc_transport_tests
             COMMAND plcopen_core_ipc_transport_tests)

    add_executable(plcopen_core_otg_fuzz test/otg_fuzz.cpp)
    target_link_libraries(plcopen_core_otg_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_otg_fuzz)
    add_test(NAME plcopen_core_otg_fuzz_smoke COMMAND plcopen_core_otg_fuzz --iterations 2000)

    add_executable(plcopen_core_otg_oracle test/otg_oracle.cpp)
    target_link_libraries(plcopen_core_otg_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_otg_oracle)
    add_test(NAME plcopen_core_otg_oracle COMMAND plcopen_core_otg_oracle)

    add_executable(plcopen_core_otg_optimality_oracle test/otg_optimality_oracle.cpp)
    target_link_libraries(plcopen_core_otg_optimality_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_otg_optimality_oracle)
    add_test(NAME plcopen_core_otg_optimality_oracle
             COMMAND plcopen_core_otg_optimality_oracle --iterations 500)

    add_executable(plcopen_core_otg_time_optimal_tests test/otg_time_optimal_tests.cpp)
    target_link_libraries(plcopen_core_otg_time_optimal_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_otg_time_optimal_tests)
    add_test(NAME plcopen_core_otg_time_optimal_tests
             COMMAND plcopen_core_otg_time_optimal_tests --iterations 5000)

    add_executable(plcopen_core_r2_tests test/r2_motion_tests.cpp)
    target_link_libraries(plcopen_core_r2_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r2_tests)
    add_test(NAME plcopen_core_r2_tests COMMAND plcopen_core_r2_tests)

    add_executable(plcopen_core_r3_tests test/r3_semantics_tests.cpp)
    target_link_libraries(plcopen_core_r3_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_tests)
    add_test(NAME plcopen_core_r3_tests COMMAND plcopen_core_r3_tests)

    add_executable(plcopen_core_r3_sync_tests test/r3_sync_tests.cpp)
    target_link_libraries(plcopen_core_r3_sync_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_sync_tests)
    add_test(NAME plcopen_core_r3_sync_tests COMMAND plcopen_core_r3_sync_tests)

    add_executable(plcopen_core_r3_motion_family_tests test/r3_motion_family_tests.cpp)
    target_link_libraries(plcopen_core_r3_motion_family_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_motion_family_tests)
    add_test(NAME plcopen_core_r3_motion_family_tests COMMAND plcopen_core_r3_motion_family_tests)

    add_executable(plcopen_core_r3_parameter_tests test/r3_parameter_tests.cpp)
    target_link_libraries(plcopen_core_r3_parameter_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_parameter_tests)
    add_test(NAME plcopen_core_r3_parameter_tests COMMAND plcopen_core_r3_parameter_tests)

    add_executable(plcopen_core_r3_profile_tests test/r3_profile_tests.cpp)
    target_link_libraries(plcopen_core_r3_profile_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_profile_tests)
    add_test(NAME plcopen_core_r3_profile_tests COMMAND plcopen_core_r3_profile_tests)

    add_executable(plcopen_core_r3_probe_tests test/r3_probe_tests.cpp)
    target_link_libraries(plcopen_core_r3_probe_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_probe_tests)
    add_test(NAME plcopen_core_r3_probe_tests COMMAND plcopen_core_r3_probe_tests)

    add_executable(plcopen_core_part1_c4_tests test/part1_c4_tests.cpp)
    target_link_libraries(plcopen_core_part1_c4_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part1_c4_tests)
    add_test(NAME plcopen_core_part1_c4_tests COMMAND plcopen_core_part1_c4_tests)

    add_executable(plcopen_core_r3_group_fb_tests test/r3_group_fb_tests.cpp)
    target_link_libraries(plcopen_core_r3_group_fb_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_group_fb_tests)
    add_test(NAME plcopen_core_r3_group_fb_tests COMMAND plcopen_core_r3_group_fb_tests)

    add_executable(plcopen_core_state_transition_matrix_tests
                   test/state_transition_matrix_tests.cpp)
    target_link_libraries(plcopen_core_state_transition_matrix_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_state_transition_matrix_tests)
    add_test(NAME plcopen_core_state_transition_matrix_tests
             COMMAND plcopen_core_state_transition_matrix_tests)

    add_executable(plcopen_core_r3_io_tests test/r3_io_tests.cpp)
    target_link_libraries(plcopen_core_r3_io_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_r3_io_tests)
    add_test(NAME plcopen_core_r3_io_tests COMMAND plcopen_core_r3_io_tests)

    add_executable(plcopen_core_geom_derivative_tests test/geom_derivative_tests.cpp)
    target_link_libraries(plcopen_core_geom_derivative_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_geom_derivative_tests)
    add_test(NAME plcopen_core_geom_derivative_tests COMMAND plcopen_core_geom_derivative_tests)

    add_executable(plcopen_core_geom_third_derivative_tests test/geom_third_derivative_tests.cpp)
    target_link_libraries(plcopen_core_geom_third_derivative_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_geom_third_derivative_tests)
    add_test(NAME plcopen_core_geom_third_derivative_tests COMMAND plcopen_core_geom_third_derivative_tests)

    add_executable(plcopen_core_topp_oracle test/topp_oracle.cpp)
    target_link_libraries(plcopen_core_topp_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_topp_oracle)
    add_test(NAME plcopen_core_topp_oracle COMMAND plcopen_core_topp_oracle)

    add_executable(plcopen_core_topp_jerk_oracle test/topp_jerk_oracle.cpp)
    target_link_libraries(plcopen_core_topp_jerk_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_topp_jerk_oracle)
    add_test(NAME plcopen_core_topp_jerk_oracle COMMAND plcopen_core_topp_jerk_oracle)

    add_executable(plcopen_core_topp_shadow_oracle test/topp_shadow_oracle.cpp)
    target_link_libraries(plcopen_core_topp_shadow_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_topp_shadow_oracle)
    add_test(NAME plcopen_core_topp_shadow_oracle COMMAND plcopen_core_topp_shadow_oracle)

    add_executable(plcopen_core_topp_executor_tests test/topp_executor_tests.cpp)
    target_link_libraries(plcopen_core_topp_executor_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_topp_executor_tests)
    add_test(NAME plcopen_core_topp_executor_tests COMMAND plcopen_core_topp_executor_tests)

    add_executable(plcopen_core_a3_circular_tests test/a3_circular_tests.cpp)
    target_link_libraries(plcopen_core_a3_circular_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_a3_circular_tests)
    add_test(NAME plcopen_core_a3_circular_tests COMMAND plcopen_core_a3_circular_tests)

    add_executable(plcopen_core_a4_blending_tests test/a4_blending_tests.cpp)
    target_link_libraries(plcopen_core_a4_blending_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_a4_blending_tests)
    add_test(NAME plcopen_core_a4_blending_tests COMMAND plcopen_core_a4_blending_tests)

    add_executable(plcopen_core_a5_lookahead_tests test/a5_lookahead_tests.cpp)
    target_link_libraries(plcopen_core_a5_lookahead_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_a5_lookahead_tests)
    add_test(NAME plcopen_core_a5_lookahead_tests COMMAND plcopen_core_a5_lookahead_tests)

    add_executable(plcopen_core_y7_group_takeover_tests test/y7_group_takeover_tests.cpp)
    target_link_libraries(plcopen_core_y7_group_takeover_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_y7_group_takeover_tests)
    add_test(NAME plcopen_core_y7_group_takeover_tests COMMAND plcopen_core_y7_group_takeover_tests)

    add_executable(plcopen_core_y5_cartesian_symmetry_tests test/y5_cartesian_symmetry_tests.cpp)
    target_link_libraries(plcopen_core_y5_cartesian_symmetry_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_y5_cartesian_symmetry_tests)
    add_test(NAME plcopen_core_y5_cartesian_symmetry_tests
             COMMAND plcopen_core_y5_cartesian_symmetry_tests)

    add_executable(plcopen_core_control_physics_tests test/control_physics_tests.cpp)
    target_link_libraries(plcopen_core_control_physics_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_control_physics_tests)
    add_test(NAME plcopen_core_control_physics_tests
             COMMAND plcopen_core_control_physics_tests)

    add_executable(plcopen_core_st_l0_compiler_tests test/st_l0_compiler_tests.cpp)
    target_link_libraries(plcopen_core_st_l0_compiler_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l0_compiler_tests)
    add_test(NAME plcopen_core_st_l0_compiler_tests COMMAND plcopen_core_st_l0_compiler_tests)

    add_executable(plcopen_core_st_l0_runtime_tests test/st_l0_runtime_tests.cpp)
    target_link_libraries(plcopen_core_st_l0_runtime_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l0_runtime_tests)
    add_test(NAME plcopen_core_st_l0_runtime_tests COMMAND plcopen_core_st_l0_runtime_tests)

    add_executable(plcopen_core_st_l0_golden_tests test/st_l0_golden_tests.cpp)
    target_link_libraries(plcopen_core_st_l0_golden_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l0_golden_tests)
    add_test(NAME plcopen_core_st_l0_golden_tests COMMAND plcopen_core_st_l0_golden_tests)

    add_executable(plcopen_core_st_l0_quality_tests test/st_l0_quality_tests.cpp)
    target_link_libraries(plcopen_core_st_l0_quality_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l0_quality_tests)
    if(CMAKE_CROSSCOMPILING)
        target_compile_definitions(plcopen_core_st_l0_quality_tests
                                   PRIVATE PLCOPEN_CROSS_COMPILED_TEST=1)
    endif()
    add_test(NAME plcopen_core_st_l0_quality_tests COMMAND plcopen_core_st_l0_quality_tests)

    add_executable(plcopen_core_st_language_tests test/st_language_tests.cpp)
    target_link_libraries(plcopen_core_st_language_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_language_tests)
    add_test(NAME plcopen_core_st_language_tests
             COMMAND plcopen_core_st_language_tests)

    add_executable(plcopen_core_st_l1a_types_tests test/st_l1a_types_tests.cpp)
    target_link_libraries(plcopen_core_st_l1a_types_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l1a_types_tests)
    add_test(NAME plcopen_core_st_l1a_types_tests COMMAND plcopen_core_st_l1a_types_tests)

    add_executable(plcopen_core_st_l1a_conversion_tests test/st_l1a_conversion_tests.cpp)
    target_link_libraries(plcopen_core_st_l1a_conversion_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l1a_conversion_tests)
    add_test(NAME plcopen_core_st_l1a_conversion_tests COMMAND plcopen_core_st_l1a_conversion_tests)

    add_executable(plcopen_core_st_numeric_semantics_tests
                   test/st_numeric_semantics_tests.cpp)
    target_link_libraries(plcopen_core_st_numeric_semantics_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_numeric_semantics_tests)
    add_test(NAME plcopen_core_st_numeric_semantics_tests
             COMMAND plcopen_core_st_numeric_semantics_tests)

    add_executable(plcopen_core_st_type_desc_tests test/st_type_desc_tests.cpp)
    target_link_libraries(plcopen_core_st_type_desc_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_type_desc_tests)
    add_test(NAME plcopen_core_st_type_desc_tests COMMAND plcopen_core_st_type_desc_tests)

    add_executable(plcopen_core_st_l1b1_tests test/st_l1b1_tests.cpp)
    target_link_libraries(plcopen_core_st_l1b1_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l1b1_tests)
    add_test(NAME plcopen_core_st_l1b1_tests COMMAND plcopen_core_st_l1b1_tests)

    add_executable(plcopen_core_st_l1b2_tests test/st_l1b2_tests.cpp)
    target_link_libraries(plcopen_core_st_l1b2_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l1b2_tests)
    add_test(NAME plcopen_core_st_l1b2_tests COMMAND plcopen_core_st_l1b2_tests)

    add_executable(plcopen_core_st_l1b3_tests test/st_l1b3_tests.cpp)
    target_link_libraries(plcopen_core_st_l1b3_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l1b3_tests)
    add_test(NAME plcopen_core_st_l1b3_tests COMMAND plcopen_core_st_l1b3_tests)

    add_executable(plcopen_core_st_l2b_tests test/st_l2b_tests.cpp)
    target_link_libraries(plcopen_core_st_l2b_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l2b_tests)
    add_test(NAME plcopen_core_st_l2b_tests COMMAND plcopen_core_st_l2b_tests)

    add_executable(plcopen_core_st_wcet_tests test/st_wcet_tests.cpp)
    target_link_libraries(plcopen_core_st_wcet_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_wcet_tests)
    add_test(NAME plcopen_core_st_wcet_tests COMMAND plcopen_core_st_wcet_tests)

    add_executable(plcopen_core_st_l2c_tests test/st_l2c_tests.cpp)
    target_link_libraries(plcopen_core_st_l2c_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l2c_tests)
    add_test(NAME plcopen_core_st_l2c_tests COMMAND plcopen_core_st_l2c_tests)

    add_executable(plcopen_core_st_l3_tests test/st_l3_tests.cpp)
    target_link_libraries(plcopen_core_st_l3_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l3_tests)
    add_test(NAME plcopen_core_st_l3_tests COMMAND plcopen_core_st_l3_tests)

    add_executable(plcopen_core_st_l4_tests test/st_l4_tests.cpp)
    target_link_libraries(plcopen_core_st_l4_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l4_tests)
    add_test(NAME plcopen_core_st_l4_tests COMMAND plcopen_core_st_l4_tests)

    add_executable(plcopen_core_st_l5_tests test/st_l5_tests.cpp)
    target_link_libraries(plcopen_core_st_l5_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l5_tests)
    add_test(NAME plcopen_core_st_l5_tests COMMAND plcopen_core_st_l5_tests)

    add_executable(plcopen_core_st_l5_frontend_tests
                   test/st_l5_frontend_tests.cpp)
    target_link_libraries(plcopen_core_st_l5_frontend_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l5_frontend_tests)
    add_test(NAME plcopen_core_st_l5_frontend_tests
             COMMAND plcopen_core_st_l5_frontend_tests)

    add_executable(plcopen_core_st_l6_tests test/st_l6_tests.cpp)
    target_link_libraries(plcopen_core_st_l6_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l6_tests)
    add_test(NAME plcopen_core_st_l6_tests COMMAND plcopen_core_st_l6_tests)

    add_executable(plcopen_core_st_l7_tests test/st_l7_tests.cpp)
    target_link_libraries(plcopen_core_st_l7_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l7_tests)
    add_test(NAME plcopen_core_st_l7_tests COMMAND plcopen_core_st_l7_tests)

    add_executable(plcopen_core_st_l2a_tests test/st_l2a_tests.cpp)
    target_link_libraries(plcopen_core_st_l2a_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_l2a_tests)
    add_test(NAME plcopen_core_st_l2a_tests COMMAND plcopen_core_st_l2a_tests)
    add_test(NAME plcopen_core_st_l1a_matrix_check
             COMMAND ${CMAKE_COMMAND}
                     -DEXE=$<TARGET_FILE:plcopen_core_st_l1a_conversion_tests>
                     "-DEMULATOR=${CMAKE_CROSSCOMPILING_EMULATOR}"
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/verify_st_l1a_conversions.cmake)
    add_test(NAME plcopen_core_st_conformance_check
             COMMAND ${CMAKE_COMMAND}
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/verify_st_conformance.cmake)
    add_test(NAME plcopen_core_st_feature_set_check
             COMMAND ${CMAKE_COMMAND}
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/verify_st_feature_set.cmake)
    add_test(NAME plcopen_core_st_binding_fb_catalog_check
             COMMAND ${CMAKE_COMMAND}
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/verify_st_binding_fb_catalog.cmake)
    if(Python3_Interpreter_FOUND)
        add_test(NAME plcopen_self_declaration_tests
                 COMMAND ${Python3_EXECUTABLE} -m unittest
                         tools.test_plcopen_self_declaration -v)
        set_tests_properties(plcopen_self_declaration_tests PROPERTIES
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    endif()

    add_executable(plcopen_core_st_fuzz test/st_fuzz.cpp)
    target_link_libraries(plcopen_core_st_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_st_fuzz)
    add_test(NAME plcopen_core_st_fuzz_smoke COMMAND plcopen_core_st_fuzz --iterations 3000)
    add_test(NAME plcopen_core_st_l2b_fuzz_smoke
             COMMAND plcopen_core_st_fuzz --iterations 3000 --l2b)
    add_test(NAME plcopen_core_st_l5_fuzz_smoke
             COMMAND plcopen_core_st_fuzz --iterations 3000 --l5)
    add_test(NAME plcopen_core_st_l6_fuzz_smoke
             COMMAND plcopen_core_st_fuzz --iterations 3000 --l6)
    add_test(NAME plcopen_core_st_l7_fuzz_smoke
             COMMAND plcopen_core_st_fuzz --iterations 3000 --l7)

    add_executable(plcopen_core_stream_tests test/stream_filter_tests.cpp)
    target_link_libraries(plcopen_core_stream_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_stream_tests)
    add_test(NAME plcopen_core_stream_tests COMMAND plcopen_core_stream_tests)

    add_executable(plcopen_core_joint_stream_group_tests
                   test/joint_stream_group_tests.cpp)
    target_link_libraries(plcopen_core_joint_stream_group_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_joint_stream_group_tests)
    add_test(NAME plcopen_core_joint_stream_group_tests
             COMMAND plcopen_core_joint_stream_group_tests)

    add_executable(plcopen_core_wrist6r_tests test/wrist6r_tests.cpp)
    target_link_libraries(plcopen_core_wrist6r_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_wrist6r_tests)
    add_test(NAME plcopen_core_wrist6r_tests COMMAND plcopen_core_wrist6r_tests)

    add_executable(plcopen_core_serial_chain_tests test/serial_chain_tests.cpp)
    target_link_libraries(plcopen_core_serial_chain_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_serial_chain_tests)
    add_test(NAME plcopen_core_serial_chain_tests COMMAND plcopen_core_serial_chain_tests)

    add_executable(plcopen_core_dynamics_tests test/dynamics_tests.cpp)
    target_link_libraries(plcopen_core_dynamics_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_dynamics_tests)
    add_test(NAME plcopen_core_dynamics_tests COMMAND plcopen_core_dynamics_tests)

    add_executable(plcopen_core_dynamics_oracle test/dynamics_oracle.cpp)
    target_link_libraries(plcopen_core_dynamics_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_dynamics_oracle)
    add_test(NAME plcopen_core_dynamics_oracle COMMAND plcopen_core_dynamics_oracle)

    add_executable(plcopen_core_pose_tests test/pose_tests.cpp)
    target_link_libraries(plcopen_core_pose_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_pose_tests)
    add_test(NAME plcopen_core_pose_tests COMMAND plcopen_core_pose_tests)

    add_executable(plcopen_core_readback_tests test/readback_tests.cpp)
    target_link_libraries(plcopen_core_readback_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_readback_tests)
    add_test(NAME plcopen_core_readback_tests COMMAND plcopen_core_readback_tests)

    add_executable(plcopen_core_cartesian_tests test/cartesian_tests.cpp)
    target_link_libraries(plcopen_core_cartesian_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cartesian_tests)
    add_test(NAME plcopen_core_cartesian_tests COMMAND plcopen_core_cartesian_tests)

    add_executable(plcopen_core_adapters_tests test/adapters_tests.cpp)
    target_link_libraries(plcopen_core_adapters_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_adapters_tests)
    add_test(NAME plcopen_core_adapters_tests COMMAND plcopen_core_adapters_tests)

    add_executable(plcopen_core_cia402_pdo_tests test/cia402_pdo_tests.cpp)
    target_link_libraries(plcopen_core_cia402_pdo_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_pdo_tests)
    add_test(NAME plcopen_core_cia402_pdo_tests COMMAND plcopen_core_cia402_pdo_tests)

    add_executable(plcopen_core_cia402_feedback_tests test/cia402_feedback_tests.cpp)
    target_link_libraries(plcopen_core_cia402_feedback_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_feedback_tests)
    add_test(NAME plcopen_core_cia402_feedback_tests COMMAND plcopen_core_cia402_feedback_tests)

    add_executable(plcopen_core_cia402_coordinator_tests test/cia402_coordinator_tests.cpp)
    target_link_libraries(plcopen_core_cia402_coordinator_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_coordinator_tests)
    add_test(NAME plcopen_core_cia402_coordinator_tests
             COMMAND plcopen_core_cia402_coordinator_tests)

    add_executable(plcopen_core_cia402_pdo_replay_tests test/cia402_pdo_replay_tests.cpp)
    target_link_libraries(plcopen_core_cia402_pdo_replay_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_pdo_replay_tests)
    add_test(NAME plcopen_core_cia402_pdo_replay_tests
             COMMAND plcopen_core_cia402_pdo_replay_tests)

    add_executable(plcopen_core_cia402_static_mapping_tests test/cia402_static_mapping_tests.cpp)
    target_link_libraries(plcopen_core_cia402_static_mapping_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_static_mapping_tests)
    add_test(NAME plcopen_core_cia402_static_mapping_tests
             COMMAND plcopen_core_cia402_static_mapping_tests)

    add_executable(plcopen_core_cia402_dc_sync_tests test/cia402_dc_sync_tests.cpp)
    target_link_libraries(plcopen_core_cia402_dc_sync_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_dc_sync_tests)
    add_test(NAME plcopen_core_cia402_dc_sync_tests
             COMMAND plcopen_core_cia402_dc_sync_tests)

    add_executable(plcopen_core_cia402_fieldbus_bridge_tests test/cia402_fieldbus_bridge_tests.cpp)
    target_link_libraries(plcopen_core_cia402_fieldbus_bridge_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_fieldbus_bridge_tests)
    add_test(NAME plcopen_core_cia402_fieldbus_bridge_tests
             COMMAND plcopen_core_cia402_fieldbus_bridge_tests)

    add_executable(plcopen_core_cia402_cross_platform_replay_tests
                   test/cia402_cross_platform_replay_tests.cpp)
    target_link_libraries(plcopen_core_cia402_cross_platform_replay_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_cross_platform_replay_tests)
    add_test(NAME plcopen_core_cia402_cross_platform_replay_tests
             COMMAND plcopen_core_cia402_cross_platform_replay_tests)

    add_executable(plcopen_core_feedback_guard_tests test/feedback_guard_tests.cpp)
    target_link_libraries(plcopen_core_feedback_guard_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_feedback_guard_tests)
    add_test(NAME plcopen_core_feedback_guard_tests COMMAND plcopen_core_feedback_guard_tests)

    add_executable(plcopen_core_feetech_tests test/feetech_tests.cpp)
    target_link_libraries(plcopen_core_feetech_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_feetech_tests)
    add_test(NAME plcopen_core_feetech_tests COMMAND plcopen_core_feetech_tests)

    add_executable(plcopen_core_feetech_fuzz test/feetech_fuzz.cpp)
    target_link_libraries(plcopen_core_feetech_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_feetech_fuzz)
    add_test(NAME plcopen_core_feetech_fuzz_smoke
             COMMAND plcopen_core_feetech_fuzz --iterations 2000)

    add_executable(plcopen_core_cam_tests test/cam_tests.cpp)
    target_link_libraries(plcopen_core_cam_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cam_tests)
    add_test(NAME plcopen_core_cam_tests COMMAND plcopen_core_cam_tests)

    add_executable(plcopen_core_commercial_precision_tests
                   test/commercial_precision_tests.cpp)
    target_link_libraries(plcopen_core_commercial_precision_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_commercial_precision_tests)
    add_test(NAME plcopen_core_commercial_precision_tests
             COMMAND plcopen_core_commercial_precision_tests)

    add_executable(plcopen_core_kinematics_tests test/kinematics_tests.cpp)
    target_link_libraries(plcopen_core_kinematics_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_kinematics_tests)
    add_test(NAME plcopen_core_kinematics_tests COMMAND plcopen_core_kinematics_tests)

    add_executable(plcopen_core_coordinate_tests test/coordinate_tests.cpp)
    target_link_libraries(plcopen_core_coordinate_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_coordinate_tests)
    add_test(NAME plcopen_core_coordinate_tests COMMAND plcopen_core_coordinate_tests)

    add_executable(plcopen_core_stream_session_tests test/stream_session_tests.cpp)
    target_link_libraries(plcopen_core_stream_session_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_stream_session_tests)
    add_test(NAME plcopen_core_stream_session_tests COMMAND plcopen_core_stream_session_tests)

    add_executable(plcopen_core_stream_fastpath_oracle test/stream_fastpath_oracle.cpp)
    target_link_libraries(plcopen_core_stream_fastpath_oracle PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_stream_fastpath_oracle)
    add_test(NAME plcopen_core_stream_fastpath_oracle COMMAND plcopen_core_stream_fastpath_oracle)

    add_executable(plcopen_core_a2_alloc_guard test/a2_alloc_guard_tests.cpp)
    target_link_libraries(plcopen_core_a2_alloc_guard PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_a2_alloc_guard)
    add_test(NAME plcopen_core_a2_alloc_guard COMMAND plcopen_core_a2_alloc_guard)

    add_executable(plcopen_core_part4_management_tests test/part4_management_tests.cpp)
    target_link_libraries(plcopen_core_part4_management_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_management_tests)
    add_test(NAME plcopen_core_part4_management_tests COMMAND plcopen_core_part4_management_tests)

    add_executable(plcopen_core_part4_pathtable_tests test/part4_pathtable_tests.cpp)
    target_link_libraries(plcopen_core_part4_pathtable_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_pathtable_tests)
    add_test(NAME plcopen_core_part4_pathtable_tests COMMAND plcopen_core_part4_pathtable_tests)

    add_executable(plcopen_core_part4_p4b1_tests test/part4_p4b1_tests.cpp)
    target_link_libraries(plcopen_core_part4_p4b1_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_p4b1_tests)
    add_test(NAME plcopen_core_part4_p4b1_tests COMMAND plcopen_core_part4_p4b1_tests)

    add_executable(plcopen_core_part4_p4b1_fuzz test/part4_p4b1_fuzz.cpp)
    target_link_libraries(plcopen_core_part4_p4b1_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_p4b1_fuzz)
    add_test(NAME plcopen_core_part4_p4b1_fuzz_smoke
             COMMAND plcopen_core_part4_p4b1_fuzz --iterations 2000)

    add_executable(plcopen_core_part4_p4b2_tests test/part4_p4b2_tests.cpp)
    target_link_libraries(plcopen_core_part4_p4b2_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_p4b2_tests)
    add_test(NAME plcopen_core_part4_p4b2_tests COMMAND plcopen_core_part4_p4b2_tests)

    add_executable(plcopen_core_part4_p4b2_fuzz test/part4_p4b2_fuzz.cpp)
    target_link_libraries(plcopen_core_part4_p4b2_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_p4b2_fuzz)
    add_test(NAME plcopen_core_part4_p4b2_fuzz_smoke
             COMMAND plcopen_core_part4_p4b2_fuzz --iterations 2000)

    add_executable(plcopen_core_part4_p4b3_tests test/part4_p4b3_tests.cpp)
    target_link_libraries(plcopen_core_part4_p4b3_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_p4b3_tests)
    add_test(NAME plcopen_core_part4_p4b3_tests COMMAND plcopen_core_part4_p4b3_tests)

    add_executable(plcopen_core_part4_p4b3_fuzz test/part4_p4b3_fuzz.cpp)
    target_link_libraries(plcopen_core_part4_p4b3_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_p4b3_fuzz)
    add_test(NAME plcopen_core_part4_p4b3_fuzz_smoke
             COMMAND plcopen_core_part4_p4b3_fuzz)

    add_executable(plcopen_core_part4_c3_tests test/part4_c3_tests.cpp)
    target_link_libraries(plcopen_core_part4_c3_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_c3_tests)
    add_test(NAME plcopen_core_part4_c3_tests COMMAND plcopen_core_part4_c3_tests)

    add_executable(plcopen_core_part4_c3_fuzz test/part4_c3_fuzz.cpp)
    target_link_libraries(plcopen_core_part4_c3_fuzz PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part4_c3_fuzz)
    add_test(NAME plcopen_core_part4_c3_fuzz_smoke
             COMMAND plcopen_core_part4_c3_fuzz --iterations 2000)

    set_tests_properties(
        plcopen_core_otg_fuzz_smoke
        plcopen_core_st_fuzz_smoke
        plcopen_core_st_l2b_fuzz_smoke
        plcopen_core_st_l5_fuzz_smoke
        plcopen_core_st_l6_fuzz_smoke
        plcopen_core_st_l7_fuzz_smoke
        plcopen_core_feetech_fuzz_smoke
        plcopen_core_part4_p4b1_fuzz_smoke
        plcopen_core_part4_p4b2_fuzz_smoke
        plcopen_core_part4_p4b3_fuzz_smoke
        plcopen_core_part4_c3_fuzz_smoke
        PROPERTIES LABELS fuzz)

    add_executable(plcopen_core_part5_homing_tests test/part5_homing_tests.cpp)
    target_link_libraries(plcopen_core_part5_homing_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part5_homing_tests)
    add_test(NAME plcopen_core_part5_homing_tests COMMAND plcopen_core_part5_homing_tests)

    add_executable(plcopen_core_part5_c5_tests test/part5_c5_tests.cpp)
    target_link_libraries(plcopen_core_part5_c5_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_part5_c5_tests)
    add_test(NAME plcopen_core_part5_c5_tests COMMAND plcopen_core_part5_c5_tests)

    add_executable(plcopen_core_y7b2b_stage5a_tests test/y7b2b_differential_stage5a_tests.cpp)
    target_link_libraries(plcopen_core_y7b2b_stage5a_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_y7b2b_stage5a_tests)
    if(CMAKE_CROSSCOMPILING)
        add_test(NAME plcopen_core_y7b2b_stage5a_tests
                 COMMAND plcopen_core_y7b2b_stage5a_tests --skip-wcet)
    else()
        add_test(NAME plcopen_core_y7b2b_stage5a_tests
                 COMMAND plcopen_core_y7b2b_stage5a_tests)
    endif()

    add_executable(plcopen_core_y7b2b_cartesian_takeover_tests test/y7b2b_cartesian_takeover_tests.cpp)
    target_link_libraries(plcopen_core_y7b2b_cartesian_takeover_tests PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_y7b2b_cartesian_takeover_tests)
    add_test(NAME plcopen_core_y7b2b_cartesian_takeover_tests
             COMMAND plcopen_core_y7b2b_cartesian_takeover_tests)

    add_executable(plcopen_core_replay_regression test/replay_regression.cpp)
    target_link_libraries(plcopen_core_replay_regression PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_replay_regression)
    add_test(NAME plcopen_core_replay_regression
             COMMAND plcopen_core_replay_regression ${CMAKE_CURRENT_SOURCE_DIR}/../testdata/replay)

    add_executable(plcopen_core_jitter_harness bench/jitter_harness.cpp)
    target_link_libraries(plcopen_core_jitter_harness PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_jitter_harness)
    add_test(NAME plcopen_core_jitter_harness_smoke
             COMMAND plcopen_core_jitter_harness --seconds 2 --no-rt)
    set_tests_properties(plcopen_core_jitter_harness_smoke PROPERTIES LABELS benchmark)

    add_executable(plcopen_core_benchmark bench/core_benchmark.cpp)
    target_link_libraries(plcopen_core_benchmark PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_benchmark)
    add_test(NAME plcopen_core_benchmark COMMAND plcopen_core_benchmark)
    set_tests_properties(plcopen_core_benchmark PROPERTIES LABELS benchmark)
    add_test(NAME plcopen_core_serial_chain_benchmark
             COMMAND plcopen_core_benchmark --serial-chain-only)
    set_tests_properties(plcopen_core_serial_chain_benchmark PROPERTIES LABELS benchmark)
    add_test(NAME plcopen_core_dynamics_benchmark
             COMMAND plcopen_core_benchmark --dynamics-only)
    set_tests_properties(plcopen_core_dynamics_benchmark PROPERTIES LABELS benchmark)
endif()

if((WIN32 OR (UNIX AND NOT APPLE)) AND
   (PLCOPEN_BUILD_DEMOS OR PLCOPEN_ENABLE_PROCESS_INTEGRATION_TESTS))
    add_executable(plcopen_core_ipc_executor_demo demo/ipc_executor_demo.cpp)
    target_link_libraries(plcopen_core_ipc_executor_demo PRIVATE plcopen::core)
    if(UNIX AND NOT APPLE)
        target_link_libraries(plcopen_core_ipc_executor_demo PRIVATE rt)
    endif()
    if(BUILD_TESTING AND PLCOPEN_ENABLE_PROCESS_INTEGRATION_TESTS)
        add_test(NAME plcopen_core_ipc_executor_process
                 COMMAND plcopen_core_ipc_executor_demo --cycles 2000)
        set_tests_properties(plcopen_core_ipc_executor_process PROPERTIES
            LABELS "integration;ipc"
            TIMEOUT 45
            PASS_REGULAR_EXPRESSION "IPC_EXECUTOR PASS"
            FAIL_REGULAR_EXPRESSION "IPC_EXECUTOR FAIL")
    endif()
endif()

if(PLCOPEN_BUILD_DEMOS)
    add_executable(plcopen_core_basic_fb_cycle demo/basic_fb_cycle.cpp)
    target_link_libraries(plcopen_core_basic_fb_cycle PRIVATE plcopen::plcopen)

    add_executable(plcopen_core_group_linear_move demo/group_linear_move.cpp)
    target_link_libraries(plcopen_core_group_linear_move PRIVATE plcopen::plcopen)

    add_executable(plcopen_core_trajectory_stream demo/trajectory_stream.cpp)
    target_link_libraries(plcopen_core_trajectory_stream PRIVATE plcopen::plcopen)

    add_executable(plcopen_core_rt_executor_demo demo/rt_executor_demo.cpp)
    target_link_libraries(plcopen_core_rt_executor_demo PRIVATE plcopen::core)
    if(UNIX AND NOT APPLE)
      target_link_libraries(plcopen_core_rt_executor_demo PRIVATE pthread)
    endif()

    add_executable(plcopen_core_group_path_motion demo/group_path_motion.cpp)
    target_link_libraries(plcopen_core_group_path_motion PRIVATE plcopen::plcopen)

    add_executable(plcopen_core_st_motion demo/st_motion.cpp)
    target_link_libraries(plcopen_core_st_motion PRIVATE plcopen::plcopen)

    add_executable(plcopen_core_cia402_single_axis_demo demo/cia402_single_axis_demo.cpp)
    target_link_libraries(plcopen_core_cia402_single_axis_demo PRIVATE plcopen::core)
    plcopen_core_rt_compile_options(plcopen_core_cia402_single_axis_demo)

    if(NOT EMSCRIPTEN)
        add_executable(plcopen_st_workbench_runner ../tools/st_workbench/runner.cpp)
        target_link_libraries(plcopen_st_workbench_runner PRIVATE plcopen::plcopen)
        if(MSVC)
            target_compile_options(plcopen_st_workbench_runner PRIVATE /utf-8)
        elseif(MINGW)
            target_link_options(plcopen_st_workbench_runner PRIVATE -municode)
        endif()
    endif()

    if(BUILD_TESTING)
        add_test(NAME plcopen_core_basic_fb_cycle_smoke COMMAND plcopen_core_basic_fb_cycle)
        add_test(NAME plcopen_core_group_linear_move_smoke COMMAND plcopen_core_group_linear_move)
        add_test(NAME plcopen_core_trajectory_stream_smoke COMMAND plcopen_core_trajectory_stream)
        add_test(NAME plcopen_core_group_path_motion_smoke COMMAND plcopen_core_group_path_motion)
        add_test(NAME plcopen_core_st_motion_smoke COMMAND plcopen_core_st_motion)
        add_test(NAME plcopen_core_cia402_single_axis_demo_smoke
                 COMMAND plcopen_core_cia402_single_axis_demo --check)
        set_tests_properties(plcopen_core_cia402_single_axis_demo_smoke PROPERTIES
            PASS_REGULAR_EXPRESSION
                "dc_locked=1 timing_gate=1 admitted=1 aligned=1 probe_verified=1 glitch_held=1 wkc_fault_latched=1 fault_reset_emitted=1 fault_recovered=1 direct_ipc_matched=1 pdo_digest=0x7b48728487f1abff")
        add_test(NAME plcopen_core_rt_executor_smoke
                 COMMAND plcopen_core_rt_executor_demo --cycles 2000 --trace
                         ${CMAKE_CURRENT_BINARY_DIR}/rt_executor_trace_smoke.bin)
        set_tests_properties(plcopen_core_rt_executor_smoke PROPERTIES
            PASS_REGULAR_EXPRESSION
                "commands_enqueued=[1-9][0-9]* commands_consumed=[1-9][0-9]* command_queue_full=0 command_rejections=[0-9]+ frames_planned=[1-9][0-9]* frames_consumed=[1-9][0-9]* starvation=0 feedback_bridged=[1-9][0-9]* feedback_queue_full=0 snapshot_published=[1-9][0-9]* snapshot_reads=[1-9][0-9]* snapshot_queue_full=0 overruns=[0-9]+ trace_records=[1-9][0-9]* trace_dropped=0"
            FAIL_REGULAR_EXPRESSION "EXECUTOR FAIL")
        if(Python3_Interpreter_FOUND)
            add_test(
                NAME plcopen_trace_tool_tests
                COMMAND ${CMAKE_COMMAND} -E env
                        PLCOPEN_TRACE_DEMO=$<TARGET_FILE:plcopen_core_rt_executor_demo>
                        ${Python3_EXECUTABLE} -m unittest tools.test_plcopen_trace -v)
            set_tests_properties(plcopen_trace_tool_tests PROPERTIES
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
        endif()
    endif()
endif()

if(PLCOPEN_BUILD_OFFLINE_WORKBENCH)
    find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
    set(workbench_dir "${CMAKE_CURRENT_SOURCE_DIR}/../tools/st_workbench")
    add_executable(plcopen_st_workbench_wasm "${workbench_dir}/runner.cpp")
    target_link_libraries(plcopen_st_workbench_wasm PRIVATE plcopen::plcopen)
    set_target_properties(plcopen_st_workbench_wasm PROPERTIES SUFFIX ".js")
    target_link_options(plcopen_st_workbench_wasm PRIVATE
        --no-entry
        "-sMODULARIZE=1"
        "-sEXPORT_NAME=createPlcopenModule"
        "-sENVIRONMENT=worker"
        "-sEXPORTED_RUNTIME_METHODS=HEAPU8,UTF8ToString"
        "-sALLOW_MEMORY_GROWTH=1"
        "-sINITIAL_MEMORY=33554432"
        "-sMAXIMUM_MEMORY=268435456"
        "-sSTACK_SIZE=8388608"
        "-sFILESYSTEM=0")

    set(workbench_html "${CMAKE_BINARY_DIR}/plcopen-gantry-offline.html")
    add_custom_command(
        OUTPUT "${workbench_html}"
        COMMAND "${Python3_EXECUTABLE}" "${workbench_dir}/build_offline.py"
            --glue "$<TARGET_FILE:plcopen_st_workbench_wasm>"
            --wasm "$<TARGET_FILE_DIR:plcopen_st_workbench_wasm>/plcopen_st_workbench_wasm.wasm"
            --output "${workbench_html}"
        DEPENDS plcopen_st_workbench_wasm
            "${workbench_dir}/build_offline.py"
            "${workbench_dir}/offline_runtime.js"
            "${workbench_dir}/offline_worker.js"
            "${workbench_dir}/demo.html"
            "${workbench_dir}/demo.css"
            "${workbench_dir}/demo.js"
            "${workbench_dir}/demo_view.js"
            "${workbench_dir}/demo_sample.st"
            "${workbench_dir}/projects/normal-machining.plcopen.json"
            "${workbench_dir}/projects/clamp-timeout.plcopen.json"
            "${workbench_dir}/projects/travel-limit.plcopen.json"
        VERBATIM)
    add_custom_target(plcopen_st_workbench_offline ALL DEPENDS "${workbench_html}")
endif()

# DoD §5.3 evidence tool: legacy-vs-core cycle cost on an equivalent workload.
# Only meaningful (and only built) when the frozen v0.x line is enabled.
if(PLCOPEN_BUILD_LEGACY)
    add_executable(plcopen_core_legacy_compare bench/legacy_compare.cpp)
    target_link_libraries(plcopen_core_legacy_compare PRIVATE plcopen::core plcopen)
endif()

install(TARGETS plcopen_core
    EXPORT plcopenTargets)

install(DIRECTORY adapters axis dyn exec fb geom kin otg plan rt st stream
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/plcopen
    FILES_MATCHING PATTERN "*.h")
