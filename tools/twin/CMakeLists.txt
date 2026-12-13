if(MSVC)
  add_compile_options(/utf-8)
endif()

if(PLCOPEN_BUILD_DEMOS)
  add_executable(plcopen_servo_compare servo_compare.cpp servo_response.cpp mechanical_load.cpp
                 feedback_link.cpp parameter_sweep.cpp parameter_identification.cpp)
  target_link_libraries(plcopen_servo_compare PRIVATE plcopen::core)
endif()

if(BUILD_TESTING AND PLCOPEN_BUILD_CORE_TESTS)
  add_executable(plcopen_servo_response_tests servo_response_tests.cpp servo_response.cpp)
  target_link_libraries(plcopen_servo_response_tests PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_servo_response_tests)
  add_test(NAME plcopen_servo_response_tests COMMAND plcopen_servo_response_tests)

  add_executable(plcopen_mechanical_load_tests mechanical_load_tests.cpp mechanical_load.cpp servo_response.cpp)
  target_link_libraries(plcopen_mechanical_load_tests PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_mechanical_load_tests)
  add_test(NAME plcopen_mechanical_load_tests COMMAND plcopen_mechanical_load_tests)

  add_executable(plcopen_feedback_link_tests feedback_link_tests.cpp feedback_link.cpp
                 mechanical_load.cpp servo_response.cpp)
  target_link_libraries(plcopen_feedback_link_tests PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_feedback_link_tests)
  add_test(NAME plcopen_feedback_link_tests COMMAND plcopen_feedback_link_tests)

  add_executable(plcopen_parameter_sweep_tests parameter_sweep_tests.cpp parameter_sweep.cpp
                 feedback_link.cpp mechanical_load.cpp servo_response.cpp)
  target_link_libraries(plcopen_parameter_sweep_tests PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_parameter_sweep_tests)
  add_test(NAME plcopen_parameter_sweep_tests COMMAND plcopen_parameter_sweep_tests)

  add_executable(plcopen_parameter_identification_tests parameter_identification_tests.cpp
                 parameter_identification.cpp parameter_sweep.cpp feedback_link.cpp
                 mechanical_load.cpp servo_response.cpp)
  target_link_libraries(plcopen_parameter_identification_tests PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_parameter_identification_tests)
  add_test(NAME plcopen_parameter_identification_tests COMMAND plcopen_parameter_identification_tests)
endif()

if(PLCOPEN_BUILD_DEMOS)
  add_executable(plcopen_bench_audit bench_audit_main.cpp bench_audit.cpp)
  target_link_libraries(plcopen_bench_audit PRIVATE plcopen::core)
endif()

if(BUILD_TESTING AND PLCOPEN_BUILD_CORE_TESTS)
  add_executable(plcopen_bench_audit_tests bench_audit_tests.cpp bench_audit.cpp)
  target_link_libraries(plcopen_bench_audit_tests PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_bench_audit_tests)
  add_test(NAME plcopen_bench_audit_tests COMMAND plcopen_bench_audit_tests)
endif()
