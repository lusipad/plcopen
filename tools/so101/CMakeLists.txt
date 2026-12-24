if(MSVC)
  add_compile_options(/utf-8)
endif()

if(BUILD_TESTING AND PLCOPEN_BUILD_TESTS)
  add_executable(plcopen_so101_read_only_probe_tests
                 read_only_probe_tests.cpp)
  target_link_libraries(plcopen_so101_read_only_probe_tests
                        PRIVATE plcopen::core)
  # These tests instantiate the header-only core. Match its RT test contract
  # so gcovr does not merge incompatible exception-enabled/disabled CFGs.
  plcopen_core_rt_compile_options(plcopen_so101_read_only_probe_tests)
  target_include_directories(plcopen_so101_read_only_probe_tests
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(NAME plcopen_so101_read_only_probe_tests
           COMMAND plcopen_so101_read_only_probe_tests)

  add_executable(plcopen_so101_comparison_tests
                 comparison_tests.cpp
                 comparison.cpp)
  target_link_libraries(plcopen_so101_comparison_tests
                        PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_so101_comparison_tests)
  target_include_directories(plcopen_so101_comparison_tests
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(NAME plcopen_so101_comparison_tests
           COMMAND plcopen_so101_comparison_tests)

  add_executable(plcopen_so101_telemetry_tests
                 telemetry_tests.cpp)
  target_link_libraries(plcopen_so101_telemetry_tests
                        PRIVATE plcopen::core)
  plcopen_core_rt_compile_options(plcopen_so101_telemetry_tests)
  target_include_directories(plcopen_so101_telemetry_tests
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(NAME plcopen_so101_telemetry_tests
           COMMAND plcopen_so101_telemetry_tests)
endif()

if(PLCOPEN_BUILD_SO101_TOOLS)
  if(WIN32)
    set(PLCOPEN_SO101_SERIAL_SRC win32_serial.cpp)
  elseif(UNIX AND NOT APPLE)
    set(PLCOPEN_SO101_SERIAL_SRC posix_serial.cpp)
  else()
    message(FATAL_ERROR
            "PLCOPEN_BUILD_SO101_TOOLS currently requires Windows or Linux")
  endif()

  add_executable(plcopen_so101_discover
                 discover.cpp
                 ${PLCOPEN_SO101_SERIAL_SRC})
  target_link_libraries(plcopen_so101_discover PRIVATE plcopen::core)
  target_include_directories(plcopen_so101_discover
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

  add_executable(plcopen_so101_telemetry
                 telemetry.cpp
                 ${PLCOPEN_SO101_SERIAL_SRC})
  target_link_libraries(plcopen_so101_telemetry PRIVATE plcopen::core)
  target_include_directories(plcopen_so101_telemetry
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

  add_executable(plcopen_so101_compare
                 compare.cpp
                 comparison.cpp)
  target_link_libraries(plcopen_so101_compare PRIVATE plcopen::core)
  target_include_directories(plcopen_so101_compare
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
endif()
