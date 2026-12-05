# SPDX-License-Identifier: GPL-3.0-or-later
add_library(cppwrf_io STATIC
  config.cpp
  option_tiers.cpp
  output.cpp
  verified_combos.cpp
  verified_options.cpp
)
# the verification tier table (data/option_tiers.txt) compiled into the binaries (src/io/option_tiers.cpp)
add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/generated/option_tiers.inc
  COMMAND ${CMAKE_COMMAND} -DIN=${CMAKE_SOURCE_DIR}/data/option_tiers.txt
          -DOUT=${CMAKE_BINARY_DIR}/generated/option_tiers.inc -P ${CMAKE_CURRENT_SOURCE_DIR}/option_tiers.cmake
  DEPENDS ${CMAKE_SOURCE_DIR}/data/option_tiers.txt ${CMAKE_CURRENT_SOURCE_DIR}/option_tiers.cmake VERBATIM)
target_sources(cppwrf_io PRIVATE ${CMAKE_BINARY_DIR}/generated/option_tiers.inc)
# the verified combinations (data/verified_combos.txt, tools/verified_combos.py) compiled in the same way
# (src/io/verified_combos.cpp)
add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/generated/verified_combos.inc
  COMMAND ${CMAKE_COMMAND} -DIN=${CMAKE_SOURCE_DIR}/data/verified_combos.txt
          -DOUT=${CMAKE_BINARY_DIR}/generated/verified_combos.inc -P ${CMAKE_CURRENT_SOURCE_DIR}/verified_combos.cmake
  DEPENDS ${CMAKE_SOURCE_DIR}/data/verified_combos.txt ${CMAKE_CURRENT_SOURCE_DIR}/verified_combos.cmake VERBATIM)
target_sources(cppwrf_io PRIVATE ${CMAKE_BINARY_DIR}/generated/verified_combos.inc)
# the verified option values of the FP32 builds (data/verified_options.txt, tools/verified_options.py) likewise
# (src/io/verified_options.cpp)
add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/generated/verified_options.inc
  COMMAND ${CMAKE_COMMAND} -DIN=${CMAKE_SOURCE_DIR}/data/verified_options.txt
          -DOUT=${CMAKE_BINARY_DIR}/generated/verified_options.inc -P ${CMAKE_CURRENT_SOURCE_DIR}/verified_options.cmake
  DEPENDS ${CMAKE_SOURCE_DIR}/data/verified_options.txt ${CMAKE_CURRENT_SOURCE_DIR}/verified_options.cmake VERBATIM)
target_sources(cppwrf_io PRIVATE ${CMAKE_BINARY_DIR}/generated/verified_options.inc)
target_include_directories(cppwrf_io PRIVATE ${CMAKE_BINARY_DIR}/generated)

target_include_directories(cppwrf_io PUBLIC
  ${CMAKE_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_compile_features(cppwrf_io PUBLIC cxx_std_20)

# Resolve test and script directories
if (EXISTS "${CMAKE_SOURCE_DIR}/tests/unit/io")
  set(CPPWRF_IO_TEST_DIR "${CMAKE_SOURCE_DIR}/tests/unit/io")
else()
  set(CPPWRF_IO_TEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/unit/io")
endif()

if (EXISTS "${CMAKE_SOURCE_DIR}/scripts")
  set(CPPWRF_SCRIPTS_DIR "${CMAKE_SOURCE_DIR}/scripts")
else()
  set(CPPWRF_SCRIPTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts")
endif()

# Unit tests
add_executable(test_io_config "${CPPWRF_IO_TEST_DIR}/test_config.cpp")
target_link_libraries(test_io_config PRIVATE cppwrf_io)
target_compile_features(test_io_config PRIVATE cxx_std_20)
add_test(NAME test_io_config COMMAND test_io_config)
# (its concurrent readers looped forever on a Config without the lock of its keys read: a time limit, not a hang)
set_tests_properties(test_io_config PROPERTIES TIMEOUT 300)

# the verification tiers (data/option_tiers.txt): the parser, the gate and the attribute text on dummy rows
add_executable(test_option_tiers "${CPPWRF_IO_TEST_DIR}/test_option_tiers.cpp")
target_link_libraries(test_option_tiers PRIVATE cppwrf_io)
target_compile_features(test_option_tiers PRIVATE cxx_std_20)
add_test(NAME test_option_tiers COMMAND test_option_tiers)
set_tests_properties(test_option_tiers PROPERTIES LABELS unit)

# the FP32 builds' verified option values (data/verified_options.txt): the parser, the rule and the gate on small
# tables, the built-in table's shape, and mutants of the rule's refusals (each must be seen)
add_executable(test_verified_options "${CPPWRF_IO_TEST_DIR}/test_verified_options.cpp")
target_link_libraries(test_verified_options PRIVATE cppwrf_io)
target_compile_features(test_verified_options PRIVATE cxx_std_20)
add_test(NAME test_verified_options COMMAND test_verified_options)
set_tests_properties(test_verified_options PROPERTIES LABELS unit)

add_executable(test_io_output "${CPPWRF_IO_TEST_DIR}/test_output.cpp")
target_link_libraries(test_io_output PRIVATE cppwrf_io)
target_compile_features(test_io_output PRIVATE cxx_std_20)
add_test(NAME test_io_output COMMAND test_io_output)

add_executable(test_io_cross_writer "${CPPWRF_IO_TEST_DIR}/test_cross_writer.cpp")
target_link_libraries(test_io_cross_writer PRIVATE cppwrf_io)
target_compile_features(test_io_cross_writer PRIVATE cxx_std_20)

find_package(Python3 COMPONENTS Interpreter QUIET)
if (Python3_Interpreter_FOUND)
  add_test(NAME test_python_io
    COMMAND ${Python3_EXECUTABLE} "${CPPWRF_SCRIPTS_DIR}/test_cppwrf_io.py" --cross-writer "$<TARGET_FILE:test_io_cross_writer>"
  )
endif()
