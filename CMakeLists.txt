cmake_minimum_required(VERSION 3.20)
project(modbus_rtu_crc16_sim VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(modbus_core STATIC src/modbus_crc.cpp src/modbus_slave.cpp)
target_include_directories(modbus_core PUBLIC include)

if(MSVC)
  target_compile_options(modbus_core PUBLIC /W4)
else()
  target_compile_options(modbus_core PUBLIC -Wall -Wextra -Wpedantic)
endif()

add_executable(modbus_sim src/main.cpp)
target_link_libraries(modbus_sim PRIVATE modbus_core)

add_executable(modbus_tests tests/test_modbus.cpp)
target_link_libraries(modbus_tests PRIVATE modbus_core)

enable_testing()
add_test(NAME modbus_tests COMMAND modbus_tests)