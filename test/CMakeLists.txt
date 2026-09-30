cmake_minimum_required(VERSION 3.16)
project(CUERT_SensingNode_Tests C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror=implicit-function-declaration)

include_directories(
    unity
    include
)

set(TEST_SRCS
    unity/unity.c
    src/mock_implementations.c
    test_gps_neo6m.c
    test_imu_filter.c
    test_bmi160.c
    test_uart_relay.c
    test_mqtt_publish.c
    test_telemetry_integration.c
    test_runner.c
)

add_executable(run_tests ${TEST_SRCS})

if(UNIX)
    target_link_libraries(run_tests m)
endif()

enable_testing()
add_test(NAME AllUnitTests COMMAND run_tests)
