cmake_minimum_required(VERSION 3.22)

project(sensing C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

# ============================================================
# Main Application
# ============================================================

add_executable(${PROJECT_NAME})

set_target_properties(${PROJECT_NAME} PROPERTIES
    SUFFIX ".elf"
)

# ============================================================
# Application Sources
# ============================================================

target_sources(${PROJECT_NAME} PRIVATE
    Core/Src/sensor_dma.c
    Core/Src/sensor_state.c
    Core/Src/imu_app.c
    Core/Src/gnss_app.c
    Core/Src/fusion_app.c

    Core/Src/gpio.c
    Core/Src/i2c.c
    Core/Src/spi.c
    Core/Src/usart.c

    Components/ASM330LHH/asm330lhh_reg.c
    Components/ASM330LHH/asm330lhh_port.c

    Components/LIS2MDL/lis2mdl_reg.c
    Components/LIS2MDL/lis2mdl.c

    bsp/magnetometer_monitor.c
)

# ============================================================
# Include Directories
# ============================================================

target_include_directories(${PROJECT_NAME} PRIVATE
    Core/Inc

    Components/ASM330LHH
    Components/LIS2MDL

    Components/GNSS1A1
    Components/GNSS1A1/Middleware/LibGNSS
    Components/GNSS1A1/Middleware/LibNMEA

    bsp
)

# ============================================================
# STM32CubeMX / HAL / FreeRTOS
# ============================================================

add_subdirectory(cmake/stm32cubemx)

target_link_libraries(${PROJECT_NAME}
    stm32cubemx
    m
)

# ============================================================
# GNSS Driver Sources
# ============================================================

target_sources(STM32_Drivers PRIVATE
    Components/GNSS1A1/gnss1a1_gnss.c
    Components/GNSS1A1/gnss1a1_port.c

    Components/GNSS1A1/teseo_liv3f.c
    Components/GNSS1A1/teseo_liv3f_i2c.c
    Components/GNSS1A1/teseo_liv3f_uart.c
    Components/GNSS1A1/teseo_liv3f_queue.c

    Components/GNSS1A1/Middleware/LibGNSS/gnss_parser.c
    Components/GNSS1A1/Middleware/LibNMEA/NMEA_parser.c
)

target_include_directories(STM32_Drivers PRIVATE
    Core/Inc

    Components/GNSS1A1
    Components/GNSS1A1/Middleware/LibGNSS
    Components/GNSS1A1/Middleware/LibNMEA
)

# ============================================================
# Compile Options
# ============================================================

target_compile_options(FreeRTOS PRIVATE
    ${MCU_FLAGS}
    -Os
    -g3
    -ffunction-sections
    -fdata-sections
)

target_compile_options(STM32_Drivers PRIVATE
    ${MCU_FLAGS}
    -Os
    -g3
    -ffunction-sections
    -fdata-sections
)

target_compile_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -Wall
    -Wextra
    -Werror
    -Os
    -g3
    -ffunction-sections
    -fdata-sections
)

# ============================================================
# Linker Options
# ============================================================

target_link_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -T${CMAKE_CURRENT_SOURCE_DIR}/STM32G431xx_FLASH.ld
    --specs=nano.specs
    -u _printf_float
    -Wl,--gc-sections
    -Wl,-Map=${PROJECT_NAME}.map
)

set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY
    LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/STM32G431xx_FLASH.ld
)

# ============================================================
# Post Build: Generate BIN and Display Size
# ============================================================

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY}
        -O binary
        $<TARGET_FILE:${PROJECT_NAME}>
        ${PROJECT_NAME}.bin

    COMMAND ${CMAKE_SIZE}
        $<TARGET_FILE:${PROJECT_NAME}>
)