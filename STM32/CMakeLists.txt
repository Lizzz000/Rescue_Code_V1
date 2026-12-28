cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi-gcc.cmake")
endif()

project(rescue_omni_stm32 C ASM)
option(CHASSIS_MOTOR_DIAGNOSTICS "Append raw motor feedback to USART6 only" ON)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(MCU_FLAGS
    -mcpu=cortex-m4
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
    -mthumb
)

# RoboMaster Type-C + Damiao DM-H3510
set(USER_SOURCES
    Core/Src/main.c
    Core/Src/gpio.c
    Core/Src/can.c
    Core/Src/tim.c
    Core/Src/stm32f4xx_it.c
    Core/Src/stm32f4xx_hal_msp.c
    Core/Src/system_stm32f4xx.c
    Core/Src/syscalls.c
    Core/Bsp/bsp_can.c
    Core/Bsp/bsp_usart.c
    Core/Bsp/bsp_adc.c
    Core/Bsp/bsp_dwt.c
    Core/Bsp/bsp_imu_pwm.c
    Core/Bsp/bsp_led.c
    Core/Devices/BMI088driver.c
    Core/Algorithm/quaternion_ins.c
    Core/Algorithm/heading_eskf.c
    Core/Algorithm/wheel_encoder.c
    Core/Devices/dm_motor_drv.c
    Core/Control/dm_motor_ctrl.c
    Core/Control/chassis_core.c
    Core/Task/chassis_task.c
)

set(HAL_SOURCES
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
)

set(STARTUP_SOURCE
    Startup/startup_stm32f407xx.s
)

add_executable(${PROJECT_NAME}
    ${USER_SOURCES}
    ${HAL_SOURCES}
    ${STARTUP_SOURCE}
)

target_include_directories(${PROJECT_NAME} PRIVATE
    Core/Algorithm
    Core/Bsp
    Core/Communication
    Core/Control
    Core/Devices
    Core/Inc
    Core/Task
    Drivers/STM32F4xx_HAL_Driver/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    STM32F407xx
    HSE_VALUE=12000000U
    CHASSIS_MOTOR_DIAGNOSTICS=$<BOOL:${CHASSIS_MOTOR_DIAGNOSTICS}>
)

target_compile_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -ffunction-sections
    -fdata-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g0>
    $<$<CONFIG:RelWithDebInfo>:-O2 -g2>
)

set_source_files_properties(${USER_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Werror;-Wno-unused-parameter"
)

target_link_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F407IGHx_FLASH.ld
    -specs=nano.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.map
)

target_link_libraries(${PROJECT_NAME} PRIVATE
    m
    c
    nosys
)

set(ELF_FILE $<TARGET_FILE:${PROJECT_NAME}>)
set(HEX_FILE ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex)
set(BIN_FILE ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex ${ELF_FILE} ${HEX_FILE}
    COMMAND ${CMAKE_OBJCOPY} -O binary -S ${ELF_FILE} ${BIN_FILE}
    COMMAND ${CMAKE_SIZE} ${ELF_FILE}
    COMMENT "Generating HEX/BIN and reporting firmware size"
)
