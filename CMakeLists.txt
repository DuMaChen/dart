cmake_minimum_required(VERSION 3.22)

# Enforce cross-compilation toolchain when invoked directly without --preset
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi-gcc.cmake"
        CACHE FILEPATH "ARM GCC toolchain file")
endif()

project(dart_task LANGUAGES C ASM)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Target MCU & FPU flags (STM32F407IGHx / Cortex-M4F / FPv4-SP-D16 hard-float)
set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc/STM32F407IGHx_FLASH.ld")

# Source list mirrors MDK-ARM/chassis_task.uvprojx groups 1:1
# (except startup_stm32f407xx.s and FreeRTOS port.c which use GCC variants).
set(PROJECT_SOURCES
    # GCC startup, minimal newlib stubs & CMSIS-DSP fast trig (matches arm_cortexM4lf_math.lib)
    cmake/gcc/startup_stm32f407xx.s
    cmake/gcc/syscalls.c
    cmake/gcc/sysmem.c
    cmake/gcc/cmsis_dsp_trig.c

    # Application/User (12)
    Src/main.c
    Src/gpio.c
    Src/can.c
    Src/dma.c
    Src/freertos.c
    Src/i2c.c
    Src/rtc.c
    Src/spi.c
    Src/tim.c
    Src/usart.c
    Src/stm32f4xx_it.c
    Src/stm32f4xx_hal_msp.c

    # Drivers/CMSIS (1)
    Src/system_stm32f4xx.c

    # Drivers/STM32F4xx_HAL_Driver (25)
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rtc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rtc_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c

    # Middlewares/FreeRTOS V10.0.1 (10)
    Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    Middlewares/Third_Party/FreeRTOS/Source/list.c
    Middlewares/Third_Party/FreeRTOS/Source/queue.c
    Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    Middlewares/Third_Party/FreeRTOS/Source/timers.c
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c

    # boards (12)
    bsp/boards/bsp_buzzer.c
    bsp/boards/bsp_can.c
    bsp/boards/bsp_delay.c
    bsp/boards/bsp_flash.c
    bsp/boards/bsp_imu_pwm.c
    bsp/boards/bsp_led.c
    bsp/boards/bsp_rc.c
    bsp/boards/bsp_spi.c
    bsp/boards/bsp_fric.c
    bsp/boards/bsp_laser.c
    bsp/boards/bsp_usart.c
    bsp/boards/bsp_pwm.c

    # application (15)
    application/calibrate_task.c
    application/detect_task.c
    application/INS_task.c
    application/led_flow_task.c
    application/remote_control.c
    application/test_task.c
    application/gimbal_behaviour.c
    application/shoot.c
    application/CAN_receive.c
    application/referee.c
    application/referee_usart_task.c
    application/AutoGimbal.c
    application/ECterminal.c
    application/Service_USB.c
    application/missile_task.c

    # devices (4)
    components/devices/BMI088driver.c
    components/devices/BMI088Middleware.c
    components/devices/ist8310driver.c
    components/devices/ist8310driver_middleware.c

    # algorithm (2)
    components/algorithm/AHRS_middleware.c
    components/algorithm/user_lib.c

    # controller (1)
    components/controller/pid.c

    # support (3)
    support/CRC8_CRC16.c
    support/fifo.c
    support/mem_mang4.c

    # usb_cdc (4)
    usb_cdc/usb_device.c
    usb_cdc/usbd_cdc_if.c
    usb_cdc/usbd_conf.c
    usb_cdc/usbd_desc.c

    # STM32_USB_Device_Library (4)
    STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
    STM32_USB_Device_Library/Core/Src/usbd_core.c
    STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
)

add_executable(${PROJECT_NAME} ${PROJECT_SOURCES})

set_target_properties(${PROJECT_NAME} PROPERTIES
    SUFFIX ".elf"
)

target_include_directories(${PROJECT_NAME} PRIVATE
    Inc
    Drivers/STM32F4xx_HAL_Driver/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
    bsp/boards
    application
    components/algorithm
    components/algorithm/Include
    components/controller
    components/devices
    support
    STM32_USB_Device_Library/Class/CDC/Inc
    STM32_USB_Device_Library/Core/Inc
    usb_cdc
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    STM32F407xx
    ARM_MATH_CM4
    __FPU_PRESENT=1U
    ARM_MATH_MATRIX_CHECK
    ARM_MATH_ROUNDING
)

target_compile_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -Wall
    -fdata-sections
    -ffunction-sections
    $<$<COMPILE_LANGUAGE:C>:-fno-strict-aliasing>
    $<$<CONFIG:Debug>:-O0 -g3>
    $<$<CONFIG:RelWithDebInfo>:-O1 -g3>
    $<$<CONFIG:Release>:-O1 -g>
)

target_link_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -T${LINKER_SCRIPT}
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.map,--cref
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    -Wl,--no-enum-size-warning
    -Wl,--no-wchar-size-warning
)

# Link prebuilt ARM EABI v7E-M hard-FP AHRS.lib from Keil project.
# Verified ABI-safe: cross-library signatures use only fp32/pointers/bool_t (no enum/wchar_t).
# Note: arm_sin_f32 / arm_cos_f32 / sinTable_f32 are compiled natively via cmake/gcc/cmsis_dsp_trig.c
# because ARMCC's arm_cortexM4lf_math.lib uses Tag_nodefaults attributes rejected by GNU ld 2.4x.
target_link_libraries(${PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/components/algorithm/AHRS.lib"
    c
    m
    nosys
)

# Relink if linker script changes
set_target_properties(${PROJECT_NAME} PROPERTIES
    LINK_DEPENDS "${LINKER_SCRIPT}"
)

# Post-build: generate .hex, .bin and print size summary
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary -S $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:${PROJECT_NAME}>
    COMMENT "Generating ${PROJECT_NAME}.hex and ${PROJECT_NAME}.bin"
)

# Optional OpenOCD flashing targets (requires openocd in PATH)
find_program(OPENOCD_EXECUTABLE openocd)
if(OPENOCD_EXECUTABLE)
    add_custom_target(flash
        COMMAND ${OPENOCD_EXECUTABLE}
            -f "${CMAKE_CURRENT_SOURCE_DIR}/cmake/openocd/cmsis-dap.cfg"
            -c "program $<TARGET_FILE:${PROJECT_NAME}> verify reset exit"
        DEPENDS ${PROJECT_NAME}
        COMMENT "Flashing ${PROJECT_NAME}.elf via CMSIS-DAP (OpenOCD)"
    )

    add_custom_target(flash-stlink
        COMMAND ${OPENOCD_EXECUTABLE}
            -f "${CMAKE_CURRENT_SOURCE_DIR}/cmake/openocd/stlink.cfg"
            -c "program $<TARGET_FILE:${PROJECT_NAME}> verify reset exit"
        DEPENDS ${PROJECT_NAME}
        COMMENT "Flashing ${PROJECT_NAME}.elf via ST-Link (OpenOCD)"
    )
endif()
