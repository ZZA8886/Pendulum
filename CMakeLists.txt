cmake_minimum_required(VERSION 3.22)

project(Pendulum C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_EXECUTABLE_SUFFIX ".elf")

add_executable(${PROJECT_NAME}
  Core/Startup/startup_stm32f407xx.s
  Core/Src/main.c
  Core/Src/gpio.c
  Core/Src/tim.c
  Core/Src/usart.c
  Core/Src/TIM5_Cap.c
  Core/Src/gray.c
  Core/Src/motor.c
  Core/Src/wheel_encoder.c
  Core/Src/balance_controller.c
  Core/Src/robot_app.c
  Core/Src/syscalls.c
  Core/Src/stm32f4xx_it.c
  Core/Src/stm32f4xx_hal_msp.c
  Core/Src/system_stm32f4xx.c
  USB_DEVICE/App/usb_device.c
  USB_DEVICE/App/usbd_cdc_if.c
  USB_DEVICE/App/usbd_desc.c
  USB_DEVICE/Target/usbd_conf.c
  Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
  Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
  Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
  Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd_ex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
  USE_HAL_DRIVER
  STM32F407xx
)

target_include_directories(${PROJECT_NAME} PRIVATE
  Core/Inc
  USB_DEVICE/App
  USB_DEVICE/Target
  Middlewares/ST/STM32_USB_Device_Library/Core/Inc
  Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
  Drivers/STM32F4xx_HAL_Driver/Inc
  Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
  Drivers/CMSIS/Device/ST/STM32F4xx/Include
  Drivers/CMSIS/Include
)

target_compile_options(${PROJECT_NAME} PRIVATE
  -mcpu=cortex-m4
  -mthumb
  -mfpu=fpv4-sp-d16
  -mfloat-abi=hard
  -ffunction-sections
  -fdata-sections
  -Wall
  -Wextra
  -Wno-unused-parameter
)

target_link_options(${PROJECT_NAME} PRIVATE
  -mcpu=cortex-m4
  -mthumb
  -mfpu=fpv4-sp-d16
  -mfloat-abi=hard
  -T${CMAKE_SOURCE_DIR}/STM32F407ZGTx_FLASH.ld
  -Wl,-Map=${PROJECT_NAME}.map
  -Wl,--gc-sections
  -Wl,--no-warn-rwx-segments
  -Wl,--print-memory-usage
  -specs=nano.specs
  -specs=nosys.specs
)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
)

set(OPENOCD_ROOT "${CMAKE_SOURCE_DIR}/.tools/openocd/xpack-openocd-0.12.0-7" CACHE PATH "OpenOCD installation root")
if(WIN32)
  set(_OPENOCD_EXECUTABLE_DEFAULT "${OPENOCD_ROOT}/bin/openocd.exe")
else()
  set(_OPENOCD_EXECUTABLE_DEFAULT "${OPENOCD_ROOT}/bin/openocd")
endif()

set(OPENOCD_EXECUTABLE "${_OPENOCD_EXECUTABLE_DEFAULT}" CACHE FILEPATH "OpenOCD executable")
set(OPENOCD_SCRIPTS "${OPENOCD_ROOT}/openocd/scripts" CACHE PATH "OpenOCD scripts directory")
set(OPENOCD_INTERFACE "interface/cmsis-dap.cfg" CACHE STRING "OpenOCD CMSIS-DAP interface config")
set(OPENOCD_TARGET "target/stm32f4x.cfg" CACHE STRING "OpenOCD STM32 target config")
set(OPENOCD_ADAPTER_SPEED "500" CACHE STRING "OpenOCD SWD adapter speed in kHz")
set(OPENOCD_ADAPTER_SERIAL "" CACHE STRING "Optional CMSIS-DAP adapter serial number")

set(_OPENOCD_ADAPTER_ARGS)
if(OPENOCD_ADAPTER_SERIAL)
  list(APPEND _OPENOCD_ADAPTER_ARGS -c "adapter serial ${OPENOCD_ADAPTER_SERIAL}")
endif()

set(_OPENOCD_COMMON_ARGS
  -s ${OPENOCD_SCRIPTS}
  -f ${OPENOCD_INTERFACE}
  ${_OPENOCD_ADAPTER_ARGS}
  -c "transport select swd"
  -f ${OPENOCD_TARGET}
  -c "adapter speed ${OPENOCD_ADAPTER_SPEED}"
)

add_custom_target(flash_dap
  DEPENDS ${PROJECT_NAME}
  COMMAND ${OPENOCD_EXECUTABLE}
    ${_OPENOCD_COMMON_ARGS}
    -c "program {$<TARGET_FILE:${PROJECT_NAME}>} verify reset exit"
  USES_TERMINAL
  VERBATIM
  COMMENT "Flashing ${PROJECT_NAME} with CMSIS-DAP"
)

add_custom_target(reset_dap
  COMMAND ${OPENOCD_EXECUTABLE}
    ${_OPENOCD_COMMON_ARGS}
    -c "init"
    -c "reset run"
    -c "shutdown"
  USES_TERMINAL
  VERBATIM
  COMMENT "Resetting target with CMSIS-DAP"
)
