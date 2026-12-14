cmake_minimum_required(VERSION 3.20)

if(NOT CMAKE_TOOLCHAIN_FILE)
  set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi.cmake)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

project(quadcopter C ASM)

set(TP ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
set(TUSB ${TP}/tinyusb/src)

if(NOT EXISTS ${TP}/tinyusb OR NOT EXISTS ${TP}/fatfs)
  message(FATAL_ERROR "third_party/ is missing: run scripts/fetch_deps.sh")
endif()

add_executable(fw.elf
  src/main.c
  src/arming.c
  src/controller.c
  src/rig.c
  src/flightlog.c
  src/watchdog.c
  src/battery.c
  src/drivers/vbat.c
  src/clock.c
  src/time.c
  src/console.c
  src/syscalls.c
  src/fault.c
  src/drivers/spi.c
  src/drivers/i2c.c
  src/drivers/baro.c
  src/drivers/sdmmc.c
  src/storage/diskio.c
  src/storage/sdlog.c
  src/storage/sdxfer.c
  ${TP}/fatfs/source/ff.c
  src/drivers/icm426xx.c
  src/drivers/ibus.c
  src/drivers/motors.c
  src/cal_manager.c
  src/estimation/gyro_cal.c
  src/estimation/attitude.c
  src/estimation/alt_hold.c
  src/estimation/vert_assist.c
  src/estimation/baro_guard.c
  src/estimation/imu_fusion.c
  src/usb/usb_descriptors.c

  ${TP}/cmsis_device_h7/Source/Templates/gcc/startup_stm32h743xx.s
  ${TP}/cmsis_device_h7/Source/Templates/system_stm32h7xx.c

  ${TUSB}/tusb.c
  ${TUSB}/common/tusb_fifo.c
  ${TUSB}/device/usbd.c
  ${TUSB}/class/cdc/cdc_device.c
  ${TUSB}/portable/synopsys/dwc2/dcd_dwc2.c
  ${TUSB}/portable/synopsys/dwc2/dwc2_common.c
)

target_include_directories(fw.elf PRIVATE
  src
  src/usb
  src/storage
  ${TP}/fatfs/source
  ${TP}/cmsis_core/Include
  ${TP}/cmsis_device_h7/Include
  ${TUSB}
)

target_compile_definitions(fw.elf PRIVATE
  STM32H743xx
  HSE_VALUE=8000000
  USE_PWR_LDO_SUPPLY
  CFG_TUSB_MCU=OPT_MCU_STM32H7
)

set(CPU_FLAGS -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)

target_compile_options(fw.elf PRIVATE
  ${CPU_FLAGS}
  -ffunction-sections -fdata-sections
  -Wall -Wextra -Wno-unused-parameter
  $<$<COMPILE_LANGUAGE:C>:-std=gnu11>
)

target_link_options(fw.elf PRIVATE
  ${CPU_FLAGS}
  -T${CMAKE_CURRENT_SOURCE_DIR}/linker/stm32h743_flash.ld
  -Wl,--gc-sections
  -Wl,-Map=${CMAKE_BINARY_DIR}/fw.map
  -Wl,--print-memory-usage
  --specs=nano.specs --specs=nosys.specs
  -u _printf_float
)
target_link_libraries(fw.elf PRIVATE m)

add_custom_command(TARGET fw.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary fw.elf fw.bin
  COMMAND ${CMAKE_SIZE} fw.elf
)

# Flash over USB DFU (see scripts/flash.sh).
add_custom_target(flash
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/scripts/flash.sh ${CMAKE_BINARY_DIR}/fw.bin
  DEPENDS fw.elf
  USES_TERMINAL
)
