#!/bin/bash
# Build script for Rosmaster STM32F103RC firmware using Keil ARMCC V5
set -e

ARMCC="/d/ProgramData/Keil_v5/ARM/ARMCC/Bin/armcc.exe"
ARMASM="/d/ProgramData/Keil_v5/ARM/ARMCC/Bin/armasm.exe"
ARMLINK="/d/ProgramData/Keil_v5/ARM/ARMCC/Bin/armlink.exe"
FROMELF="/d/ProgramData/Keil_v5/ARM/ARMCC/Bin/fromelf.exe"

PROJDIR="D:/Workspace/robot_stm32/V3.5.1"
cd "$PROJDIR"

rm -rf build output
mkdir -p build output

CFLAGS="-c --cpu Cortex-M3 --c99 -g -O2 --apcs=interwork"
CFLAGS="$CFLAGS -DSTM32F10X_HD -DUSE_STDPERIPH_DRIVER"
CFLAGS="$CFLAGS -DMEMS_20648 -DMEMS_WEARABLE_DEVICE -DMEMS_SECONDARY_DEVICE -DMEMS_AUGMENTED_SENSORS"
CFLAGS="$CFLAGS -I./CMSIS -I./FWlib/inc -I./Source/BSP -I./Source/APP -I./Source/DEBUG"
CFLAGS="$CFLAGS -I./FreeRTOS/inc -I./Source/MEMS -I./Source/TOOL"

echo "Compiling..."

# CMSIS
$ARMCC $CFLAGS -o build/system_stm32f10x.o CMSIS/system_stm32f10x.c
$ARMCC $CFLAGS -o build/core_cm3.o CMSIS/core_cm3.c
$ARMASM --cpu Cortex-M3 -g -o build/startup.o CMSIS/startup_stm32f10x_hd.s

# APP
for f in main protocol app app_uart_servo app_oled app_bat app_motion app_pid app_flash app_sbus app_mecanum app_rgb app_ackerman app_math app_fourwheel app_angle; do
    $ARMCC $CFLAGS -o build/${f}.o Source/APP/${f}.c
done

# BSP
for f in bsp bsp_beep bsp_flash bsp_timer bsp_usart bsp_wdg bsp_io_i2c bsp_motor bsp_key bsp_encoder bsp_pwmServo oled_fonts bsp_ssd1306 bsp_spi bsp_adc bsp_can bsp_rgb bsp_mpu9250 bsp_mpuiic; do
    $ARMCC $CFLAGS -o build/${f}.o Source/BSP/${f}.c
done

# FWlib
for f in misc stm32f10x_adc stm32f10x_bkp stm32f10x_can stm32f10x_cec stm32f10x_crc stm32f10x_dac stm32f10x_dbgmcu stm32f10x_dma stm32f10x_exti stm32f10x_flash stm32f10x_fsmc stm32f10x_gpio stm32f10x_i2c stm32f10x_iwdg stm32f10x_pwr stm32f10x_rcc stm32f10x_rtc stm32f10x_sdio stm32f10x_spi stm32f10x_tim stm32f10x_usart stm32f10x_wwdg; do
    $ARMCC $CFLAGS -o build/${f}.o FWlib/src/${f}.c
done

# DEBUG
$ARMCC $CFLAGS -o build/yb_debug.o Source/DEBUG/yb_debug.c

# FreeRTOS
for f in croutine heap_2 list port queue tasks timers; do
    $ARMCC $CFLAGS -o build/${f}.o FreeRTOS/src/${f}.c
done

# TOOL
$ARMCC $CFLAGS -o build/tool_pid.o Source/TOOL/tool_pid.c

# MEMS
for f in dmp3Default_20648 icm20948 inv_mems_augmented_sensors inv_mems_base_control inv_mems_base_driver inv_mems_data_converter inv_mems_drv_hook inv_mems_interface_mapping inv_mems_load_firmware inv_mems_mpu_fifo_control inv_mems_mpu_selftest inv_mems_secondary_transport inv_mems_slave_compass inv_mems_slave_pressure inv_mems_transport ml_math_func mlmath; do
    $ARMCC $CFLAGS -o build/${f}.o Source/MEMS/${f}.c
done

echo "Linking..."
$ARMLINK --cpu Cortex-M3 \
    --ro_base 0x08000000 --rw_base 0x20000000 \
    --first startup.o\(RESET\) \
    --map --list build/rosmaster.map \
    -o build/rosmaster.axf \
    build/startup.o build/system_stm32f10x.o build/core_cm3.o \
    build/main.o build/protocol.o build/app.o build/app_uart_servo.o build/app_oled.o \
    build/app_bat.o build/app_motion.o build/app_pid.o build/app_flash.o build/app_sbus.o \
    build/app_mecanum.o build/app_rgb.o build/app_ackerman.o build/app_math.o \
    build/app_fourwheel.o build/app_angle.o \
    build/bsp.o build/bsp_beep.o build/bsp_flash.o build/bsp_timer.o build/bsp_usart.o \
    build/bsp_wdg.o build/bsp_io_i2c.o build/bsp_motor.o build/bsp_key.o \
    build/bsp_encoder.o build/bsp_pwmServo.o build/oled_fonts.o build/bsp_ssd1306.o \
    build/bsp_spi.o build/bsp_adc.o build/bsp_can.o build/bsp_rgb.o \
    build/bsp_mpu9250.o build/bsp_mpuiic.o \
    build/misc.o build/stm32f10x_adc.o build/stm32f10x_bkp.o build/stm32f10x_can.o \
    build/stm32f10x_cec.o build/stm32f10x_crc.o build/stm32f10x_dac.o build/stm32f10x_dbgmcu.o \
    build/stm32f10x_dma.o build/stm32f10x_exti.o build/stm32f10x_flash.o build/stm32f10x_fsmc.o \
    build/stm32f10x_gpio.o build/stm32f10x_i2c.o build/stm32f10x_iwdg.o build/stm32f10x_pwr.o \
    build/stm32f10x_rcc.o build/stm32f10x_rtc.o build/stm32f10x_sdio.o build/stm32f10x_spi.o \
    build/stm32f10x_tim.o build/stm32f10x_usart.o build/stm32f10x_wwdg.o \
    build/yb_debug.o build/croutine.o build/heap_2.o build/list.o build/port.o \
    build/queue.o build/tasks.o build/timers.o build/tool_pid.o \
    build/dmp3Default_20648.o build/icm20948.o build/inv_mems_augmented_sensors.o \
    build/inv_mems_base_control.o build/inv_mems_base_driver.o build/inv_mems_data_converter.o \
    build/inv_mems_drv_hook.o build/inv_mems_interface_mapping.o build/inv_mems_load_firmware.o \
    build/inv_mems_mpu_fifo_control.o build/inv_mems_mpu_selftest.o build/inv_mems_secondary_transport.o \
    build/inv_mems_slave_compass.o build/inv_mems_slave_pressure.o build/inv_mems_transport.o \
    build/ml_math_func.o build/mlmath.o \
    2>&1 | tail -5

echo "Generating HEX..."
$FROMELF --i32combined --output=output/rosmaster.hex build/rosmaster.axf

echo ""
echo "BUILD SUCCESS!"
ls -la output/rosmaster.hex
