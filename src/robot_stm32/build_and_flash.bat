@echo off
chcp 65001 >nul
echo ========================================
echo   阿克曼固件 编译 + 烧录
echo   参数: 轮距215mm 轴距360mm 轮径106mm
echo   M1=左后轮 M2=右后轮 S1=前轮舵机
echo ========================================
echo.

set KEIL_UV4=D:\ProgramData\Keil_v5\UV4\UV4.exe
set PROJECT=D:\Workspace\robot_stm32\V3.5.1\rosmaster.uvprojx
set HEX=D:\Workspace\robot_stm32\V3.5.1\output\rosmaster.hex

echo.
echo 当前修改摘要:
echo   app_ackerman.h: AKM_WIDTH=215.0  AKM_LENGTH=360.0  AKM_CIRCLE_MM=333.0
echo   app_motion.c:  g_car_type = CAR_ACKERMAN (默认阿克曼车型)
echo   app_ackerman.c: Motion_Set_Speed(m1=左, m2=右, 0, 0)  (M1左后 M2右后)
echo.

echo [1/2] 编译中...
"%KEIL_UV4%" -b "%PROJECT%" -j0 -o build_log.txt
if %ERRORLEVEL% NEQ 0 (
    echo 编译失败！查看 build_log.txt
    pause
    exit /b 1
)
echo 编译成功！

echo.
echo [2/2] 烧录中 (OpenOCD)...
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program %HEX% verify reset exit"
if %ERRORLEVEL% NEQ 0 (
    echo 烧录失败！检查 ST-Link 接线
    pause
    exit /b 1
)
echo.
echo ========================================
echo   烧录完成！阿克曼固件已写入 STM32
echo   S1舵机默认90度，M1/M2后驱就绪
echo ========================================
pause
