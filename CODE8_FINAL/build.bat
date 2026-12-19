@echo off
rem ============================================================
rem  LineCar CODE8_FINAL command-line build
rem  Output: Objects_SPD1218\LineCar_CODE8_FINAL.hex
rem ============================================================
setlocal
cd /d "%~dp0"
if not defined KEIL_BIN set "KEIL_BIN=%SystemDrive%\Keil_v5\ARM\ARMCC\bin"
if not exist "%KEIL_BIN%\armcc.exe" (
    echo Set KEIL_BIN to the ARM Compiler 5 bin directory.
    exit /b 1
)
set OUT=Objects_SPD1218
set CFLAGS=--cpu Cortex-M3 -c --c99 -O2 -DSTM32F10X_MD -I.\CMSIS -I.\App

if not exist %OUT% mkdir %OUT%

echo [1/3] compiling...
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\main.o App\main.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\car.o App\car.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\sensor_math.o App\sensor_math.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\follow_core.o App\follow_core.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\final_course.o App\final_course.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\race_profile.o App\race_profile.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\trace_buffer.o App\trace_buffer.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armcc" %CFLAGS% -o %OUT%\system.o CMSIS\system_stm32f10x.c
if not "%errorlevel%"=="0" goto fail
"%KEIL_BIN%\armasm" --cpu Cortex-M3 -o %OUT%\startup.o Startup\startup_stm32f10x_md.s
if not "%errorlevel%"=="0" goto fail

echo [2/3] linking...
"%KEIL_BIN%\armlink" --cpu Cortex-M3 --scatter .\LineCar.sct ^
  --entry Reset_Handler --summary_stderr ^
  %OUT%\startup.o %OUT%\system.o %OUT%\main.o %OUT%\car.o %OUT%\sensor_math.o %OUT%\follow_core.o %OUT%\final_course.o %OUT%\race_profile.o %OUT%\trace_buffer.o ^
  -o %OUT%\LineCar_CODE8_FINAL.axf --map --list %OUT%\LineCar_CODE8_FINAL.map
if not "%errorlevel%"=="0" goto fail

echo [3/3] generating hex...
"%KEIL_BIN%\fromelf" --i32combined --output %OUT%\LineCar_CODE8_FINAL.hex %OUT%\LineCar_CODE8_FINAL.axf
if not "%errorlevel%"=="0" goto fail

echo.
echo BUILD OK  -^>  %OUT%\LineCar_CODE8_FINAL.hex
goto end

:fail
echo.
echo BUILD FAILED
exit /b 1

:end
endlocal
exit /b 0
