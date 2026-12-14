@echo off
REM =====================================================================
REM  NEC IR -> Relay simulator (host PC, mingw64 gcc)
REM  Compiles the REAL source/bsp_ir.c + source/bsp_relay.c against a
REM  mock HAL (sim/main.h) and runs the test harness.
REM =====================================================================
setlocal
set "GCC=C:\mingw64\bin\gcc.exe"
cd /d "%~dp0\.."

if not exist "%GCC%" (
    echo [ERROR] mingw gcc not found at: %GCC%
    echo         install mingw-w64 or fix the GCC path in this script.
    exit /b 1
)

echo [1/2] building sim_test.exe ...
"%GCC%" -std=c99 -Wall -Wextra -O2 -include sim/main.h -D__MAIN_H__ -Isim -Isource ^
  sim/sim_hal.c sim/sim_main.c source/bsp_ir.c source/bsp_relay.c ^
  -o sim/sim_test.exe
if errorlevel 1 (
    echo [ERROR] build failed.
    exit /b 1
)

echo [2/2] running ...
echo ------------------------------------------------------------
sim\sim_test.exe
set "RC=%errorlevel%"
echo ------------------------------------------------------------
echo exit_code=%RC%  (0 = all tests passed)
endlocal & exit /b %RC%
