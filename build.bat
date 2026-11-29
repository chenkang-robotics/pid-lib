@echo off
chcp 65001 >nul
rem ============================================================
rem  pid-lib 本地编译脚本（Windows + MSVC，无需 vcvars）
rem  用法：双击本文件，或在本目录执行 build.bat
rem ============================================================

set "MSVC=D:\vs\VC\Tools\MSVC\14.44.35207"
set "SDK=D:\Windows Kits\10"
set "SDKVER=10.0.26100.0"

set "PATH=%MSVC%\bin\Hostx64\x64;%PATH%"
set "INCLUDE=%MSVC%\include;%SDK%\Include\%SDKVER%\ucrt;%SDK%\Include\%SDKVER%\um;%SDK%\Include\%SDKVER%\shared"
set "LIB=%MSVC%\lib\x64;%SDK%\Lib\%SDKVER%\ucrt\x64;%SDK%\Lib\%SDKVER%\um\x64"

cd /d "%~dp0"

if not exist build mkdir build

cl /nologo /utf-8 /W3 /O2 /std:c11 ^
  /Iinc ^
  src\pid.c examples\motor_sim.c ^
  /Fo:build\ ^
  /Fe:build\motor_sim.exe

if exist build\motor_sim.exe (
  echo.
  echo === BUILD OK ===
  echo.
  cd build
  motor_sim.exe
  cd ..
) else (
  echo.
  echo === BUILD FAILED ===
)

echo.
pause
