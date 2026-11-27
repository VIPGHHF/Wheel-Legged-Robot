@echo off
chcp 65001 >nul
title 轮足遥测
cd /d "%~dp0.."

set "PYEXE="
if exist "%USERPROFILE%\.workbuddy\binaries\python\versions\3.13.12\python.exe" set "PYEXE=%USERPROFILE%\.workbuddy\binaries\python\versions\3.13.12\python.exe"
if not defined PYEXE if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set "PYEXE=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
if not defined PYEXE if exist "%LOCALAPPDATA%\Programs\Python\Python311\python.exe" set "PYEXE=%LOCALAPPDATA%\Programs\Python\Python311\python.exe"
if not defined PYEXE if exist "C:\Python312\python.exe" set "PYEXE=C:\Python312\python.exe"

if not defined PYEXE (
    echo.
    echo 没找到可用的 Python。
    echo 请在 PowerShell 里执行下面这条命令安装，然后重新运行本脚本：
    echo.
    echo     winget install -e --id Python.Python.3.12
    echo.
    pause
    exit /b 1
)

echo 使用解释器: %PYEXE%
echo.
"%PYEXE%" tools\udp_monitor.py --plot
echo.
echo 采集结束。数据在 tools\telemetry.csv
pause
