@echo off
rem 无硬件演示：内置模拟固件，界面与协议行为与真机一致
setlocal
cd /d "%~dp0"
where python >nul 2>nul
if errorlevel 1 (
    echo [错误] 找不到 python，请安装 Python 3.10+ 并加入 PATH
    pause
    exit /b 1
)
python gimbal_gui.py --simulate
if errorlevel 1 pause
endlocal
