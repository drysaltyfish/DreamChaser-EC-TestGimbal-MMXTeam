@echo off
rem 双击启动云台调试 GUI（默认 COM7 / 115200）。可在命令行追加参数，如 --port COM5
setlocal
cd /d "%~dp0"
where python >nul 2>nul
if errorlevel 1 (
    echo [错误] 找不到 python，请安装 Python 3.10+ 并加入 PATH
    pause
    exit /b 1
)
python gimbal_gui.py --port COM7 %*
if errorlevel 1 pause
endlocal
