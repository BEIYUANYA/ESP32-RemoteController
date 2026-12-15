@echo off
title ESP32-S3 遥控器 · 首次配置向导
cd /d "%~dp0"
where python >nul 2>nul
if %errorlevel%==0 (
    python "首次配置向导.py" %*
) else (
    py -3 "首次配置向导.py" %*
)
echo.
pause