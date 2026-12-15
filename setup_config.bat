@echo off
rem ESP32-S3 Remote Controller - first run config wizard
cd /d "%~dp0"
where python >nul 2>nul
if %errorlevel%==0 (
    python setup_config.py %*
) else (
    py -3 setup_config.py %*
)
echo.
pause
