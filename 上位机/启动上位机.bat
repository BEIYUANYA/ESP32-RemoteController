@echo off
cd /d %~dp0
if exist "..\.venv\Scripts\python.exe" (
    "..\.venv\Scripts\python.exe" esp_rc_panel.py
) else (
    python esp_rc_panel.py
)
if errorlevel 1 pause
