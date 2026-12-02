@echo off
rem Double-click: receives Path_Reproduction_Robot2 runs over Wi-Fi (Robot2ya) and saves one CSV per run in logs\
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0log_wifi_path.ps1"
pause
