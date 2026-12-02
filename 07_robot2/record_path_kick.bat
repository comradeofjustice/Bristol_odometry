@echo off
rem Receives Path_Reproduction_Robot2_Kick runs over Wi-Fi (Robot2ya); files logs\path_robot2kick_t*.csv
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0log_wifi_path.ps1" -Prefix path_robot2kick
pause
