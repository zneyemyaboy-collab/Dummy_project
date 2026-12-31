@echo off
chcp 65001 >nul
setlocal
"C:\Program Files\Python311\python.exe" -X utf8 -B "%~dp0ros2_ws\idle_300\idle_guard_menu.py" wake
set "EXIT_CODE=%ERRORLEVEL%"
pause
endlocal & exit /b %EXIT_CODE%
