@echo off
setlocal
chcp 65001 >nul
echo 驱动台架记录分析，仅从本地文件读取，不打开硬件。
"C:\Program Files\Python311\python.exe" -B -X utf8 "%~dp0ros2_ws\native_ref\motion_check_1231\drive_bench\review_bench.py"
set "RET=%ERRORLEVEL%"
if not defined REF_OFFLINE_CHECK pause
endlocal & exit /b %RET%
