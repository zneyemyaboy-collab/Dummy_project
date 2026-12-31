@echo off
setlocal
chcp 65001 >nul
echo 正在读取 REF 失能状态。不会唤醒或使能。按 Esc 退出窗口。
"C:\Program Files\Python311\python.exe" -B -X utf8 "%~dp0ros2_ws\native_ref\motion_check_1231\pose\pose_read.py" --live
if errorlevel 1 (
  echo 只读检查未完成，请查看上方错误。
  pause
  exit /b 1
)
endlocal
