@echo off
chcp 65001 >nul
cd /d "%~dp0K230_Dummy_USB"
echo 请先关闭 miniterm 和 CanMV 串口监视器，确保 COM11 未被占用。
echo.
py tools\calibration\capture_client.py --port COM11
echo.
pause
