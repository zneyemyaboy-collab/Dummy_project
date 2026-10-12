@echo off
chcp 65001 >nul
cd /d "%~dp0K230_Dummy_USB"
echo 请先把硬质标定板固定在最终抓取平面，并保持相机和标定板完全不动。
echo 拍摄前先让机械臂、夹爪和指针完全退出画面。
echo 必须让整张标定板位于画面中央；至少 8 个码完整可见，建议看到 15～30 个码。
echo 标定板建议占画面宽度的 60%%～85%%，不能只露出边缘，也不能被遮挡。
echo 请关闭 miniterm 和 dummy_cli，确保 COM11 未被占用。
echo 本次自动采集 5 张固定标定板照片，不会控制机械臂或夹爪。
echo.
py tools\calibration\capture_client.py --port COM11 --label eye_to_hand --count 5 --output calibration_data\eye_to_hand\camera --fixed-board
echo.
pause
