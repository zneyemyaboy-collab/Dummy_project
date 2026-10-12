@echo off
chcp 65001 >nul
setlocal
set "PROJECT=%~dp0K230_Dummy_USB"
if not exist "%PROJECT%\tools\upload_canmv_files.py" (
  echo [错误] 找不到上传脚本：%PROJECT%\tools\upload_canmv_files.py
  pause
  exit /b 1
)
pushd "%PROJECT%"
py tools\upload_canmv_files.py --port COM11
set "UPLOAD_EXIT_CODE=%ERRORLEVEL%"
popd
echo.
if "%UPLOAD_EXIT_CODE%"=="0" (
  echo [完成] K230 Python 文件上传成功。
) else (
  echo [错误] 上传失败，代码=%UPLOAD_EXIT_CODE%。请确认 COM11 未被其他工具占用。
)
pause
exit /b %UPLOAD_EXIT_CODE%

