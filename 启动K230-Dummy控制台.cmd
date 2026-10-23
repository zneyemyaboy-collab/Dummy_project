@echo off
chcp 65001 >nul
setlocal
set "PROJECT=%~dp0K230_Dummy_USB"
if not exist "%PROJECT%\dummy_cli.py" (
  echo [错误] 找不到当前控制工程：%PROJECT%
  pause
  exit /b 1
)
pushd "%PROJECT%"
py dummy_cli.py COM11
set "CLI_EXIT_CODE=%ERRORLEVEL%"
popd
if not "%CLI_EXIT_CODE%"=="0" (
  echo.
  echo [错误] 控制台退出，代码=%CLI_EXIT_CODE%
  pause
)
exit /b %CLI_EXIT_CODE%

