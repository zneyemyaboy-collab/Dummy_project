@echo off
chcp 65001 >nul
setlocal
set "PROJECT=%~dp0K230_Dummy_USB"
pushd "%PROJECT%"
mingw32-make CC=gcc PYTHON=python test
set "TEST_EXIT_CODE=%ERRORLEVEL%"
popd
echo.
if "%TEST_EXIT_CODE%"=="0" (
  echo [通过] 当前工程全部离线测试通过。
) else (
  echo [失败] 离线测试失败，代码=%TEST_EXIT_CODE%。
)
pause
exit /b %TEST_EXIT_CODE%

