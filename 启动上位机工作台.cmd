@echo off
chcp 65001 >nul
setlocal
rem 用法：双击 = 连接 COM11；也可带参数，例如  启动上位机工作台.cmd --sim
set "PROJECT=%~dp0K230_Dummy_USB"
set "PY=%PROJECT%\.venv-workbench\Scripts\python.exe"
if not exist "%PY%" (
  echo [信息] 首次运行：创建 .venv-workbench 并安装 viser 等依赖...
  py -3.11 -m venv --system-site-packages "%PROJECT%\.venv-workbench"
  "%PY%" -m pip install -r "%PROJECT%\requirements-workbench.txt"
)
if not exist "%PY%" (
  echo [错误] 虚拟环境创建失败，请确认已安装 Python 3.11
  pause
  exit /b 1
)
pushd "%PROJECT%"
if "%~1"=="" (
  "%PY%" -m workbench --port COM11
) else (
  "%PY%" -m workbench %*
)
set "CODE=%ERRORLEVEL%"
popd
if not "%CODE%"=="0" (
  echo.
  echo [错误] 工作台退出，代码=%CODE%
  pause
)
exit /b %CODE%
