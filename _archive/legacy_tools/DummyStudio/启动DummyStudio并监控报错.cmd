@echo off
setlocal
set "ROOT=%~dp0"
set "STUDIO=%ROOT%1.Dummy V2任同学整理\1.Dummy V2任同学整理\3.Software\DummyStudio\DummyStudio.exe"

if not exist "%STUDIO%" (
  echo 找不到 DummyStudio：%STUDIO%
  pause
  exit /b 1
)

start "" "C:\Windows\py.exe" -3 "%ROOT%DummyStudio日志监控.py"

tasklist /FI "IMAGENAME eq DummyStudio.exe" /NH | find /I "DummyStudio.exe" >nul
if errorlevel 1 start "DummyStudio" "%STUDIO%"
endlocal
