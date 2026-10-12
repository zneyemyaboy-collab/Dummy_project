@echo off
chcp 65001 >nul
setlocal
set "ROOT=%~dp0"
set "STUDIO=%ROOT%1.Dummy V2任同学整理\1.Dummy V2任同学整理\3.Software\DummyStudio\DummyStudio.exe"
set "MONITOR=%ROOT%_archive\legacy_tools\DummyStudio\DummyStudio日志监控.py"
if not exist "%STUDIO%" (
  echo [错误] 找不到旧版 DummyStudio：%STUDIO%
  pause
  exit /b 1
)
if exist "%MONITOR%" start "DummyStudio 日志" py -3 "%MONITOR%"
tasklist /FI "IMAGENAME eq DummyStudio.exe" /NH | find /I "DummyStudio.exe" >nul
if errorlevel 1 start "DummyStudio" "%STUDIO%"
endlocal

