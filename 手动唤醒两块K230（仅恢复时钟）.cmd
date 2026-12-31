@echo off
setlocal
chcp 65001 >nul
pushd "%~dp0K230_Dummy_USB" || exit /b 1
".venv-workbench\Scripts\python.exe" -X utf8 -B -m tools.imitation.camera_power wake
set "res=%errorlevel%"
popd
pause
exit /b %res%
