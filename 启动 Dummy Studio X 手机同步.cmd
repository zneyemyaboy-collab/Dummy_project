@echo off
setlocal
cd /d "%~dp0DummyStudioX" || exit /b 1
set "DSX_PY=%ProgramFiles%\Python311\python.exe"
if exist "%DSX_PY%" (
  "%DSX_PY%" -B -c "import numpy, websockets.asyncio.server" >nul 2>nul
  if not errorlevel 1 (
    powershell.exe -NoProfile -NonInteractive -Command "Start-Process -WindowStyle Hidden -FilePath $env:DSX_PY -WorkingDirectory (Get-Location).Path -ArgumentList '-B','-m','dummy_studio','--phone'"
    if not errorlevel 1 exit /b 0
  )
)
if exist "dist\Dummy Studio X\Dummy Studio X.exe" (
  start "" "dist\Dummy Studio X\Dummy Studio X.exe" --phone
  exit /b 0
)
py -3 -B -m dummy_studio --phone
if errorlevel 1 pause
