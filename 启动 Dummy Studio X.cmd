@echo off
setlocal
cd /d "%~dp0DummyStudioX" || exit /b 1
if exist "%ProgramFiles%\Python311\pythonw.exe" (
  "%ProgramFiles%\Python311\python.exe" -B -c "import numpy" >nul 2>nul
  if not errorlevel 1 (
    start "" "%ProgramFiles%\Python311\pythonw.exe" -B -m dummy_studio
    exit /b 0
  )
)
if exist "dist\Dummy Studio X\Dummy Studio X.exe" (
  start "" "dist\Dummy Studio X\Dummy Studio X.exe"
  exit /b 0
)
py -3 -B -m dummy_studio
if errorlevel 1 pause
