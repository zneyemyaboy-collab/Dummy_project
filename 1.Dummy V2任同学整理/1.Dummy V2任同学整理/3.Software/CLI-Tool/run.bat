@echo off
setlocal
title Dummy Robot CLI

where python >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python was not found in PATH.
    echo Install Python 3 and run this launcher again.
    pause
    exit /b 1
)

python "%~dp0j6_apply_runtime_safety.py"
if errorlevel 1 (
    echo.
    echo [ERROR] Failed to apply the J6 runtime safety settings.
    pause
    exit /b 1
)

python "%~dp0run_shell.py" %*
if errorlevel 1 (
    echo.
    echo [ERROR] Dummy Robot CLI exited with an error.
    pause
)
