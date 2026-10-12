@echo off
chcp 65001 >nul
setlocal EnableDelayedExpansion
set "ROOT=%~dp0"
for /d %%A in ("%ROOT%1.Dummy V2*") do (
  for /d %%B in ("%%~fA\1.Dummy V2*") do (
    if exist "%%~fB\3.Software\CLI-Tool\run.bat" (
      call "%%~fB\3.Software\CLI-Tool\run.bat" %*
      set "CLI_EXIT_CODE=!ERRORLEVEL!"
      exit /b !CLI_EXIT_CODE!
    )
  )
)
echo [错误] 找不到旧版官方 CLI-Tool。
pause
exit /b 1

