@echo off
pushd "%~dp0"
for /d %%A in ("1.Dummy V2*") do for /d %%B in ("%%~fA\1.Dummy V2*") do call "%%~fB\3.Software\CLI-Tool\run.bat" %*
set "CLI_EXIT_CODE=%ERRORLEVEL%"
popd
exit /b %CLI_EXIT_CODE%
