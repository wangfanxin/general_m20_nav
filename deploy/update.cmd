@echo off
setlocal
if not defined M20_DISTRO set "M20_DISTRO=Ubuntu"
pushd "%~dp0.."
wsl.exe --distribution %M20_DISTRO% --cd "%CD%" --exec python3 -u deploy/desktop/update.py %*
set "RESULT=%ERRORLEVEL%"
popd
if not "%RESULT%"=="0" echo Deployment failed. See doc/troubleshooting.md.
if "%~1"=="" pause
exit /b %RESULT%
