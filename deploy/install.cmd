@echo off
setlocal
if not defined M20_DISTRO set "M20_DISTRO=Ubuntu"
pushd "%~dp0.."
wsl.exe --distribution %M20_DISTRO% --cd "%CD%" --exec bash deploy/desktop/install.sh
if not "%ERRORLEVEL%"=="0" goto failed
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0windows\open_local_console.ps1" -Distro "%M20_DISTRO%" -InstallShortcut
if not "%ERRORLEVEL%"=="0" goto failed
popd
echo M20 console installed. Open the M20 shortcut on your desktop.
exit /b 0
:failed
popd
echo Install failed. See doc/deployment.md.
pause
exit /b 1
