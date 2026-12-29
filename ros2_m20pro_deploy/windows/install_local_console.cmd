@echo off
setlocal
set "DISTRO=Ubuntu"
if not "%~1"=="" set "DISTRO=%~1"
wsl.exe -d "%DISTRO%" --exec python3 -c "import numpy, yaml"
if errorlevel 1 (
  echo Check WSL Ubuntu and install python3-numpy and python3-yaml. See docs/QUICKSTART.md.
  pause
  exit /b 1
)
for %%A in (Console Record) do (
  if "%%A"=="Console" (
    powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0open_local_console.ps1" -Distro "%DISTRO%" -InstallShortcut
  ) else (
    powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0open_local_console.ps1" -Distro "%DISTRO%" -InstallShortcut -Record
  )
  if errorlevel 1 (
    pause
    exit /b 1
  )
)
echo M20 desktop shortcuts are ready.
exit /b 0
