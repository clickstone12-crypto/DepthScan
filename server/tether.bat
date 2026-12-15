@echo off
setlocal
cd /d "%~dp0"
rem USB cable mode: plug the iPhone into this laptop, then run this.
rem It forwards the phone's frames to the DepthScan server (e.g. stonewall).

if exist ".venv\Scripts\python.exe" goto :install
where py >nul 2>nul
if %errorlevel%==0 (
    set "PY=py -3"
) else (
    where python >nul 2>nul || goto :nopython
    set "PY=python"
)
%PY% -m venv .venv || goto :nopython

:install
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -q aiohttp || goto :fail
".venv\Scripts\python.exe" tether.py %*
pause
exit /b

:nopython
echo Couldn't find Python. Install Python 3.12 from https://www.python.org/downloads/
echo (tick "Add python.exe to PATH"), then run this again.
pause
exit /b 1

:fail
echo Installing aiohttp failed.
pause
exit /b 1
