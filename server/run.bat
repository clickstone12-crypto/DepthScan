@echo off
setlocal
cd /d "%~dp0"

if exist ".venv\Scripts\python.exe" goto :install

where py >nul 2>nul
if %errorlevel%==0 (
    set "PY=py -3"
) else (
    where python >nul 2>nul || goto :nopython
    set "PY=python"
)
echo Setting up a Python environment (first run only, takes a minute)...
%PY% -m venv .venv || goto :nopython

:install
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -q -r requirements.txt || goto :fail
".venv\Scripts\python.exe" server.py
pause
exit /b

:nopython
echo.
echo Couldn't find Python. Install Python 3.12 from https://www.python.org/downloads/
echo (tick "Add python.exe to PATH" in the installer), then run this again.
pause
exit /b 1

:fail
echo.
echo Installing the packages failed. Open3D needs Python 3.10 to 3.14, 64-bit.
echo Delete the .venv folder and run this again after fixing Python.
pause
exit /b 1
