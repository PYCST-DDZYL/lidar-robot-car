@echo off
rem LiDAR top view. First run creates pc\.venv and installs the packages there.
rem Extra arguments are passed on, e.g.:  run.bat --host 10.0.0.42
cd /d "%~dp0"
if not exist .venv\Scripts\python.exe (
  echo First run: setting up Python packages in %~dp0.venv ...
  python -m venv .venv || goto :nopython
  .venv\Scripts\python.exe -m pip install -q -r requirements.txt || goto :fail
)
.venv\Scripts\python.exe lidar_view.py %*
if errorlevel 1 pause
exit /b
:nopython
echo Python was not found. Install Python 3 and tick "Add python.exe to PATH".
pause
exit /b 1
:fail
echo Package install failed. Check the internet connection and run again.
rmdir /s /q .venv
pause
exit /b 1
