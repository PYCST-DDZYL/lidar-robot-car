@echo off
rem Live room map. Double-click, then open the printed address on the phone.
rem Extra arguments are passed on, e.g.:  start.bat --replay recordings\20261221-160418 --speed 5
cd /d "%~dp0"
set PY=python
python -c "import numpy, PIL" >nul 2>nul && goto :run
if not exist .venv\Scripts\python.exe (
  echo First run: setting up Python packages in %~dp0.venv ...
  python -m venv .venv || goto :nopython
  .venv\Scripts\python.exe -m pip install -q -r requirements.txt || goto :fail
)
set PY=.venv\Scripts\python.exe
:run
%PY% live_map.py --open %*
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
