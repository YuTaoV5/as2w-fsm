@echo off
setlocal
cd /d "%~dp0" || exit /b 2
python -X utf8 -B manage.py console
if errorlevel 1 pause
