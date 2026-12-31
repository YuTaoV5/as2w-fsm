@echo off
setlocal
cd /d "%~dp0" || exit /b 2
python -X utf8 -B manage.py console --orin
if errorlevel 1 pause
