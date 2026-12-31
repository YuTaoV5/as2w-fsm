@echo off
setlocal
cd /d "%~dp0" || exit /b 2
title AS2-W SDK - glide_r2 - HARDWARE
chcp 65001 >nul
python -X utf8 -B -u workstation/field.py glide_r2 start
set result=%errorlevel%
if not "%result%"=="0" echo No automatic retry. Confirm session state on site.
pause
exit /b %result%
