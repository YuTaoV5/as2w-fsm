@echo off
setlocal
cd /d "%~dp0"
python -B verify.py --negative
set "result=%ERRORLEVEL%"
echo.
echo OFFLINE ONLY - HARDWARE HOLD - exit %result%
pause
exit /b %result%
