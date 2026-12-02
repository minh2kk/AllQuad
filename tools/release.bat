@echo off
rem AllQuad: build everything and sync web page, firmware\ and pages\ (see docs\BUILD.md)
rem   release.bat                     all boards
rem   release.bat -e esp32s3_n16r8    one board
rem   release.bat --no-build          only resync web + pages
cd /d "%~dp0\.."
set PYTHONUTF8=1
set PYTHONIOENCODING=utf-8
set PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe
if not exist "%PY%" set PY=python
"%PY%" tools\release.py %*
echo.
pause
