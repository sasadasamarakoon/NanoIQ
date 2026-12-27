@echo off
cd /d "%~dp0"
py -3 monitor.py --port COM12
pause
