@echo off
cd /d "%~dp0"
py -3 nano.py --port COM12 lte -n 30
pause
