@echo off
title Power Monitor
pip install pyserial
python "%~dp0power_monitor.py"
pause
