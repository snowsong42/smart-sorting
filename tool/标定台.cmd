@echo off
cd /d "%~dp0"
python -B coord_gui.py
if errorlevel 1 pause
