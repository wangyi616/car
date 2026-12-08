@echo off
chcp 65001 >nul
python "%~dp0car_gui.py"
if errorlevel 1 pause
