@echo off
python "%~dp0field_kit.py" %*
if errorlevel 1 pause
