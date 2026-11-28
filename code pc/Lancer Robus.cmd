@echo off
cd /d "%~dp0"
python Controle_Inventaire.py
if errorlevel 1 pause
