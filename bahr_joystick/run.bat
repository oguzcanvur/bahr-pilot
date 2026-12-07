@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\pythonw.exe" (
    echo Önce kurulum.bat dosyasını çalıştır.
    pause
    exit /b 1
)
rem Ek ayarlar aynen geçer, örnek:  run.bat --host 192.168.3.14   ya da   run.bat --map tk
start "" ".venv\Scripts\pythonw.exe" "pc\joystick_gui.py" %*
