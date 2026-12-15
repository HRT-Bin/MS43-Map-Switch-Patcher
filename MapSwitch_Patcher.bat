@echo off
rem HRT Performance Map Switch Patcher - start from source
cd /d "%~dp0"
where py >nul 2>nul && (py patcher_gui.py & goto :eof)
where python >nul 2>nul && (python patcher_gui.py & goto :eof)
echo Python not found. Please install Python 3.11 or newer from python.org (tick "Add to PATH").
pause
