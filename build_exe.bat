@echo off
rem HRT Performance Map Switch Patcher - build a single Windows exe
cd /d "%~dp0"
python -c "import PyInstaller" 2>nul || (echo PyInstaller missing. Install it with: python -m pip install pyinstaller tkinterdnd2 & pause & goto :eof)
python -m PyInstaller --noconfirm MapSwitch_Patcher.spec
if exist "dist\MapSwitch_Patcher.exe" (echo DONE: dist\MapSwitch_Patcher.exe) else (echo BUILD FAILED - see the output above)
pause
