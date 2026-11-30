@echo off
rem ===== RuView: start live view =====
rem Opens a second window that pokes the ESP32 with UDP (needed because the HUMAX
rem router answers ping at 802.11b rates, which give no CSI), then the live viewer.
setlocal
set PY=C:\Users\Kazuya\AppData\Local\Python\bin\python.exe
set ESPIP=192.168.11.19
cd /d "%~dp0"

start "CSI poke (keep open)" "%PY%" csi-udp-poke.py %ESPIP% --hz 50 --seconds 3600

where npx >nul 2>nul || (echo Node.js is not installed. Install the LTS version from https://nodejs.org and run this again.& pause & exit /b 1)
npx -y @ruvnet/ruview@0.9.1 esp32 --watch
pause
