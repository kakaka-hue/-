@echo off
rem ===== RuView: firmware flash + Wi-Fi setup (run once) =====
rem Close Arduino Serial Monitor before running. Unplug the csi_tx ESP32 (not needed).
setlocal
set PY=C:\Users\Kazuya\AppData\Local\Python\bin\python.exe
set PORT=COM5
set SSID=HUMAX-2D9CB
set ROUTER=192.168.11.1
set FWURL=https://github.com/ruvnet/RuView/releases/download/v0.8.16-esp32/esp32-csi-node-firmware-4mb.tar.gz
cd /d "%~dp0"

echo [1/5] Installing tools (esptool, nvs-partition-gen, pyserial)...
"%PY%" -m pip install -q "esptool>=5" esp-idf-nvs-partition-gen pyserial || goto :err

echo [2/5] Downloading RuView firmware (4MB headless) and provision.py...
if not exist fw mkdir fw
curl -fL -o fw\fw.tar.gz "%FWURL%" || (echo Download failed. Open https://github.com/ruvnet/RuView/releases/tag/v0.8.16-esp32 , save esp32-csi-node-firmware-4mb.tar.gz as %~dp0fw\fw.tar.gz and run again.& goto :err)
tar -xzf fw\fw.tar.gz -C fw || goto :err
curl -fsSL -o provision.py https://raw.githubusercontent.com/ruvnet/RuView/HEAD/firmware/esp32-csi-node/provision.py || goto :err
curl -fsSL -o csi-udp-poke.py https://raw.githubusercontent.com/ruvnet/RuView/HEAD/scripts/csi-udp-poke.py || goto :err

rem files may be inside a subfolder of the archive
for /r fw %%F in (bootloader.bin) do set FWDIR=%%~dpF
if not defined FWDIR (echo bootloader.bin not found in archive. & dir /s /b fw & goto :err)
echo Firmware folder: %FWDIR%
dir /b "%FWDIR%"

echo [3/5] Flashing ESP32-S3 on %PORT%...
"%PY%" -m esptool --chip esp32s3 --port %PORT% --baud 460800 write-flash --flash-mode dio --flash-size keep ^
  0x0 "%FWDIR%bootloader.bin" ^
  0x8000 "%FWDIR%partition-table-4mb.bin" ^
  0xf000 "%FWDIR%ota_data_initial.bin" ^
  0x20000 "%FWDIR%esp32-csi-node-4mb.bin" || goto :err

echo [4/5] Finding this PC's IP address...
for /f %%I in ('"%PY%" -c "import socket;s=socket.socket(2,2);s.connect(('%ROUTER%',1));print(s.getsockname()[0])"') do set PCIP=%%I
echo PC IP: %PCIP%

echo [5/5] Writing Wi-Fi settings. Type the Wi-Fi password when asked.
"%PY%" provision.py --port %PORT% --ssid "%SSID%" --target-ip %PCIP% || goto :err

echo.
echo ===== DONE. Next: run ruview_run.bat =====
pause
exit /b 0

:err
echo.
echo ===== FAILED. Copy this window and send it to Claude. =====
pause
exit /b 1
