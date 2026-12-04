@echo off
rem Local build of Cardputer Kit. Needs only Python 3 (python.org, tick "Add to PATH").
cd /d "%~dp0"

py -m pip install --user --upgrade platformio
if errorlevel 1 goto fail

py -m platformio run
if errorlevel 1 goto fail

copy /y ".pio\build\cardputer\firmware.bin" "cardputer_kit.bin" >nul

rem Full image for flashing from scratch at 0x0 (bootloader + partitions + app)
set ESPTOOL=%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py
set BOOTAPP0=%USERPROFILE%\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin
set BOOTLOADER=.pio\build\cardputer\bootloader.bin
if exist "boot\bootloader_kit.bin" set BOOTLOADER=boot\bootloader_kit.bin
if not exist "boot\bootloader_kit.bin" echo [!] boot\bootloader_kit.bin not found: launcher for other .bin files will be unavailable.
py "%ESPTOOL%" --chip esp32s3 merge_bin -o cardputer_kit_full.bin --flash_size 8MB 0x0 "%BOOTLOADER%" 0x8000 ".pio\build\cardputer\partitions.bin" 0xe000 "%BOOTAPP0%" 0x10000 ".pio\build\cardputer\firmware.bin"
if errorlevel 1 echo [!] Full image failed, but cardputer_kit.bin is ready.

echo.
echo Done:
echo   cardputer_kit.bin       - Kit app only
echo   cardputer_kit_full.bin  - full image, flash at 0x0 with erase
if /i not "%~1"=="nopause" pause
exit /b 0

:fail
echo.
echo Build failed. Copy the error text above and send it to me.
if /i not "%~1"=="nopause" pause
exit /b 1
