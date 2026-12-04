@echo off
cd /d "%~dp0"
echo ============================================
echo  Cardputer Kit: proshivka napryamuyu
echo ============================================
echo.
echo VNIMANIE: vsya pamyat' budet sterta (M5 Launcher, C4 i dr. udalyatsya).
echo.
echo SHAG 1. Rezhim zagruzki: vyklyuchi, zazhmi G0 (knopka sboku), vklyuchi, otpusti G0, vstav USB.
echo Ekran ostanetsya chernym - eto normalno.
pause
call build.bat nopause
if not exist cardputer_kit_full.bin goto fail
set ESPTOOL=%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py
echo.
echo --- Polnoe stiranie pamyati ---
py "%ESPTOOL%" --chip esp32s3 erase_flash
if errorlevel 1 goto fail
echo.
echo SHAG 2. Snova rezhim zagruzki: vyt'ani USB, zazhmi G0, vstav USB (G0 derzhi).
pause
echo.
echo --- Proshivka Kit (polnyj obraz s 0x0) ---
py "%ESPTOOL%" --chip esp32s3 --after hard_reset write_flash 0x0 cardputer_kit_full.bin
if errorlevel 1 goto fail
echo.
echo GOTOVO. Vyt'ani USB i vklyuchi ustrojstvo. Dolzhen poyavitsya CARDPUTER KIT.
pause
exit /b 0
:fail
echo.
echo OSHIBKA. Otprav mne ves' tekst iz etogo okna.
pause
exit /b 1
