@echo off
setlocal
set OCD=C:\Users\karl6\AppData\Local\VisualGDB\EmbeddedDebugPackages\com.sysprogs.arm.openocd\bin\openocd.exe
set SCRIPTS=C:/Users/karl6/AppData/Local/VisualGDB/EmbeddedDebugPackages/com.sysprogs.arm.openocd/share/openocd/scripts
set ELFDIR=%~dp0_buildcheck
set ELFDIR=%ELFDIR:\=/%

echo ==== FLASH H743 (SN 4) ====
"%OCD%" -s "%SCRIPTS%" -f interface/stlink.cfg -c "adapter serial 4" -c "transport select swd" -f target/stm32h7x.cfg -c "program %ELFDIR%/H743.elf verify reset exit"
if errorlevel 1 exit /b 1

echo H743 FLASHED OK
exit /b 0
