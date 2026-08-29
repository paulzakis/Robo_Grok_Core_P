@echo off
setlocal
set OCD=C:\Users\karl6\AppData\Local\VisualGDB\EmbeddedDebugPackages\com.sysprogs.arm.openocd\bin\openocd.exe
set SCRIPTS=C:/Users/karl6/AppData/Local/VisualGDB/EmbeddedDebugPackages/com.sysprogs.arm.openocd/share/openocd/scripts
set ELFDIR=%~dp0_buildcheck
set ELFDIR=%ELFDIR:\=/%

echo ==== FLASH H743 CONTROL (SN 4) ====
"%OCD%" -s "%SCRIPTS%" -f interface/stlink.cfg -c "adapter serial 4" -c "transport select swd" -f target/stm32h7x.cfg -c "program %ELFDIR%/H743.elf verify reset exit"
if errorlevel 1 exit /b 1

echo ==== FLASH F407 MONITOR (SN E1007200D0D2139393740544) ====
"%OCD%" -s "%SCRIPTS%" -f interface/stlink.cfg -c "adapter serial E1007200D0D2139393740544" -c "transport select swd" -f target/stm32f4x.cfg -c "program %ELFDIR%/F407.elf verify reset exit"
if errorlevel 1 exit /b 1

echo BOTH FLASHED OK
exit /b 0
