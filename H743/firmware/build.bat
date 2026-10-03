@echo off
setlocal
set GCC=C:\SysGCC\arm-eabi\bin\arm-none-eabi-gcc.exe
set OBJCOPY=C:\SysGCC\arm-eabi\bin\arm-none-eabi-objcopy.exe
set SIZE=C:\SysGCC\arm-eabi\bin\arm-none-eabi-size.exe
set ROOT=%~dp0
cd /d "%ROOT%"
if not exist _buildcheck mkdir _buildcheck

echo ==== H743 ====
set CFLAGS=-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -Wall -Wextra -Werror=implicit-function-declaration -g -O0 -DSTM32H743xx -DSTM32H743VG -DHSE_VALUE=8000000 -DARM_MATH_CM7 -DDEBUG=1 -I. -Itinyusb/src -Ibsp/cmsis/Include -Ibsp/stm32h743/Include
%GCC% %CFLAGS% -c Main.c -o _buildcheck/Main_h.o || exit /b 1
%GCC% %CFLAGS% -c Taskmanager.c -o _buildcheck/Taskmanager_h.o || exit /b 1
%GCC% %CFLAGS% -c PinOut.c -o _buildcheck/PinOut_h.o || exit /b 1
%GCC% %CFLAGS% -c adc.c -o _buildcheck/adc_h.o || exit /b 1
%GCC% %CFLAGS% -c adc_table.c -o _buildcheck/adc_table_h.o || exit /b 1
%GCC% %CFLAGS% -c Serial.c -o _buildcheck/Serial_h.o || exit /b 1
%GCC% %CFLAGS% -c parser.c -o _buildcheck/parser_h.o || exit /b 1
%GCC% %CFLAGS% -c gcode.c -o _buildcheck/gcode_h.o || exit /b 1
%GCC% %CFLAGS% -c mcode.c -o _buildcheck/mcode_h.o || exit /b 1
%GCC% %CFLAGS% -c soap.c -o _buildcheck/soap_h.o || exit /b 1
%GCC% %CFLAGS% -c motorDrivers.c -o _buildcheck/motorDrivers_h.o || exit /b 1
%GCC% %CFLAGS% -c canbus.c -o _buildcheck/canbus_h.o || exit /b 1
%GCC% %CFLAGS% -c kinematics.c -o _buildcheck/kinematics_h.o || exit /b 1
%GCC% %CFLAGS% -c usb_otg_cdc.c -o _buildcheck/usb_otg_cdc_h.o || exit /b 1
%GCC% %CFLAGS% -c usb_descriptors.c -o _buildcheck/usb_descriptors_h.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/tusb.c -o _buildcheck/tusb_h.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/common/tusb_fifo.c -o _buildcheck/tusb_fifo_h.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/device/usbd.c -o _buildcheck/usbd_h.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/device/usbd_control.c -o _buildcheck/usbd_control_h.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/class/cdc/cdc_device.c -o _buildcheck/cdc_device_h.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c -o _buildcheck/dcd_dwc2_h.o || exit /b 1
%GCC% %CFLAGS% -c display.c -o _buildcheck/display_h.o || exit /b 1
%GCC% %CFLAGS% -c displayList.c -o _buildcheck/displayList_h.o || exit /b 1
%GCC% %CFLAGS% -c lcdspi.c -o _buildcheck/lcdspi_h.o || exit /b 1
%GCC% %CFLAGS% -c st7789.c -o _buildcheck/st7789_h.o || exit /b 1
%GCC% %CFLAGS% -c gui.c -o _buildcheck/gui_h.o || exit /b 1
%GCC% %CFLAGS% -c colortables.c -o _buildcheck/colortables_h.o || exit /b 1
%GCC% %CFLAGS% -c font16.c -o _buildcheck/font16_h.o || exit /b 1
%GCC% %CFLAGS% -c sysmem.c -o _buildcheck/sysmem_h.o || exit /b 1
%GCC% %CFLAGS% -c dfu_boot.c -o _buildcheck/dfu_boot_h.o || exit /b 1
%GCC% %CFLAGS% -c bsp/stm32h743/startup_stm32h743xx.c -o _buildcheck/startup_h743.o || exit /b 1
%GCC% %CFLAGS% -c bsp/stm32h743/system_stm32h743.c -o _buildcheck/system_h743.o || exit /b 1
%GCC% -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard --specs=nano.specs --specs=nosys.specs -u _printf_float -T bsp/stm32h743/STM32H743VG_flash.lds -Wl,--gc-sections -Wl,-Map=_buildcheck/H743.map _buildcheck/Main_h.o _buildcheck/Taskmanager_h.o _buildcheck/PinOut_h.o _buildcheck/adc_h.o _buildcheck/adc_table_h.o _buildcheck/Serial_h.o _buildcheck/parser_h.o _buildcheck/gcode_h.o _buildcheck/mcode_h.o _buildcheck/soap_h.o _buildcheck/motorDrivers_h.o _buildcheck/canbus_h.o _buildcheck/kinematics_h.o _buildcheck/usb_otg_cdc_h.o _buildcheck/usb_descriptors_h.o _buildcheck/tusb_h.o _buildcheck/tusb_fifo_h.o _buildcheck/usbd_h.o _buildcheck/usbd_control_h.o _buildcheck/cdc_device_h.o _buildcheck/dcd_dwc2_h.o _buildcheck/display_h.o _buildcheck/displayList_h.o _buildcheck/lcdspi_h.o _buildcheck/st7789_h.o _buildcheck/gui_h.o _buildcheck/colortables_h.o _buildcheck/font16_h.o _buildcheck/sysmem_h.o _buildcheck/dfu_boot_h.o _buildcheck/startup_h743.o _buildcheck/system_h743.o -lm -o _buildcheck/H743.elf || exit /b 1
%OBJCOPY% -O binary _buildcheck/H743.elf _buildcheck/H743.bin || exit /b 1
%SIZE% _buildcheck/H743.elf
echo H743 CONTROL BUILD OK

echo ==== F407 MONITOR ====
set CFLAGS=-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -Wall -Wextra -Werror=implicit-function-declaration -g -O0 -DSTM32F407xx -DSTM32F407VG -DHSE_VALUE=8000000 -DARM_MATH_CM4 -DDEBUG=1 -DMOTION_ROLE=1 -I. -Itinyusb/src -Ibsp/cmsis/Include -Ibsp/stm32f407/Include
%GCC% %CFLAGS% -c Main.c -o _buildcheck/Main.o || exit /b 1
%GCC% %CFLAGS% -c Taskmanager.c -o _buildcheck/Taskmanager.o || exit /b 1
%GCC% %CFLAGS% -c PinOut.c -o _buildcheck/PinOut.o || exit /b 1
%GCC% %CFLAGS% -c adc.c -o _buildcheck/adc.o || exit /b 1
%GCC% %CFLAGS% -c adc_table.c -o _buildcheck/adc_table.o || exit /b 1
%GCC% %CFLAGS% -c Serial.c -o _buildcheck/Serial.o || exit /b 1
%GCC% %CFLAGS% -c parser.c -o _buildcheck/parser.o || exit /b 1
%GCC% %CFLAGS% -c gcode.c -o _buildcheck/gcode.o || exit /b 1
%GCC% %CFLAGS% -c mcode.c -o _buildcheck/mcode.o || exit /b 1
%GCC% %CFLAGS% -c soap.c -o _buildcheck/soap.o || exit /b 1
%GCC% %CFLAGS% -c motorDrivers.c -o _buildcheck/motorDrivers.o || exit /b 1
%GCC% %CFLAGS% -c canbus.c -o _buildcheck/canbus.o || exit /b 1
%GCC% %CFLAGS% -c kinematics.c -o _buildcheck/kinematics.o || exit /b 1
%GCC% %CFLAGS% -c usb_otg_cdc.c -o _buildcheck/usb_otg_cdc.o || exit /b 1
%GCC% %CFLAGS% -c usb_descriptors.c -o _buildcheck/usb_descriptors.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/tusb.c -o _buildcheck/tusb.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/common/tusb_fifo.c -o _buildcheck/tusb_fifo.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/device/usbd.c -o _buildcheck/usbd.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/device/usbd_control.c -o _buildcheck/usbd_control.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/class/cdc/cdc_device.c -o _buildcheck/cdc_device.o || exit /b 1
%GCC% %CFLAGS% -c tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c -o _buildcheck/dcd_dwc2.o || exit /b 1
%GCC% %CFLAGS% -c display.c -o _buildcheck/display.o || exit /b 1
%GCC% %CFLAGS% -c displayList.c -o _buildcheck/displayList.o || exit /b 1
%GCC% %CFLAGS% -c lcdspi.c -o _buildcheck/lcdspi.o || exit /b 1
%GCC% %CFLAGS% -c st7789.c -o _buildcheck/st7789.o || exit /b 1
%GCC% %CFLAGS% -c gui.c -o _buildcheck/gui.o || exit /b 1
%GCC% %CFLAGS% -c colortables.c -o _buildcheck/colortables.o || exit /b 1
%GCC% %CFLAGS% -c font16.c -o _buildcheck/font16.o || exit /b 1
%GCC% %CFLAGS% -c sysmem.c -o _buildcheck/sysmem.o || exit /b 1
%GCC% %CFLAGS% -c dfu_boot.c -o _buildcheck/dfu_boot.o || exit /b 1
%GCC% %CFLAGS% -c bsp/stm32f407/startup_stm32f407xx.c -o _buildcheck/startup_f407.o || exit /b 1
%GCC% %CFLAGS% -c bsp/stm32f407/system_stm32f407.c -o _buildcheck/system_f407.o || exit /b 1
%GCC% -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard --specs=nano.specs --specs=nosys.specs -u _printf_float -T bsp/stm32f407/STM32F407VG_flash.lds -Wl,--gc-sections -Wl,-Map=_buildcheck/F407.map _buildcheck/Main.o _buildcheck/Taskmanager.o _buildcheck/PinOut.o _buildcheck/adc.o _buildcheck/adc_table.o _buildcheck/Serial.o _buildcheck/parser.o _buildcheck/gcode.o _buildcheck/mcode.o _buildcheck/soap.o _buildcheck/motorDrivers.o _buildcheck/canbus.o _buildcheck/kinematics.o _buildcheck/usb_otg_cdc.o _buildcheck/usb_descriptors.o _buildcheck/tusb.o _buildcheck/tusb_fifo.o _buildcheck/usbd.o _buildcheck/usbd_control.o _buildcheck/cdc_device.o _buildcheck/dcd_dwc2.o _buildcheck/display.o _buildcheck/displayList.o _buildcheck/lcdspi.o _buildcheck/st7789.o _buildcheck/gui.o _buildcheck/colortables.o _buildcheck/font16.o _buildcheck/sysmem.o _buildcheck/dfu_boot.o _buildcheck/startup_f407.o _buildcheck/system_f407.o -lm -o _buildcheck/F407.elf || exit /b 1
%OBJCOPY% -O binary _buildcheck/F407.elf _buildcheck/F407.bin || exit /b 1
%SIZE% _buildcheck/F407.elf
echo F407 MONITOR BUILD OK
rem Local dfu only. UploadFiles is make_dfu.ps1 -PublishToUpload, and only when the user says PUBLISH.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%ROOT%make_dfu.ps1" || exit /b 1
echo BOTH BUILDS OK
exit /b 0
