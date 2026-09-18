RoboSharpControl
================
C# teach pendant for Robo_Grok_Core H743 Control.

Open  H743/host/RoboSharpControl/RoboSharpControl.sln
or:   dotnet build -c Release
Run:  bin\Release\RoboSharpControl.exe

Connect to Robot743 Com (USB CDC, last seen COM14). Do not use Robot407 Com
for motion — that is the monitor.

Sliders send G0 after M211 S0 (X=base Y=shoulder Z=elbow A=wrist).
Cartesian Go XYZ uses M211 S1. Home is G28. ESTOP is 0x08. Resume is 0x01.
Poses: Documents\RoboSharpControlPoses.txt
3D FK matches firmware/kinematics.c (190 / 320 / 230 mm).
