#pragma once
#ifndef GCode_HEADER
#define GCode_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    gcode.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 G_Code_G* entry points. Bodies fill in as motion is ported.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

extern uint16_t IncrementalMove; /* 0 = G90 absolute, 1 = G91 incremental */

void ProcessGcode(void);

void G_Code_G0(void);
void G_Code_G1(void);
void G_Code_G2(void);
void G_Code_G3(void);
void G_Code_G4(void);
int DwellIsBusy(void);
void DwellAbort(void);
void DwellPoll(void); /* 1 kHz: expire G4 */
int GcodePauseIsBusy(void); /* M0: queue held until 0x01 */
void GcodePauseBegin(void);
void GcodePauseClear(void); /* 0x01 resume, or 0x08 abort */
void G_Code_G12(void);
void G_Code_G13(void);
void G_Code_G16(void);
void G_Code_G17(void);
void G_Code_G18(void);
void G_Code_G19(void);
void G_Code_G20(void);
void G_Code_G21(void);
void G_Code_G28(void);
void G_Code_G29(void);
void G_Code_G38(void);
void G_Code_G53(void);
void G_Code_G54(void);
void G_Code_G55(void);
void G_Code_G56(void);
void G_Code_G57(void);
void G_Code_G58(void);
void G_Code_G59(void);
void G_Code_G70(void);
void G_Code_G71(void);
void G_Code_G73(void);
void G_Code_G74(void);
void G_Code_G76(void);
void G_Code_G77(void);
void G_Code_G80(void);
void G_Code_G81(void);
void G_Code_G82(void);
void G_Code_G83(void);
void G_Code_G84(void);
void G_Code_G85(void);
void G_Code_G90(void);
void G_Code_G91(void);
void G_Code_G92(void);
void G_Code_G93(void);
void G_Code_G214(void);
void G_Code_G215(void);
void G_Code_G702(boolean flipDir);
void G_Code_G928(void);

boolean motorArgPresent(MotorStructure *M);
float getMotorArg(MotorStructure *M);
float getMotorArgInNativeUnits(MotorStructure *M);

#endif
