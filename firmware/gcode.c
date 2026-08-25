////////////////////////////////////////////////////////////////////////////////
//
// File:    gcode.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 G-code handlers. Called from ProcessCommandQueue.
//          Motion/queue bodies are stubs until motors are ported.
//
////////////////////////////////////////////////////////////////////////////////

#include "gcode.h"
#include "motorDrivers.h"

uint16_t IncrementalMove;

void G_Code_G0(void) { (void)WorkingCommand; }
void G_Code_G1(void) { (void)WorkingCommand; }
void G_Code_G2(void) { (void)WorkingCommand; }
void G_Code_G3(void) { (void)WorkingCommand; }
void G_Code_G4(void) { (void)WorkingCommand; }
void G_Code_G12(void) { (void)WorkingCommand; }
void G_Code_G13(void) { (void)WorkingCommand; }
void G_Code_G16(void) { (void)WorkingCommand; }
void G_Code_G17(void) { (void)WorkingCommand; }
void G_Code_G18(void) { (void)WorkingCommand; }
void G_Code_G19(void) { (void)WorkingCommand; }
void G_Code_G20(void) { (void)WorkingCommand; }
void G_Code_G21(void) { (void)WorkingCommand; }
void G_Code_G28(void) { (void)WorkingCommand; }
void G_Code_G29(void) { (void)WorkingCommand; }
void G_Code_G38(void) { (void)WorkingCommand; }
void G_Code_G53(void) { (void)WorkingCommand; }
void G_Code_G54(void) { (void)WorkingCommand; }
void G_Code_G55(void) { (void)WorkingCommand; }
void G_Code_G56(void) { (void)WorkingCommand; }
void G_Code_G57(void) { (void)WorkingCommand; }
void G_Code_G58(void) { (void)WorkingCommand; }
void G_Code_G59(void) { (void)WorkingCommand; }
void G_Code_G70(void) { (void)WorkingCommand; }
void G_Code_G71(void) { (void)WorkingCommand; }
void G_Code_G73(void) { (void)WorkingCommand; }
void G_Code_G74(void) { (void)WorkingCommand; }
void G_Code_G76(void) { (void)WorkingCommand; }
void G_Code_G77(void) { (void)WorkingCommand; }
void G_Code_G80(void) { (void)WorkingCommand; }
void G_Code_G81(void) { (void)WorkingCommand; }
void G_Code_G82(void) { (void)WorkingCommand; }
void G_Code_G83(void) { (void)WorkingCommand; }
void G_Code_G84(void) { (void)WorkingCommand; }
void G_Code_G85(void) { (void)WorkingCommand; }

void G_Code_G90(void)
{
	IncrementalMove = 0;
	_IncrementalMove = FALSE;
}

void G_Code_G91(void)
{
	IncrementalMove = 1u;
	_IncrementalMove = TRUE;
}

void G_Code_G92(void) { (void)WorkingCommand; }
void G_Code_G93(void) { (void)WorkingCommand; }
void G_Code_G214(void) { (void)WorkingCommand; }
void G_Code_G215(void) { (void)WorkingCommand; }
void G_Code_G702(boolean flipDir) { (void)flipDir; (void)WorkingCommand; }
void G_Code_G928(void) { (void)WorkingCommand; }

void ProcessGcode(void)
{
	switch ((int)WorkingCommand.G)
	{
	case 0:   G_Code_G0(); break;
	case 1:   G_Code_G1(); break;
	case 2:   G_Code_G2(); break;
	case 3:   G_Code_G3(); break;
	case 4:   G_Code_G4(); break;
	case 12:  G_Code_G12(); break;
	case 13:  G_Code_G13(); break;
	case 16:  G_Code_G16(); break;
	case 17:  G_Code_G17(); break;
	case 18:  G_Code_G18(); break;
	case 19:  G_Code_G19(); break;
	case 20:  G_Code_G20(); break;
	case 21:  G_Code_G21(); break;
	case 28:  G_Code_G28(); break;
	case 29:  G_Code_G29(); break;
	case 38:  G_Code_G38(); break;
	case 53:  G_Code_G53(); break;
	case 54:  G_Code_G54(); break;
	case 55:  G_Code_G55(); break;
	case 56:  G_Code_G56(); break;
	case 57:  G_Code_G57(); break;
	case 58:  G_Code_G58(); break;
	case 59:  G_Code_G59(); break;
	case 70:  G_Code_G70(); break;
	case 71:  G_Code_G71(); break;
	case 73:  G_Code_G73(); break;
	case 74:  G_Code_G74(); break;
	case 76:  G_Code_G76(); break;
	case 77:  G_Code_G77(); break;
	case 80:  G_Code_G80(); break;
	case 81:  G_Code_G81(); break;
	case 82:  G_Code_G82(); break;
	case 83:  G_Code_G83(); break;
	case 84:  G_Code_G84(); break;
	case 85:  G_Code_G85(); break;
	case 90:  G_Code_G90(); break;
	case 91:  G_Code_G91(); break;
	case 92:  G_Code_G92(); break;
	case 93:  G_Code_G93(); break;
	case 214: G_Code_G214(); break;
	case 215: G_Code_G215(); break;
	case 702: G_Code_G702(FALSE); break;
	case 703: G_Code_G702(TRUE); break;
	case 928: G_Code_G928(); break;
	default:
		break;
	}
}
