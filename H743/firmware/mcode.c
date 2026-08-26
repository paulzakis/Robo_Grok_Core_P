////////////////////////////////////////////////////////////////////////////////
//
// File:    mcode.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 M-code handlers. Called from ProcessCommandQueue.
//          Tool/motor bodies are stubs until those modules are ported.
//
////////////////////////////////////////////////////////////////////////////////

#include "mcode.h"
#include "gcode.h"
#include "motorDrivers.h"

void M_Code_M0(void) { (void)WorkingCommand; }
void M_Code_M1(void) { (void)WorkingCommand; }
void M_Code_M2(void) { (void)WorkingCommand; }
void M_Code_M3(void) { (void)WorkingCommand; }
void M_Code_M4(void) { (void)WorkingCommand; }
void M_Code_M5(void) { (void)WorkingCommand; }
void M_Code_M6(void) { (void)WorkingCommand; }
void M_Code_M7(void) { (void)WorkingCommand; }
void M_Code_M8(void) { (void)WorkingCommand; }
void M_Code_M9(void) { (void)WorkingCommand; }
void M_Code_M17(void) { (void)WorkingCommand; }
void M_Code_M18(void) { (void)WorkingCommand; }
void M_Code_M30(void) { (void)WorkingCommand; }
void M_Code_M41(void) { (void)WorkingCommand; }
void M_Code_M42(void) { (void)WorkingCommand; }
void M_Code_M44(void) { (void)WorkingCommand; }
void M_Code_M45(void) { (void)WorkingCommand; }
void M_Code_M73(void) { (void)WorkingCommand; }
void M_Code_M82(void) { (void)WorkingCommand; }
void M_Code_M83(void) { (void)WorkingCommand; }
void M_Code_M84(void) { (void)WorkingCommand; }
void M_Code_M91(void) { (void)WorkingCommand; }
void M_Code_M92(void) { (void)WorkingCommand; }
void M_Code_M93(void) { (void)WorkingCommand; }
void M_Code_M94(void) { (void)WorkingCommand; }
void M_Code_M95(void) { (void)WorkingCommand; }
void M_Code_M96(void) { (void)WorkingCommand; }
void M_Code_M97(void) { (void)WorkingCommand; }
void M_Code_M98(void) { (void)WorkingCommand; }
void M_Code_M99(void) { (void)WorkingCommand; }
void M_Code_M101(void) { (void)WorkingCommand; }
void M_Code_M102(void) { (void)WorkingCommand; }
void M_Code_M103(void) { (void)WorkingCommand; }
void M_Code_M104(void) { (void)WorkingCommand; }
void M_Code_M105(void) { (void)WorkingCommand; }
void M_Code_M106(void) { (void)WorkingCommand; }
void M_Code_M107(void) { (void)WorkingCommand; }
void M_Code_M108(void) { (void)WorkingCommand; }
void M_Code_M109(void) { (void)WorkingCommand; }
void M_Code_M114(void) { (void)WorkingCommand; }
void M_Code_M115(void) { (void)WorkingCommand; }
void M_Code_M140(void) { (void)WorkingCommand; }
void M_Code_M141(void) { (void)WorkingCommand; }
void M_Code_M190(void) { (void)WorkingCommand; }
void M_Code_M191(void) { (void)WorkingCommand; }
void M_Code_M203(void) { (void)WorkingCommand; }
void M_Code_M204(void) { (void)WorkingCommand; }
void M_Code_M205(void) { (void)WorkingCommand; }
void M_Code_M206(void) { (void)WorkingCommand; }
void M_Code_M208(void)
{
	/* M208 ["X,Y,Z,A,B,C" <accelerationConstant>]  mm/s^2, per axis */
	MotorStructure *M;
	float a;

	for (M = FirstAxisMotorPtr; M <= LastAxisMotorPtr; M++)
	{
		if (!motorArgPresent(M))
			continue;
		a = getMotorArgInNativeUnits(M);
		if (a < DEFAULT_MIN_ACCELERATION_CONSTANT)
			a = DEFAULT_MIN_ACCELERATION_CONSTANT;
		M->AccelerationConstant = a;
	}
}
void M_Code_M209(void)
{
	/* M209 S0 = TIM1 master (PE11 drives PE11-PE7-PB10). M209 S1 = slave. */
	int slave;

	if (MotionIsBusy())
		return;
	slave = 0;
	if ((WorkingCommand.Present & GCODE_PRESENT_S) && (WorkingCommand.S >= 0.5f))
		slave = 1;
	SetTim1SyncRole(slave);
}
void M_Code_M210(void) { (void)WorkingCommand; }
void M_Code_M211(void) { (void)WorkingCommand; }
void M_Code_M212(void) { (void)WorkingCommand; }
void M_Code_M213(void) { (void)WorkingCommand; }
void M_Code_M214(void) { (void)WorkingCommand; }
void M_Code_M215(void) { (void)WorkingCommand; }
void M_Code_M216(void) { (void)WorkingCommand; }
void M_Code_M217(void) { (void)WorkingCommand; }
void M_Code_M218(void) { (void)WorkingCommand; }
void M_Code_M219(void) { (void)WorkingCommand; }
void M_Code_M220(void) { (void)WorkingCommand; }
void M_Code_M221(void) { (void)WorkingCommand; }
void M_Code_M222(void) { (void)WorkingCommand; }
void M_Code_M223(void) { (void)WorkingCommand; }
void M_Code_M224(void) { (void)WorkingCommand; }
void M_Code_M225(void) { (void)WorkingCommand; }
void M_Code_M226(void) { (void)WorkingCommand; }
void M_Code_M227(void) { (void)WorkingCommand; }
void M_Code_M228(void) { (void)WorkingCommand; }
void M_Code_M229(void) { (void)WorkingCommand; }
void M_Code_M230(void) { (void)WorkingCommand; }
void M_Code_M231(void) { (void)WorkingCommand; }
void M_Code_M232(void) { (void)WorkingCommand; }
void M_Code_M233(void) { (void)WorkingCommand; }
void M_Code_M234(void) { (void)WorkingCommand; }
void M_Code_M235(void) { (void)WorkingCommand; }
void M_Code_M236(void) { (void)WorkingCommand; }
void M_Code_M237(void) { (void)WorkingCommand; }
void M_Code_M238(void) { (void)WorkingCommand; }
void M_Code_M240(void) { (void)WorkingCommand; }
void M_Code_M241(void) { (void)WorkingCommand; }
void M_Code_M242(void) { (void)WorkingCommand; }
void M_Code_M243(void) { (void)WorkingCommand; }
void M_Code_M244(void) { (void)WorkingCommand; }
void M_Code_M245(void) { (void)WorkingCommand; }
void M_Code_M253(void) { (void)WorkingCommand; }
void M_Code_M254(void) { (void)WorkingCommand; }
void M_Code_M255(void) { (void)WorkingCommand; }
void M_Code_M260(void) { (void)WorkingCommand; }
void M_Code_M261(void) { (void)WorkingCommand; }
void M_Code_M262(void) { (void)WorkingCommand; }
void M_Code_M263(void) { (void)WorkingCommand; }
void M_Code_M600(void) { (void)WorkingCommand; }
void M_Code_M601(void) { (void)WorkingCommand; }
void M_Code_M602(void) { (void)WorkingCommand; }
void M_Code_M603(void) { (void)WorkingCommand; }
void M_Code_M604(void) { (void)WorkingCommand; }
void M_Code_M605(void) { (void)WorkingCommand; }
void M_Code_M606(void) { (void)WorkingCommand; }
void M_Code_M607(void) { (void)WorkingCommand; }
void M_Code_M608(void) { (void)WorkingCommand; }
void M_Code_M610(void) { (void)WorkingCommand; }
void M_Code_M611(void) { (void)WorkingCommand; }
void M_Code_M612(void) { (void)WorkingCommand; }

void ProcessMcode(void)
{
	switch ((int)WorkingCommand.M)
	{
	case 0:   M_Code_M0(); break;
	case 1:   M_Code_M1(); break;
	case 2:   M_Code_M2(); break;
	case 3:   M_Code_M3(); break;
	case 4:   M_Code_M4(); break;
	case 5:   M_Code_M5(); break;
	case 6:   M_Code_M6(); break;
	case 7:   M_Code_M7(); break;
	case 8:   M_Code_M8(); break;
	case 9:   M_Code_M9(); break;
	case 17:  M_Code_M17(); break;
	case 18:  M_Code_M18(); break;
	case 30:  M_Code_M30(); break;
	case 41:  M_Code_M41(); break;
	case 42:  M_Code_M42(); break;
	case 44:  M_Code_M44(); break;
	case 45:  M_Code_M45(); break;
	case 73:  M_Code_M73(); break;
	case 82:  M_Code_M82(); break;
	case 83:  M_Code_M83(); break;
	case 84:  M_Code_M84(); break;
	case 91:  M_Code_M91(); break;
	case 92:  M_Code_M92(); break;
	case 93:  M_Code_M93(); break;
	case 94:  M_Code_M94(); break;
	case 95:  M_Code_M95(); break;
	case 96:  M_Code_M96(); break;
	case 97:  M_Code_M97(); break;
	case 98:  M_Code_M98(); break;
	case 99:  M_Code_M99(); break;
	case 101: M_Code_M101(); break;
	case 102: M_Code_M102(); break;
	case 103: M_Code_M103(); break;
	case 104: M_Code_M104(); break;
	case 105: M_Code_M105(); break;
	case 106: M_Code_M106(); break;
	case 107: M_Code_M107(); break;
	case 108: M_Code_M108(); break;
	case 109: M_Code_M109(); break;
	case 114: M_Code_M114(); break;
	case 115: M_Code_M115(); break;
	case 140: M_Code_M140(); break;
	case 141: M_Code_M141(); break;
	case 190: M_Code_M190(); break;
	case 191: M_Code_M191(); break;
	case 203: M_Code_M203(); break;
	case 204: M_Code_M204(); break;
	case 205: M_Code_M205(); break;
	case 206: M_Code_M206(); break;
	case 208: M_Code_M208(); break;
	case 209: M_Code_M209(); break;
	case 210: M_Code_M210(); break;
	case 211: M_Code_M211(); break;
	case 212: M_Code_M212(); break;
	case 213: M_Code_M213(); break;
	case 214: M_Code_M214(); break;
	case 215: M_Code_M215(); break;
	case 216: M_Code_M216(); break;
	case 217: M_Code_M217(); break;
	case 218: M_Code_M218(); break;
	case 219: M_Code_M219(); break;
	case 220: M_Code_M220(); break;
	case 221: M_Code_M221(); break;
	case 222: M_Code_M222(); break;
	case 223: M_Code_M223(); break;
	case 224: M_Code_M224(); break;
	case 225: M_Code_M225(); break;
	case 226: M_Code_M226(); break;
	case 227: M_Code_M227(); break;
	case 228: M_Code_M228(); break;
	case 229: M_Code_M229(); break;
	case 230: M_Code_M230(); break;
	case 231: M_Code_M231(); break;
	case 232: M_Code_M232(); break;
	case 233: M_Code_M233(); break;
	case 234: M_Code_M234(); break;
	case 235: M_Code_M235(); break;
	case 236: M_Code_M236(); break;
	case 237: M_Code_M237(); break;
	case 238: M_Code_M238(); break;
	case 240: M_Code_M240(); break;
	case 241: M_Code_M241(); break;
	case 242: M_Code_M242(); break;
	case 243: M_Code_M243(); break;
	case 244: M_Code_M244(); break;
	case 245: M_Code_M245(); break;
	case 253: M_Code_M253(); break;
	case 254: M_Code_M254(); break;
	case 255: M_Code_M255(); break;
	case 260: M_Code_M260(); break;
	case 261: M_Code_M261(); break;
	case 262: M_Code_M262(); break;
	case 263: M_Code_M263(); break;
	case 600: M_Code_M600(); break;
	case 601: M_Code_M601(); break;
	case 602: M_Code_M602(); break;
	case 603: M_Code_M603(); break;
	case 604: M_Code_M604(); break;
	case 605: M_Code_M605(); break;
	case 606: M_Code_M606(); break;
	case 607: M_Code_M607(); break;
	case 608: M_Code_M608(); break;
	case 610: M_Code_M610(); break;
	case 611: M_Code_M611(); break;
	case 612: M_Code_M612(); break;
	default:
		break;
	}
}
