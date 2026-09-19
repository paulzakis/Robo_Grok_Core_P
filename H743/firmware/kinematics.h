#pragma once
#ifndef kinematics_HEADER
#define kinematics_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    kinematics.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: 3-joint arm FK/IK and Cartesian G0/G1 interpolation.
//          M211 S0 = joint units (rotary=deg, linear=mm) * PPU.
//          M211 S1 = world XYZ mm of the forearm end, IK to axes 1,4,3.
//          World: X=Y=0 at base axis, Z=0 at shoulder. J1=0 along +Y
//          (Cartesian X=0 is no base rotation). Envelope later.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "motorDrivers.h"

/* Physical joints: axis 1 base, axis 4 shoulder (G-code Y), axis 3 elbow. */
#define KIN_J1  M_X /* TIM5 axis 1 base */
#define KIN_J2  M_Y /* TIM2  axis 4 shoulder */
#define KIN_J3  M_Z /* TIM3  axis 3 elbow */

extern int CartMode;     /* 0 = joint units, 1 = Cartesian mm */
extern float CartTcpX;   /* FK tool-tip, mm */
extern float CartTcpY;
extern float CartTcpZ;
extern float KinD1;      /* shoulder COR on Z, mm */
extern float KinA2;      /* shoulder COR to elbow COR, mm */
extern float KinA3;      /* forearm, mm */
extern float KinTool;    /* wrist / tool, mm */
extern float KinErect;   /* length at erect, mm */

void KinSetLengthsMm(float shoulderZ, float upperArm, float forearm, float wrist, float erect);

void CartSetMode(int cartesian);
int CartInterpIsBusy(void);
void CartAbort(void);
void CartBeginLinear(int useRapid);
void CartService_1kHz(int moveIdle); /* 1 kHz: FK; idle kick is a fallback */
int CartTrySplice(void); /* 1 = next chord/line armed, TIM1 kept running */
int CartWantsHoldCruise(void); /* 1 = do not trapezoid-decel this chord */
int CartCommandCanPipeline(const GCodeCommand *cmd);

#endif
