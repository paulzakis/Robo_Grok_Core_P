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
//          M211 S0 = joint units (default). M211 S1 = Cartesian mm of tip.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "motorDrivers.h"

/* Physical joints: axis 1 base, 2 shoulder, 3 elbow. */
#define KIN_J1  M_X /* TIM15 axis 1 */
#define KIN_J2  M_A /* TIM8  axis 2 */
#define KIN_J3  M_Z /* TIM3  axis 3 */

extern int CartMode;     /* 0 = joint units, 1 = Cartesian mm */
extern float CartTcpX;   /* FK tool-tip, mm */
extern float CartTcpY;
extern float CartTcpZ;

void CartSetMode(int cartesian);
int CartInterpIsBusy(void);
void CartAbort(void);
void CartBeginLinear(int useRapid);
void CartService_1kHz(int moveIdle); /* 1 kHz: FK; kick next chord if moveIdle */

#endif
