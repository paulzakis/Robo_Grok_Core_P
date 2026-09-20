#pragma once
#ifndef canbus_HEADER
#define canbus_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    canbus.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Classic CAN 2.0 on PD0/PD1. 743 addr 1 receives 407 addr 2
//          timer-count broadcasts and checks them against POSITION.
//
////////////////////////////////////////////////////////////////////////////////

#define CAN_ADDR_CONTROL  1u
#define CAN_ADDR_MONITOR  2u
#define CAN_ID_CNT_BASE   0x200u /* + axis 0..5 from monitor */
#define CAN_PULSE_SLACK   4

void CanInit(void);
void CanService_1kHz(void); /* RX poll (743) */
void CanBroadcast_100Hz(void); /* 407: one frame per axis */
void CanVerify_10Hz(void); /* 743: stall if 407 count frozen while moving */
void CanNoteMoveStart(void); /* snapshot 743 POSITION and last 407 counts */
void CanVerifyAfterMove(void); /* 743: d743 vs d407, >CAN: OK|MISS */
int32_t CanMonCount(int axis);

#endif
