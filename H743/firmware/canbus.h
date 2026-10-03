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
#define CAN_ID_ZERO       0x207u /* 743 → 407, in 0x200..0x207 filter; data[1]=0xA5 */
#define CAN_MARK_DRIVE    0x5Bu  /* 743 → 407 on CAN_ID_ZERO: data[2] servo bit mask */
#define CAN_MARK_PWMUS    0x5057u /* 407 → 743 count frame: bytes 6..7, bytes 4..5 are µs */
#define CAN_PULSE_SLACK   4

extern volatile int32_t X_407_PulseCount;
extern volatile int32_t Y_407_PulseCount;
extern volatile int32_t Z_407_PulseCount;
extern volatile int32_t A_407_PulseCount;
extern volatile int32_t B_407_PulseCount;
extern volatile int32_t C_407_PulseCount;

void CanInit(void);
void CanService_1kHz(void); /* RX poll (743) */
void CanBroadcast_10Hz(void); /* 407: timer counts to 743, 10/s */
void CanVerify_10Hz(void); /* 743: stall if 407 count frozen while moving */
void CanNoteMoveStart(void); /* snapshot 743 POSITION and last 407 counts */
void CanVerifyAfterMove(void); /* 743: d743 vs d407, >CAN: OK|MISS */
void CanPulseZero(int axis); /* M218 / after G28: origin and 407 CNT = 0 */
void CanAnnounceDriveMode(void); /* 743: tell 407 which axes are servo */
int32_t CanMonCount(int axis);
int32_t CanMonPwmUs(int axis); /* last 407 DIR high-time, microseconds */

#endif
