#pragma once
#ifndef taskmanager_HEADER
#define taskmanager_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    Taskmanager.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Slice-table workers. Unported slots are Spare.
//
////////////////////////////////////////////////////////////////////////////////

void Spare(void);
void BlinkHeartBeat(void);
void ReadMyCanAddress(void);
void FormatCanSoapBanner(void); /* LcdTitleString = RGC_nnn role; HeartBeatString = CAN/SOAP */
void loop_1Hz_simple_work(void);
void ReportLivePosition(void);
void WaitMsec(uint32_t ms);

#endif
