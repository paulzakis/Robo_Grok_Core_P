#pragma once
#ifndef taskmanager_HEADER
#define taskmanager_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    Taskmanager.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Slice-table workers. Add ROBO25 loop bodies here a function at a
//          time; keep the Fxxxx[] tables in Taskmanager.c.
//
////////////////////////////////////////////////////////////////////////////////

void ohNoMrBill(void);
void loop_1000Hz_simple_work(void);
void loop_100Hz_simple_work(void);
void loop_10Hz_simple_work(void);
void loop_1Hz_simple_work(void);

#endif
