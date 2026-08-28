#pragma once
#ifndef SOAP_HEADER
#define SOAP_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    soap.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Soapstring collections in the upper 128 KB sector of bank 2.
//          That sector is two 64 KB collections. H7 programs 32-byte
//          flashwords once; each M-code is a multiple of 32 bytes.
//          Only records that start with '*' are executed at power-up.
//          Collection end is the first invalid 32-byte flashword (0xFFFFFFFF).
//          That is reported to the host as >SOAP:EOS; it is not stored.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include "Serial.h"

/* Bank 2 sector 3: 0x08160000..0x0817FFFF (128 KB) = two 64 KB collections. */
#define SOAP_FLASH_BASE           0x08160000u
#define SOAP_FLASH_SIZE           0x00020000u
#define SOAP_BANK2_SECTOR         3u
#define SOAP_FLASH_WORD           32u
#define SOAP_COLLECTION_SIZE      0x00010000u
#define SOAP_COLLECTION_COUNT     2u
#define SOAP_HEADER_SIZE          SOAP_FLASH_WORD
#define SOAP_PASSWORD             666u
/* Last 32 bytes of sector 3 (SOAP_VALID token).
   0x00000000 = soap is valid. 0xFFFFFFFF = erased / not reliable. */
#define SOAP_VALID_FLAG_ADDR      (SOAP_FLASH_BASE + SOAP_FLASH_SIZE - SOAP_FLASH_WORD)

/* Collection header word0 (32-bit):
   0xFFFFFFFF = not superseded (empty if no records, else current).
   0x00000000 = superseded by a collection at a higher address.
   H7 ECC: this word is programmed only when superseding. Records start
   at +32 so the header can still be written later. */

extern int32_t SoapBootBlock; /* 0 or 1 = current 64 KB collection; -1 = none */
extern uint32_t SoapLineCount; /* M-code lines in that collection (not EOS) */
extern uint32_t SoapMemPtr; /* address of last soap line written */
extern int ExecuteSoapStringInitialization; /* 1: main loop injects next line into RX */

int SOAP_VALID(void); /* 1 if top 32-byte token is 0 */
void eraseTopSector(void); /* erase bank 2 sector 3 and reset soap pointers */

void SoapInit(void);
void InitFromSoapStrings(void); /* after HW init: set ExecuteSoapStringInitialization */
void SoapStartBootPlay(void); /* alias of InitFromSoapStrings */
void SoapInjectNextInitLine(void); /* one soap line into main comm RxBuffer if room */
void SoapService_1kHz(void);
void SoapDump_10Hz(void); /* paced dump of last collection; not while moving */
void SoapForeground(void); /* erase/write; call from main loop */
void SoapCaptureComment(const COMPORT *com);
int SoapAppendQueueIsFull(void);
const uint8_t *soapstringCollectionStart(void); /* 64 KB aligned; last in-use */
void M_Code_M761(void);
void M_Code_M762(void);

#endif
