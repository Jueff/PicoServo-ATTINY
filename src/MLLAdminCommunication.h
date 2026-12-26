// MLLAdminCommunication.h - Administration und Identifikation ueber serielle Schnittstelle (nur ESP32 und Pico)
// Version 1.03 (2026-12-25): Empfang blockiert loop() nicht mehr, MllAdminPoll() liest die Zeichen und verwirft unvollstaendige Zeilen nach MLL_CFG_LINE_TIMEOUT
// Version 1.02 (2026-12-25): ~MLLINFO meldet zusätzlich den Chip in hw= (Hardware), wie die LichtMaschine (webMLL: MLLAdminCommunication.h 1.05). Zeilen mit '// v1.02'
// Version 1.01 (2026-11-26): MLL_FW_TYPE als Makro, damit jedes Projekt seinen Typ melden kann
// Version 1.00 (2026-11-22): neu, vereint MLLCFG und MLLIDENT Protokolle unter dem gemeinsamen Prefix '~'
// Author: Juergen Winkler
//
// Serielles Protokoll (alle Zeilen beginnen mit '~'):
//
// --- Identifikation (MLLIDENT) --------------------------------------------------------
//   ~MLLIDENT 1   Blinken starten bzw. verlaengern (der PC schickt die Zeile jede Sekunde)  -> ~MLLIDENT ON  (nur beim Start)
//   ~MLLIDENT 0   Blinken beenden                                                         -> ~MLLIDENT OFF
// Kommt MLL_IDENT_TIMEOUT ms lang keine Zeile mehr (serielle Verbindung getrennt, Dialog geschlossen), endet das Blinken.
// Ein Neustart beendet es ebenfalls (der Zustand liegt nur im RAM).
//
// --- Typ und Version (MLLINFO) ---------------------------------------------------------
//   ~MLLINFO      Antwort: ~MLLINFO type=<MLL_FW_TYPE> platform=<MLL_PLATFORM> hw=<MLL_HW> ver=<APP_VERSION>
// MLL_FW_TYPE wird vor dem Include in der jeweiligen .ino definiert (z.B. PICOSERVO, PICOSOUND, PICO2X3).
//
// ---------------------------------------------------------------------------------------

#ifndef __MLL_ADMIN_COMMUNICATION_H__
#define __MLL_ADMIN_COMMUNICATION_H__

#ifndef MLL_CFG_LINE_MAX
#define MLL_CFG_LINE_MAX     30
#endif

#ifndef MLL_CFG_LINE_TIMEOUT
#define MLL_CFG_LINE_TIMEOUT 1000  // ms, max. Pause zwischen zwei Zeichen einer Zeile
#endif

// Firmware-Typ, der mit ~MLLINFO gemeldet wird. Standardwert, falls die .ino nichts definiert.
#ifndef MLL_FW_TYPE
#define MLL_FW_TYPE "UNDEFINED"
#endif

// Plattform laut .desc (alle Module basieren auf der PicoSoundServo 512 Platine).
#ifndef MLL_PLATFORM
#define MLL_PLATFORM "MLL512V1"
#endif

// Chip, der mit ~MLLINFO in hw= gemeldet wird.                              // v1.02
#ifndef MLL_HW
#define MLL_HW "RP2040"
#endif

//----------------------------------------
static void MllCommunicationError(const __FlashStringHelper* Reason)
{
  Serial.print(F("~MLLERR "));
  Serial.println(Reason);
}

#include "MLLIdentify.h"

//----------------------------------------
static void MllInfoReply()
//----------------------------------------
// Antwort auf '~MLLINFO': "~MLLINFO type=<MLL_FW_TYPE> platform=<MLL_PLATFORM> hw=<MLL_HW> ver=<APP_VERSION>". Die Lichtmaschinen-Erkennung (webMLL) liest diese Zeile.
{
  Serial.print(F("~MLLINFO type=" MLL_FW_TYPE " platform=" MLL_PLATFORM " hw=" MLL_HW " ver="));  // v1.02
  Serial.println(F(STRINGIFY(APP_VERSION)));
}

static char          mllAdminLine[MLL_CFG_LINE_MAX];
static size_t        mllAdminLen      = 0;
static bool          mllAdminActive   = false;  // true, solange eine mit '~' begonnene Zeile empfangen wird
static bool          mllAdminOver     = false;  // Zeile ist zu lang
static unsigned long mllAdminLastChar = 0;

//----------------------------------------
static void MllAdminProcessLine()
//----------------------------------------
{
  mllAdminActive = false;
  mllAdminLine[mllAdminLen] = 0;
  if (mllAdminOver)                                    MllCommunicationError(F("line"));
  else if (strncmp(mllAdminLine, "MLLIDENT ", 9) == 0) MllIdentProcessLine(mllAdminLine + 9);  // MLLIDENT wird in MllIdentProcessLine verarbeitet
  else if (strcmp(mllAdminLine, "MLLINFO") == 0)       MllInfoReply();                         // ~MLLINFO: Typ und Version des Moduls
  else                                                 MllCommunicationError(F("cmd"));
}

//----------------------------------------
bool MllAdminReceive(char c)
//----------------------------------------
// Zentrale Empfangsroutine fuer alle Admin-Kommandos (Prefix '~').
// Wird fuer jedes empfangene Zeichen aufgerufen, wartet nicht auf weitere Zeichen.
// Gibt true zurueck, wenn das Zeichen zu einer '~'-Zeile gehoert.
// Verarbeitet sowohl MLLCFG als auch MLLIDENT Kommandos.
{
  if (!mllAdminActive)
     {
     if (c != '~') return false;
     mllAdminActive = true;
     mllAdminOver = false;
     mllAdminLen = 0;
     mllAdminLastChar = millis();
     return true;
     }
  mllAdminLastChar = millis();
  if (c == '\n') MllAdminProcessLine();
  else if (c != '\r')
     {
     if (mllAdminLen < sizeof(mllAdminLine) - 1) mllAdminLine[mllAdminLen++] = c;
     else mllAdminOver = true;
     }
  return true;
}

//----------------------------------------
void MllAdminPoll()
//----------------------------------------
// In jedem loop() aufrufen: liest alle vorhandenen Zeichen und verwirft unvollstaendige Zeilen nach MLL_CFG_LINE_TIMEOUT.
{
  while (Serial.available()) MllAdminReceive((char)Serial.read());
  if (mllAdminActive && millis() - mllAdminLastChar >= MLL_CFG_LINE_TIMEOUT)
     {
     mllAdminActive = false;
     MllCommunicationError(F("line"));
     }
}
#endif // __MLL_ADMIN_COMMUNICATION_H__
