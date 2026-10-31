/**
 * @file WZ_GPS.cpp
 * @author W.Zelinka (OE3WAS, https://github.com/karamo)
 * @brief 
 * @version 0.1
 * @date 2026-04-03
 * 
 * @copyright Copyright (c) 2026
 */

#include "Arduino.h"

#include "configuration.h"

#include "gps_functions.h"

#include "gps_filter.h"
#include "alt_fusion.h"
#include "pos_pipeline.h"

#if defined(ENABLE_BMX280)
#include "bmx280.h"
#endif

#include "printfdeb_functions.h"

#include "watchdog_feed.h"

#include <clock.h>

#include <loop_functions.h>
#include <loop_functions_extern.h>

// A-1/A-4: Hier stand ein unbedingtes "#define GPS_BAUDRATE_SOFTCHECK".
// Das Makro ist eigentlich eine Variantenoption -- 15 variants/*/configuration.h
// setzen oder kommentieren es --, aber diese Zeile hat die Wahl jeder Variante
// ueberschrieben. Der #else-Zweig (Baudratenerkennung ueber Flankenmessung im
// ISR) war damit auf ALLEN Boards unerreichbar und ist entfallen; die
// Software-Schleife ist jetzt der einzige Weg. Zwei Implementierungen, von
// denen eine nie uebersetzt wird, sind genau der Mechanismus, ueber den die
// beiden Varianten auseinandergedriftet sind (Befunde A-2 und A-3).
//
// Die Defines in den Varianten sind dadurch wirkungslos geworden und koennen
// gesondert entfernt werden.
//
// GPS_BAUDRATE_SETFIX wird jetzt unbedingt ausgewertet (A-4). Vorher lag der
// vorzeitige return nur im SOFTCHECK-Zweig; der andere kannte SETFIX nicht.

#include <TinyGPSPlus.h>

// TinyGPS++ Objekt
TinyGPSPlus gps;

// GPS-11: position filter pipeline. Outside ENABLE_GPS so the setters of every board link;
// a zeroed struct is "enabled". --gpsfilter on|off flips it at runtime (not saved).
static struct PosPipeline s_pos;

// old_* = the stored position before the caller overwrote it; the new one is read from the settings.
void gpsPosFilterManualSet(double old_lat, char old_lat_c, double old_lon, char old_lon_c)
{
    posPipelineManualSet(&s_pos, old_lat, old_lat_c, old_lon, old_lon_c,
                         meshcom_settings.node_lat, meshcom_settings.node_lat_c,
                         meshcom_settings.node_lon, meshcom_settings.node_lon_c);
}
void gpsPosFilterSetEnabled(bool on)    { posPipelineSetEnabled(&s_pos, on); }
bool gpsPosFilterEnabled(void)          { return posPipelineEnabled(&s_pos); }

#ifdef ENABLE_GPS

bool on_L76K;
bool on_UBLOX;

//SFE_UBLOX_GNSS myGPS;

#if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO) or defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52)
extern Uart Serial1;
#define GPSSerial Serial1
#elif defined(GPS_SOFTWARE_SERIAL)
no more in use
#else
// Eigene UART fuer GPS -- NICHT Serial0 (ist USB-CDC)!
// Serial1 auf die GPS-Pins legen
static HardwareSerial GPSSerial(1);  // UART1
#endif

// GPS-06: Die wirksamen UART-Pins. Voreinstellung sind die Pins der Variante;
// ein Board mit GPS_FALLBACK_RX_PIN/GPS_FALLBACK_TX_PIN (T-Deck ohne Plus)
// wechselt in detectBaudrate() auf die Zweitbelegung, wenn auf der ersten kein
// NMEA-Satz zu finden ist. Alle spaeteren begin()-Aufrufe nutzen diese Werte.
static int8_t s_gpsRxPin = GPS_RX_PIN;
static int8_t s_gpsTxPin = GPS_TX_PIN;

GPSData gpsData;

// Baudrate-Erkennung. Die Reihenfolge ist nach Trefferwahrscheinlichkeit
// sortiert, nicht numerisch: seit der Scan bei der ersten gueltigen
// NMEA-Pruefsumme abbricht (N-25/S5), bestimmt sie unmittelbar die Dauer der
// GPS-Initialisierung. Fuer das ERGEBNIS ist sie unerheblich -- es entscheidet
// die Pruefsumme, nicht die Position.
//
// 38400 steht vorn, obwohl 9600 die Werkseinstellung der meisten Module ist.
// Grund ist der Lebenszyklus, nicht die Verbreitung: SetupL76K() und
// SetupUBLOX() stellen das Modul beim ersten erfolgreichen Init auf 38400 und
// speichern das im Modul-Flash. Ab dann laeuft das Modul dauerhaft auf 38400.
// 9600 trifft also genau einmal zu -- beim allerersten Kontakt --, 38400 bei
// jedem weiteren Boot.
//
// Auf der Bank gemessen (T-Beam, 2026-08-22, u-blox): mit 9600 vorn
// 535 ms beim Erstkontakt, aber 1956 ms bei jedem Reboot danach, weil das
// 9600-Fenster voll auslaeuft, bevor 38400 drankommt. Mit 38400 vorn kehrt
// sich das um -- und Reboots sind der haeufigere Fall.
static const unsigned long GPS_BAUDS[] = {38400, 9600, 115200, 57600, 19200, 4800, 2400, 1200};
static const size_t   GPS_BAUD_COUNT = sizeof(GPS_BAUDS) / sizeof(GPS_BAUDS[0]);
int GPS_BAUDS_RX[GPS_BAUD_COUNT];

bool updateGPSdata;

#define maxNMEAline MAX_MSG_LEN_PHONE * 2
int NMEAlineIndex = 0;
char c;

// GPS-02: Stichproben, die die Plausibilitaetspruefung verworfen hat.
static uint16_t s_gpsRejectCount = 0;

// GPS-03: Hoehenschaetzer. Der Zustand haelt zwischen den Auswertungen; die
// Logik selbst liegt Arduino-frei in gps_filter.cpp.
static struct AltFilter s_alt;
// Flanke "erstmals konvergiert seit dem letzten Seed" -- sie loest das
// Nachziehen der barometrischen Referenzhoehe aus.
static bool s_altConvergedOnce = false;
// millis() der letzten in den Schaetzer eingespeisten Hoehe. 0 = unbekannt
// (erste Auswertung nach dem Start/Reset), dann gilt die Nennkadenz.
static uint32_t s_altLastMs = 0;

// GPS-05b: Komplementaerfilter GPS/Barometer. Laeuft nur auf Boards mit
// BMx280, deren Druckreferenz scharf ist (fBasePress != 0, siehe GPS-08);
// alle anderen schreiben weiter den Kalman-Schaetzer nach node_alt. Die
// Logik liegt Arduino-frei in alt_fusion.cpp.
static struct AltFusion s_altFusion;
static uint32_t s_altFusionLastMs = 0;

unsigned long detectedBaud = 0;
String ver = "";
uint32_t startTimeout;

const int WAIT_DURATION = 2000;   // max. Wartedauer


// ---------------------------------------------------------------------------
// NMEA-Rahmenpruefung fuer die Baudratenerkennung (N-25/S5, B-15)
//
// Ein NMEA-0183-Satz hat die Form  $<payload>*HH<CR><LF>.  HH ist das XOR
// aller Zeichen zwischen '$' und '*', hexadezimal in Grossbuchstaben.
//
// Der Pruefer laeuft ueber den ROHEN Bytestrom, nicht ueber den gefilterten:
// der Zeichenfilter der Erkennung laesst '.' und '-' nicht durch, beide
// kommen in jedem realen Satz vor ($GPRMC,064829.00,...). Ueber dem
// gefilterten Strom koennte die Pruefsumme nie stimmen.
//
// Zweck: Rauschen von einem Modul unterscheiden. Die alte Erkennung nahm
// schlicht die Baudrate mit den meisten passenden Zeichen (Argmax ohne
// Mindestanzahl, Befund B-15). Da GPS_RX_PIN ohne Pull-up als INPUT
// konfiguriert wird, "erkennt" ein einziges Rauschbyte auf einem Board ohne
// angeschlossenes Modul eine Phantom-Baudrate.
// ---------------------------------------------------------------------------

#define NMEA_MAX_PAYLOAD 82   // NMEA-0183: max. 82 Zeichen je Satz

struct NMEAframeCheck
{
    uint8_t  state;    // 0 = wartet auf '$', 1 = Nutzlast, 2 = Hex hoch, 3 = Hex tief
    uint8_t  sum;      // laufendes XOR ueber die Nutzlast
    uint8_t  want;     // aus dem Rahmen gelesene Soll-Pruefsumme
    uint16_t len;      // Laenge der Nutzlast
};

static void nmeaCheckReset(struct NMEAframeCheck *nc)
{
    nc->state = 0;
    nc->sum = 0;
    nc->want = 0;
    nc->len = 0;
}

static int nmeaHexVal(char ch)
{
    if(ch >= '0' && ch <= '9') return ch - '0';
    if(ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    if(ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

/// @return true, sobald ein vollstaendiger Satz mit gueltiger Pruefsumme endet
static bool nmeaCheckFeed(struct NMEAframeCheck *nc, char ch)
{
    // '$' beginnt immer einen neuen Satz, egal in welchem Zustand
    if(ch == '$')
    {
        nc->state = 1;
        nc->sum = 0;
        nc->len = 0;
        return false;
    }

    switch(nc->state)
    {
        case 1:
            if(ch == '*')
            {
                // leere Nutzlast ist kein Satz
                if(nc->len == 0)
                    nc->state = 0;
                else
                    nc->state = 2;
            }
            else if(ch == 0x0D || ch == 0x0A || nc->len >= NMEA_MAX_PAYLOAD)
            {
                nc->state = 0;   // abgebrochener oder ueberlanger Satz
            }
            else
            {
                nc->sum = nc->sum ^ (uint8_t)ch;
                nc->len++;
            }
            break;

        case 2:
        {
            int v = nmeaHexVal(ch);
            if(v < 0) { nc->state = 0; break; }
            nc->want = (uint8_t)(v << 4);
            nc->state = 3;
            break;
        }

        case 3:
        {
            int v = nmeaHexVal(ch);
            nc->state = 0;
            if(v < 0) break;
            nc->want = (uint8_t)(nc->want | v);
            return nc->want == nc->sum;
        }

        default:
            break;
    }

    return false;
}

// Ein Durchlauf ueber alle Baudraten auf den aktuell wirksamen Pins.
// Liefert den Index der ersten Baudrate mit gueltigem NMEA-Satz, sonst -1.
static int gpsScanBauds()
{
    int ipos = -1;      // Index der Baudrate mit gueltigem NMEA-Satz

    // Vollstaendig zuruecksetzen: der Scan bricht jetzt vorzeitig ab, sonst
    // stuenden in den restlichen Eintraegen die Zaehlerstaende des letzten
    // Durchlaufs (--gps reset ruft erneut hier herein).
    for(int iGpsBaud=0; iGpsBaud < (int)GPS_BAUD_COUNT; iGpsBaud++)
        GPS_BAUDS_RX[iGpsBaud] = 0;

<<<<<<< HEAD
        detectedBaud =  GPS_BAUDS[iGpsBaud];

        #if defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52)
        GPSSerial.begin(GPS_BAUDS[iGpsBaud]);
        GPSSerial.flush();
        #elif defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
=======
    for(int iGpsBaud=0; iGpsBaud < (int)GPS_BAUD_COUNT && ipos < 0; iGpsBaud++)
    {
        #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
        Serial1.begin(GPS_BAUDS[iGpsBaud]);
        Serial1.flush();
        #else
        GPSSerial.begin(GPS_BAUDS[iGpsBaud], SERIAL_8N1, s_gpsRxPin, s_gpsTxPin);
        GPSSerial.flush();
        #endif

        uint32_t start = millis();

        NMEAlineIndex = 0;
        memset(msg_text, 0x00, maxNMEAline);

        struct NMEAframeCheck nmeaCheck;
        nmeaCheckReset(&nmeaCheck);
        bool bFrameOK = false;

        // N-25: Eine Fütterung pro Baudstufe genügt -- das Fenster unten ist
        // hart auf 1500 ms begrenzt, der Watchdog löst erst nach 5 s aus.
        meshcom_wdt_feed();

        // Bis zu 1,5 Sekunden auf einen vollstaendigen NMEA-Satz warten.
        // Liegt einer vor, endet das Fenster sofort -- es gibt nichts mehr
        // zu entscheiden.
        while ((millis() - start < 1500) && !bFrameOK)
        {
<<<<<<< HEAD
            while (GPSSerial.available())
=======
            // Die innere Schleife war unbegrenzt: bei einem dauerhaft
            // sendenden Modul bleibt available() beliebig lange wahr. Sie
            // erbt jetzt dasselbe 1500-ms-Fenster wie die äußere.
            #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
            while (Serial1.available() && (millis() - start < 1500) && !bFrameOK)
            #else
            while (GPSSerial.available() && (millis() - start < 1500) && !bFrameOK)
            #endif
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
            {
                c = char(GPSSerial.read());

<<<<<<< HEAD
=======
                // Pruefsumme ueber den ROHEN Strom -- der Filter unten laesst
                // '.' und '-' nicht durch, beide stehen in jedem realen Satz.
                if(nmeaCheckFeed(&nmeaCheck, c))
                    bFrameOK = true;

>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
                // A-Z 0-9 $ , * CR LF
                if((c >='A' && c <='Z') || (c >='0' && c<= '9') || c=='!' || c=='$' || c=='*' || c==',' || c=='\\' || c==0x0A || c==0x0D)
                {
                  if(iGPSDEBUG == 3)
                  {
                      if (NMEAlineIndex < (int)maxNMEAline-2) {
                          msg_text[NMEAlineIndex] = c;
                          NMEAlineIndex++;
                      }
                  }

                  GPS_BAUDS_RX[iGpsBaud]++;
                }
            }
        }

        if(iGPSDEBUG >= 2 && GPS_BAUDS_RX[iGpsBaud] > 0)
          Serial.printf("[GPS ]...%lu baud --> %i chars%s\n", GPS_BAUDS[iGpsBaud], GPS_BAUDS_RX[iGpsBaud],
                        bFrameOK ? " (NMEA ok)" : "");

        GPSSerial.end();
<<<<<<< HEAD
=======
        #endif

        if(bFrameOK)
            ipos = iGpsBaud;
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
    }

    return ipos;
}

unsigned long detectBaudrate()
{
    #if defined(GPS_BAUDRATE_SETFIX)
        return GPS_BAUDRATE_SETFIX;
    #endif

    uint32_t tScan = millis();

    // Jede Erkennung beginnt auf den Pins der Variante -- auch "--gps reset"
    // nach einem Umverdrahten.
    s_gpsRxPin = GPS_RX_PIN;
    s_gpsTxPin = GPS_TX_PIN;

    int ipos = gpsScanBauds();

    #if defined(GPS_FALLBACK_RX_PIN) && defined(GPS_FALLBACK_TX_PIN)
    // GPS-06: Bis 4.35d hat der T-Deck ohne Plus per SoftwareSerial auf
    // GPIO43 empfangen und auf GPIO44 gesendet; seit 4.35p (a672d18b) ist es
    // umgekehrt, wie beim T-Deck Plus und in der LilyGo-Belegung. Ein selbst
    // verdrahtetes Modul nach alter Belegung ist seither stumm. Ein zweiter
    // Durchlauf auf der alten Belegung kostet einmalig bis zu 12 s und nur,
    // wenn der erste nichts gefunden hat.
    if(ipos < 0)
    {
        Serial.printf("[GPS ]...nichts auf RX=%d TX=%d, zweiter Versuch auf RX=%d TX=%d (Belegung bis 4.35d)\n",
                      (int)GPS_RX_PIN, (int)GPS_TX_PIN, (int)GPS_FALLBACK_RX_PIN, (int)GPS_FALLBACK_TX_PIN);

        s_gpsRxPin = GPS_FALLBACK_RX_PIN;
        s_gpsTxPin = GPS_FALLBACK_TX_PIN;
        pinMode(s_gpsRxPin, INPUT);
        pinMode(s_gpsTxPin, OUTPUT);

        ipos = gpsScanBauds();

        if(ipos >= 0)
        {
            Serial.printf("[GPS ]...Modul auf RX=%d TX=%d gefunden -- bitte Draehte tauschen, Standard ist RX=%d TX=%d\n",
                          (int)s_gpsRxPin, (int)s_gpsTxPin, (int)GPS_RX_PIN, (int)GPS_TX_PIN);
        }
        else
        {
            s_gpsRxPin = GPS_RX_PIN;
            s_gpsTxPin = GPS_TX_PIN;
            pinMode(s_gpsRxPin, INPUT);
            pinMode(s_gpsTxPin, OUTPUT);
        }
    }
    #endif

    gpsDetected = false;

    if(ipos >= 0)
    {
        Serial.printf("[GPS ]...found with %lu baud (%i chars, NMEA-Pruefsumme gueltig, %lu ms)\n",
                      GPS_BAUDS[ipos], GPS_BAUDS_RX[ipos], (unsigned long)(millis() - tScan));

        gpsDetected = true;

        return GPS_BAUDS[ipos];
    }

    // Kein einziger Satz mit gueltiger Pruefsumme: kein Modul, falsch
    // verkabelt oder stumm. Frueher lieferte hier der Argmax ueber die
    // Zeichenzaehler eine Phantom-Baudrate (B-15) und der Aufrufer lief in
    // GPSprobe() gegen nichts.
    Serial.printf("[GPS ]...keine gueltige NMEA-Sequenz auf %d Baudraten (%lu ms)\n",
                  (int)GPS_BAUD_COUNT, (unsigned long)(millis() - tScan));

    return 0;
}
<<<<<<< HEAD
#else

const int SAMPLE_COUNT = 50;      // Anzahl der zu messenden Signalflanken
const int SAMPLE_DURATION = 5000; // max. Messdauer 5s
volatile unsigned long pulseTimes[SAMPLE_COUNT];
volatile int pulseIndex = 0;
volatile unsigned long lastMicros = 0;
volatile unsigned long currentMicros = 0;
volatile unsigned long duration = 0;
volatile unsigned long startWait = 0;

void IRAM_ATTR handleRxInterrupt() {
  currentMicros = micros();
  duration = currentMicros - lastMicros;
  
  if (pulseIndex < SAMPLE_COUNT && duration > 2) {
    pulseIndex = pulseIndex+1;
    pulseTimes[pulseIndex] = duration;
  }
  lastMicros = currentMicros;
}

unsigned long detectBaudrate() {
  pulseIndex = 0;
  lastMicros = micros();

  attachInterrupt(GPS_RX_PIN, handleRxInterrupt, CHANGE);
  startWait = millis();
  while (pulseIndex < SAMPLE_COUNT && (millis() - startWait < SAMPLE_DURATION)) { delay(10); }
  detachInterrupt(GPS_RX_PIN);

  Serial.printf("[GPS ]...messured %u\n", pulseIndex);
  long minDiff = 1000000;
  if (pulseIndex < 5) return -1;
  unsigned long minDuration = minDiff;
  for (int i = 1; i < pulseIndex; i++) {
    if (pulseTimes[i] < minDuration && pulseTimes[i] > 2) {
      minDuration = pulseTimes[i];
    }
  }
 
  long calculatedBaud = minDiff / minDuration;
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...1st attempt: %lu Baud of %i\n", calculatedBaud, GPS_BAUD_COUNT);

  long bestMatch = 0;
  if ((calculatedBaud > (GPS_BAUDS[GPS_BAUD_COUNT-1]+1000)) || (calculatedBaud < (GPS_BAUDS[0]-100)) )
  {
     return -1;
  }
  
  for (long b : GPS_BAUDS)
  {
    long diff = abs(calculatedBaud - b);
    if (diff < minDiff)
    {
      minDiff = diff;
      bestMatch = b;
    }
  }

  return bestMatch;
}

#endif
=======
/* 9600 
unsigned long new_baud = 9600;
// B5 62 06 00 14 00 01 00 00 00 D0 08 00 00 80 25 00 00 07 00 02 00 00 00 00 00 A1 AF
const uint8_t UBX_CFG_PRT[] = {
0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x80, 0x25, 0x00, 0x00, 0x07, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA1, 0xAF
};
*/

>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5

/* 38400 */
unsigned long new_baud = 38400;
const uint8_t UBX_CFG_PRT[] = {
0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x00, 0x96, 0x00, 0x00, 0x07, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x92, 0x8A
};

void sendUBX_CFG_PRT() {
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...UBX_CFG_PRT %li\n", new_baud);

  for (size_t i = 0; i < sizeof(UBX_CFG_PRT); i++)
  {
    GPSSerial.write(UBX_CFG_PRT[i]);
  }
  delay(100);
}

const uint8_t UBX_CFG_RATE[] = {
  0xB5, 0x62,
  0x06, 0x08,
  0x06, 0x00,
  0xE8, 0x03,
  0x01, 0x00,
  0x01, 0x00,
  0x01, 0x39
};

void sendUBX_CFG_RATE() {
  if(iGPSDEBUG >= 2)
    Serial.println("[GPS ]...Sende UBX_CFG_RATE");

  for (size_t i = 0; i < sizeof(UBX_CFG_RATE); i++)
  {
    GPSSerial.write(UBX_CFG_RATE[i]);
  }
  delay(100);
}

const uint8_t UBX_MON_VER[] = {
  0xB5, 0x62,
  0x0A, 0x04,
  0x00, 0x00,
  0x0E, 0x34
};

void sendUBX_MON_VER() {
  if(iGPSDEBUG >= 2)
    Serial.println("[GPS ]...Sende UBX_MON_VER");

  for (size_t i = 0; i < sizeof(UBX_MON_VER); i++)
  {
    GPSSerial.write(UBX_MON_VER[i]);
  }
  delay(100);
}

const uint8_t UBX_CFG_CFG[] = {
  0xB5, 0x62,
  0x06, 0x09,
  0x0D, 0x00,
  0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0x17,
  0x31, 0xBF
};

void sendUBX_CFG_CFG() {
  if(iGPSDEBUG >= 2)
    Serial.println("[GPS ]...Sende UBX_CFG_CFG");
  
  for (size_t i = 0; i < sizeof(UBX_CFG_CFG); i++)
  {
    GPSSerial.write(UBX_CFG_CFG[i]);
  }
  delay(100);
}

String readUBX() {
  startTimeout = millis() + 500;
  ver = "";
<<<<<<< HEAD
  while (millis() < startTimeout) {
=======
  while ((int32_t)(millis() - startTimeout) < 0) {
    // N-25/B-9: Das Timeout wird bei JEDEM empfangenen Byte neu gesetzt.
    // Gegen ein dauerhaft sendendes Modul hat diese Schleife daher keine
    // obere Schranke; ohne Fütterung reboot der Knoten mitten in der
    // GPS-Erkennung. Die Schranke selbst gehört noch gezogen (S2).
    meshcom_wdt_feed();
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    while (Serial1.available()) {
    #else
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
    while (GPSSerial.available()) {
      if (ver.length() > 500) { break; }
      ver = ver + char(GPSSerial.read());
      startTimeout = millis() + 500;
    }
  }
  return ver;
}

String readUBXbin() {
  startTimeout = millis() + 500;
  ver = "";
<<<<<<< HEAD
  while (millis() < startTimeout) {
=======
    while ((int32_t)(millis() - startTimeout) < 0) {
    meshcom_wdt_feed();   // N-25/B-9: gleiches gleitendes Timeout wie readUBX()
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    while (Serial1.available()) {
      int c = Serial1.read();
    #else
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
    while (GPSSerial.available()) {
      int c = GPSSerial.read();
      if ((ver.length() > 500) || (c == 0x0D)) { break; }
      if (c == 0xB5) { c = 0x75; }
      if ((c < 0x20) || (c > 0x7E)) { c = 0x2E; }
      ver = ver + char(c);
      startTimeout = millis() + 500;
    }
  }
  return ver;
}

void WaitPause() {
  meshcom_wdt_feed();   // N-25: die erste Schleife wartet bis zu 1000 ms
  startTimeout = millis() + 1000;
<<<<<<< HEAD
  while ((!GPSSerial.available()) && (millis() < startTimeout)) { delay(5); }
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...wait");
  startTimeout = millis() + 50;
  while (millis() < startTimeout) {
=======
  #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
  while ((!Serial1.available()) && ((int32_t)(millis() - startTimeout) < 0)) { delay(5); } // auf Block von Zeichen warten
  #else
  while ((!GPSSerial.available()) && ((int32_t)(millis() - startTimeout) < 0)) { delay(5); } // auf Block von Zeichen warten
  #endif
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...wait");
  startTimeout = millis() + 50;  // für Serial Sync Zeichenblock lesen und Pause von 50ms abwarten
  while ((int32_t)(millis() - startTimeout) < 0) {
    meshcom_wdt_feed();   // N-25: 50-ms-Timeout wird pro Byte neu gesetzt
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    if (Serial1.available()) {
      Serial1.read();
    #else
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
    if (GPSSerial.available()) {
      GPSSerial.read();
      startTimeout = millis() + 50;
    }
  }
}

void sendUBXCommand(String cmd)
{
  GPSSerial.println(cmd);
  delay(100);
}

void SetupUBLOX()
{
  sendUBX_CFG_PRT();

  if (detectedBaud != new_baud) {
    GPSSerial.end();
    delay(250);
    GPSSerial.begin(new_baud);
    delay(250);
    if(iGPSDEBUG >= 2)
      Serial.printf("[GPS ]...UBLOX changed to %li baud\n", new_baud);
  }

  sendUBXCommand("$PUBX,40,GSV,0,0,0,0,0,0*59");
  sendUBXCommand("$PUBX,40,VTG,0,0,0,0,0,0*5E");
  sendUBXCommand("$PUBX,40,GSA,0,0,0,0,0,0*4E");
  sendUBXCommand("$PUBX,40,GLL,0,0,0,0,0,0*5C");
  
  sendUBXCommand("$PUBX,40,GGA,0,1,0,0,0,0*5B");
  sendUBXCommand("$PUBX,40,RMC,0,1,0,0,0,0*47");

  sendUBX_CFG_RATE();

  sendUBX_CFG_CFG();
  if(iGPSDEBUG >= 2)
  {
    Serial.printf("[GPS ]...UBLOX Flash save\n");
    Serial.printf("[GPS ]...UBLOX config finished\n");
  }

<<<<<<< HEAD
  WaitPause();

  sendUBX_MON_VER();
  ver = readUBXbin();
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS_VER] %s\n", ver.c_str());
=======
  // TM-16 (Bootzeit): die Versionsabfrage kostet jeden Boot fest ueber eine
  // halbe Sekunde -- WaitPause() wartet auf den naechsten Zeichenblock (bis
  // 1000 ms) und readUBXbin() laeuft immer bis zu seinem 500-ms-Timeout aus,
  // weil es nur nachtriggert und nie vorzeitig zurueckkehrt. Der einzige
  // Verbraucher des Ergebnisses ist die Debug-Zeile darunter: `ver` ist in
  // dieser Datei lokal und wird sonst nirgends gelesen. Also nur noch abfragen,
  // wenn die Ausgabe auch erscheint. Auf dem T-Deck Plus gemessen: SetupUBLOX()
  // 1,93 s -> 1,33 s, ohne Aenderung an der Modulkonfiguration selbst.
  if(iGPSDEBUG >= 2)
  {
    WaitPause(); // Pause zwischen Blöcken erreicht

    sendUBX_MON_VER();
    ver = readUBXbin();
    Serial.printf("[GPS_VER] %s\n", ver.c_str());
  }
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
}

void SetupL76K() {
  Serial.printf("[GPS ]>>> $PCAS04,D,D,9*10\n");
  GPSSerial.write("$PCAS04,D,D,9*10\r\n");
  delay(250);
  
  Serial.printf("[GPS ]>>> $PCAS02,1000*2E\n");
  GPSSerial.write("$PCAS02,1000*2E\r\n");
  delay(250);

  Serial.printf("[GPS ]>>> $PCAS11,0*1D\n");
  GPSSerial.write("$PCAS11,0*1D\r\n");
  delay(250);

  Serial.printf("[GPS ]>>> $PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\n");
  GPSSerial.write("$PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\r\n");
  Serial.printf("[GPS ]...L76K config finished\n");

  if (detectedBaud != 38400) {
    GPSSerial.write("$PCAS01,3*1F\r\n");
    delay(250);
    GPSSerial.end();
    delay(250);
    GPSSerial.begin(38400);
    delay(250);
    GPSSerial.write("$PCAS00*01\r\n");

    Serial.printf("[GPS ]...L76K set to 38400 baud & Flash saved\n");
  }
}

bool GPSprobe() {

  on_L76K = false;
  on_UBLOX = false;

  #if defined(ENABLE_L76K)
    on_L76K = true;
    Serial.printf("[GPS ]...set fix to L76K\n");
    return true;
  #elif defined(ENABLE_UBLOX)
    on_UBLOX = true;
    Serial.printf("[GPS ]...set fix to UBLOX\n");
    return true;
  #else

  Serial.printf("[GPS ]...Try to init L76K/UBLOX\n");
  ver = "";
  startTimeout = millis() + WAIT_DURATION;
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...clear NMEA-Buffer\n");

<<<<<<< HEAD
  while (GPSSerial.available()) {
    ver = ver + char(GPSSerial.read());

    if (millis() > startTimeout) {
=======
    meshcom_wdt_feed();   // N-25: bis zu WAIT_DURATION = 2000 ms

    if ((int32_t)(millis() - startTimeout) > 0) { // RC-Buffer muss nach WAIT_DURATION leer sein
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
      Serial.printf("[GPS_ERR] wait stop NMEA timeout!\n");
      return false;
    }
  }

  if (bGPSL76K)
  {
    Serial.printf("[GPS ]...set L76K GNSS\n");
    on_L76K = true;
    SetupL76K();
    return true;
  }

  if (bGPSUBLOX)
  {
    Serial.printf("[GPS ]...set UBLOX\n");
    on_UBLOX = true;
    SetupUBLOX();
    return true;
  }
  
  Serial.printf("[GPS ]>>> $PCAS06,0*1B\n");
  WaitPause();
  GPSSerial.write("$PCAS06,0*1B\r\n");

  ver = readUBX();

  Serial.printf("[GPS ]<<< %s ...\n", ver.c_str());
  Serial.printf("check Input\n");

  if (ver.indexOf("TXT,01,01,02") >= 0) {
    Serial.printf("[GPS ]...L76K GNSS erfolgreich getestet\n");
    SetupL76K();
    on_L76K = true;
    return true;
  }

  if (ver.indexOf("TXT,01,01,01,PCAS") >= 0) {
    Serial.printf("[GPS ]...UBLOX connected\n");
    SetupUBLOX();
    on_UBLOX = true;
    return true;
  }

  Serial.printf("[GPS_ERR] unbekanntes GPS Modul\n");
  on_UBLOX = false;
  on_L76K = false;

  return false;

  #endif
}

void WZ_GPS_Deactivate() {
    #if defined(BOARD_TBEAM_1W)
        #if defined(HAS_GPS) && defined(GPS_EN_PIN)
            pinMode(GPS_EN_PIN, OUTPUT);
            digitalWrite(GPS_EN_PIN, LOW);
        #endif
    #endif
}

void WZ_GPS_Reset() {
    #if defined(BOARD_TBEAM_1W)
        #if defined(HAS_GPS) && defined(GPS_EN_PIN)
            pinMode(GPS_EN_PIN, OUTPUT);
            digitalWrite(GPS_EN_PIN, LOW);
            delay(200);
            digitalWrite(GPS_EN_PIN, HIGH);
            delay(100);
        #endif
    #endif

    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
        pinMode(PIN_VEXT_CTL, OUTPUT);
        digitalWrite(PIN_VEXT_CTL, VEXT_ENABLE);
        delay(10);

        pinMode(RST_GPS, OUTPUT);
        digitalWrite(RST_GPS, LOW);
        delay(100);
        digitalWrite(RST_GPS, HIGH);
    #endif
}

<<<<<<< HEAD
=======

/**
 * @brief automatische Baudrate Erkennung, L76K | UBLOX Erkennung, jeweils Parameter bei jedem Start setzen:
 * 
 */
// A-6: gpsDetected hat drei Schreiber -- detectBaudrate(), WZ_GPS_Init() und den
// "--gps off"-Zweig in command_functions.cpp. Deklariert ist es in
// loop_functions.cpp. Das ist redundant, aber heute widerspruchsfrei: die
// Erkennung setzt es, der Aufrufer bestaetigt oder verwirft es, das Kommando
// schaltet ab. Bewusst nicht zusammengefasst -- eine Umstellung auf einen
// einzigen Schreiber beruehrt den Kommandopfad und gehoert nicht in eine
// Aufraeumwelle ohne Verhaltensaenderung.
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
void WZ_GPS_Init()
{
  if(gpsInitDone)
      return;

  WZ_GPS_Reset();

  gpsInitDone = true;

  // GPS-03: Neue Sitzung, neuer Schaetzer.
  altFilterReset(&s_alt);
  s_altConvergedOnce = false;
  s_altLastMs = 0;
  altFusionReset(&s_altFusion);
  s_altFusionLastMs = 0;

  // GPS-11: new session, new position filter.
  posPipelineReset(&s_pos);

  Serial.printf("[GPS ]...Init GPIO RX=%d TX=%d\n", GPS_RX_PIN, GPS_TX_PIN);
  
  #if defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52)
  GPSSerial.setPins(GPS_RX_PIN, GPS_TX_PIN);
  #elif defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
  Serial1.setPins(GPS_RX_PIN, GPS_TX_PIN);
<<<<<<< HEAD
=======
  // A-8: Der ESP32-Zweig unten schliesst den Port vorsorglich, dieser nicht --
  // das Serial1.end() ist hier auskommentiert. Folge: "--gps on" und
  // "--gps reset" betreten auf T114/T-Echo Serial1.begin() erneut, ohne die
  // vorherige Instanz zu schliessen. Ob die nRF52-UARTE ein doppeltes begin()
  // vertraegt, ist aus diesem Repo nicht zu beantworten und wurde nicht auf
  // Hardware geprueft -- deshalb bleibt das Verhalten unveraendert und ist
  // hier nur benannt. Wer eines der beiden Boards auf der Bank hat: Re-Init
  // mehrfach ausloesen und pruefen, ob der Empfang danach noch laeuft.
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
  #else
  pinMode(GPS_RX_PIN, INPUT);
  pinMode(GPS_TX_PIN, OUTPUT);
  #endif

  GPSSerial.end();
  
  detectedBaud = detectBaudrate();
  
  if (detectedBaud > 0)
  {
    Serial.printf("[GPS ]...erkannte Baudrate: %ld\n", detectedBaud);

    #if defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52) or defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    GPSSerial.begin(detectedBaud);
    #else
    GPSSerial.begin(detectedBaud,SERIAL_8N1,s_gpsRxPin,s_gpsTxPin);
    #endif

    gpsDetected = true;

    if (GPSprobe())
    {
      if(on_L76K)
        Serial.printf("[GPS ]...L76K erkannt\n");
      if(on_UBLOX)
        Serial.printf("[GPS ]...UBLOX erkannt\n");
    }
  }
  else
  {
    Serial.println("[GPS_ERR] Erkennung fehlgeschlagen (Timeout oder kein Signal)");
    gpsDetected = false;
  }
}

<<<<<<< HEAD
int WZ_GPS_Loop() {

    int igps = POSINFO_INTERVAL;

    if(iGPSDEBUG > 2)
    {
      Serial.printf("[GPS ]...igps: %i\n", igps);
    }

    if (!gpsDetected) return igps;

    NMEAlineIndex = 0;
    memset(msg_text, 0x00, maxNMEAline);
=======

/**
 * @brief GPS-01: UART leeren und in den Parser fuettern. In JEDEM
 *        loop()-Durchlauf aufrufen.
 *
 * Der Ringpuffer der Arduino-UART fasst 256 Byte. Bei 38400 Baud liefert ein
 * Modul das in rund 65 ms; die Auswertung in WZ_GPS_Loop() laeuft aber nur
 * alle gps_refresh_intervall Sekunden. Wer erst dort liest, verliert den
 * groessten Teil jeder Sekunde an Ueberlauf -- und ein Ueberlauf mitten im
 * Satz erzeugt zusammengesetzte Zeilen, die die NMEA-Pruefsumme zufaellig
 * passieren koennen. Deshalb ist das Leeren vom Auswerten getrennt.
 */
void WZ_GPS_Feed()
{
    if (!gpsDetected)
        return;
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5

    while (GPSSerial.available())
    {
        int ic = GPSSerial.read();

        if (gps.encode(char(ic))) { updateGPSdata = true; }

        // NMEA-Echo. msg_text ist der globale Kommandopuffer -- diese Schleife
        // laeuft in jedem loop()-Durchlauf, ein memset() darauf waere nicht
        // vertretbar. Ab Debugstufe 3 wird zeilenweise gesammelt und bei '\n'
        // genau einmal ausgegeben; darunter bleiben msg_text und
        // NMEAlineIndex vollstaendig unberuehrt.
        if(iGPSDEBUG > 2)
        {
<<<<<<< HEAD
          if (NMEAlineIndex < (int)maxNMEAline-2) {
              msg_text[NMEAlineIndex] = char(ic);
              NMEAlineIndex++;
          }
=======
            if(ic != '\r' && ic != '\n' && NMEAlineIndex < (int)(maxNMEAline) - 2)
            {
                msg_text[NMEAlineIndex] = char(ic);
                NMEAlineIndex++;
            }

            if(ic == '\n' || NMEAlineIndex >= (int)(maxNMEAline) - 2)
            {
                if(NMEAlineIndex > 0)
                {
                    msg_text[NMEAlineIndex] = 0x00;
                    Serial.printf("[GPS ]...NMEA: %s\n", msg_text);
                }

                NMEAlineIndex = 0;
            }
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
        }
    }
}

/**
 * @brief Auswertung des zuletzt Gelesenen. Laeuft auf dem eigenen Takt
 *        (gps_refresh_intervall).
 *
 * Das Leeren der UART liegt in WZ_GPS_Feed(); hier wird nur noch bewertet,
 * was der Parser inzwischen zusammengesetzt hat, sobald updateGPSdata gesetzt
 * ist.
 */
int WZ_GPS_Loop() {

    int igps = POSINFO_INTERVAL;

    if(iGPSDEBUG > 2)
    {
      Serial.printf("[GPS ]...igps: %i\n", igps);
    }

    if (!gpsDetected) return igps;

    if (updateGPSdata)
    {
<<<<<<< HEAD
        if(iGPSDEBUG > 2)
        {
            Serial.printf("[GPS ]...NMEABuffer size:%i\n%s\n", NMEAlineIndex, msg_text);
        }

=======
        // GPS-Daten in unsere Struktur uebertragen
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
        gpsData.valid      = gps.location.isValid();
        // GPS-11: isUpdated() VOR lat()/lng() lesen (die Zugriffe loeschen das Flag, siehe GPS-03/F6).
        bool posNew        = gps.location.isUpdated();
        gpsData.latitude   = gps.location.lat();
        gpsData.longitude  = gps.location.lng();

        // GPS-03/F6: isUpdated() muss VOR meters() gelesen werden -- der
        // Zugriff auf den Wert loescht das Flag. updateGPSdata setzt jeder
        // beliebige Satz; ohne diese Abfrage speist ein GGA mit Fixqualitaet 0
        // oder leerem Hoehenfeld den alten Wert erneut in den Filter und
        // schrumpft P auf einer Stichprobe ohne Informationsgehalt.
        bool altNew        = gps.altitude.isUpdated();
        gpsData.altitude   = gps.altitude.meters();
        gpsData.satellites = gps.satellites.value();
        gpsData.hdop       = gps.hdop.hdop();
        gpsData.speed_kmh  = gps.speed.kmph();
        gpsData.course     = gps.course.deg();
        gpsData.age_ms     = gps.location.age();

        if (gps.date.isValid()) {
            gpsData.year  = gps.date.year();
            gpsData.month = gps.date.month();
            gpsData.day   = gps.date.day();
        }

        if (gps.time.isValid()) {
            gpsData.hour   = gps.time.hour();
            gpsData.minute = gps.time.minute();
            gpsData.second = gps.time.second();
        }

        updateGPSdata = false;

        posinfo_satcount = gpsData.satellites;
        fposinfo_hdop= gpsData.hdop;

        bool has_gnss_location=false;

        // GPS-02: HDOP und Satellitenzahl sagen nichts darueber aus, ob der
        // Satz UNVERSEHRT ist. Ein aus zwei Haelften zusammengesetzter Satz
        // kann die Pruefsumme zufaellig passieren und liefert dann Null-Insel
        // oder einen unmoeglichen Kalender. Solche Stichproben nehmen ab hier
        // den bestehenden Zweig ohne Fix.
        bool bPlausible = gpsSamplePlausible(gpsData.latitude, gpsData.longitude, gpsData.altitude,
                                             (int)gpsData.year, (int)gpsData.month, (int)gpsData.day);

        if ((fposinfo_hdop < 6.0) && (posinfo_satcount > 5) && bPlausible)
        {
            has_gnss_location = true;
            posinfo_fix = true;
        }
        else
        {
            if((fposinfo_hdop < 6.0) && (posinfo_satcount > 5) && !bPlausible)
            {
                if(s_gpsRejectCount < 0xFFFF)
                    s_gpsRejectCount++;

                if(iGPSDEBUG > 0)
                    printfdeb("[GPS ]...reject: lat:%.6lf lon:%.6lf date:%04d.%02d.%02d n:%u\n",
                              gpsData.latitude, gpsData.longitude,
                              (int)gpsData.year, (int)gpsData.month, (int)gpsData.day,
                              (unsigned int)s_gpsRejectCount);
            }

            posinfo_fix = false;
        }

        if (WZ_GPS_HasFix() && has_gnss_location)
        {
<<<<<<< HEAD
            if(gpsData.year > 2023)
=======
            // time -> variables
            //
            // GPS-02/F1: Bei einem gespleissten RMC kann der Datumsteil heil
            // durchkommen, waehrend der Zeitteil zerstoert ist ("1834" wird zu
            // 00:18:34, "999999.99" zu h=99). mktime() nimmt beides
            // widerspruchslos an -- nur eine eigene Bereichspruefung faengt es
            // ab, bevor die Systemzeit verstellt wird.
            if(gpsData.year > 2023 && gps.time.isValid()
               && gpsDatePlausible((int)gpsData.year, (int)gpsData.month, (int)gpsData.day)
               && gpsTimePlausible((int)gpsData.hour, (int)gpsData.minute, (int)gpsData.second))
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
            {
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"GPS");
            }

            meshcom_settings.node_date_year = MyClock.Year();
            meshcom_settings.node_date_month = MyClock.Month();
            meshcom_settings.node_date_day = MyClock.Day();
        
            meshcom_settings.node_date_hour = MyClock.Hour();
            meshcom_settings.node_date_minute = MyClock.Minute();
            meshcom_settings.node_date_second = MyClock.Second();

<<<<<<< HEAD
            double dlat, dlon;
=======

            // position -> variables
            // GPS-11: Das Filter (und die Gitterhaltung) laeuft einmal je neuem Fix; ohne neuen Fix
            // bleiben node_lat/node_lon wie sie sind.
            if(posNew)
            {
                double olat, olon;
                // isValid(), not isUpdated(): sticky over a cycle, speed/course were read above (:1063)
                bool velValid = gps.speed.isValid() && gps.course.isValid();
                float spd = gpsData.speed_kmh / 3.6f;
>>>>>>> c0df164372fac816d11a74c06deaf7e9b9b6cc7c

                enum PosFilterResult pr = posPipelineFix(&s_pos, millis(), gpsData.latitude, gpsData.longitude,
                                                         (float)gpsData.hdop, velValid, spd, gpsData.course,
                                                         bDisplayTrack ? POS_KF_MODE_TRACK : POS_KF_MODE_FIXED,
                                                         &olat, &olon);

                posPipelineStore(olat, olon, &meshcom_settings.node_lat, &meshcom_settings.node_lon,
                                 &meshcom_settings.node_lat_c, &meshcom_settings.node_lon_c);

                if(iGPSDEBUG > 1 && pr != POS_KF_SKIP && gpsPosFilterEnabled())
                {
                    double klat, klon;
                    posFilterGet(&s_pos.filter, &klat, &klon);
                    printfdeb("[GPS ]pos raw:%.6f,%.6f kf:%.6f,%.6f held:%.6f,%.6f hdop:%.1f sig:%.1f rej:%u spd:%.2f crs:%.1f st:%s nm:%u\n",
                              gpsData.latitude, gpsData.longitude, klat, klon, olat, olon,
                              gpsData.hdop, (double)posFilterSigmaM(&s_pos.filter), (unsigned)s_pos.filter.rejects,
                              (double)spd, (double)gpsData.course,
                              posFilterIsStill(&s_pos.filter) ? "still" : "moving", (unsigned)s_pos.filter.n_moving);
                }
            }

            // GPS-03: Die Rohhoehe eines Consumer-Empfaengers streut um
            // mehrere Meter. Im Ruhezustand glaettet ein skalarer
            // Kalman-Filter das; in TRACK bewegt sich der Knoten und eine
            // Zeitkonstante von Minuten waere dort ein Fehler.
            if(bDisplayTrack)
            {
                altFilterReset(&s_alt);
                s_altConvergedOnce = false;
                s_altLastMs = 0;
                altFusionReset(&s_altFusion);
                s_altFusionLastMs = 0;

                meshcom_settings.node_alt = (int)gpsData.altitude;
            }
            else
            {
                // GPS-03/F2: Das Prozessrauschen ist eine Rate. Die Auswertung
                // laeuft auf nRF52 im Sekundentakt, auf ESP32 im
                // Dreisekundentakt; ohne dt waere die Zeitkonstante dort ein
                // Drittel. F6: nur eine WIRKLICH neue Hoehe darf einspeisen.
                if(altNew)
                {
                    uint32_t nowMs = millis();
                    uint32_t dtMs  = (s_altLastMs == 0) ? ALT_KF_DT_REF_MS : (nowMs - s_altLastMs);
                    s_altLastMs    = nowMs;

                    if(altFilterUpdate(&s_alt, (float)gpsData.altitude, dtMs))
                    {
                        float altOut = s_alt.x;

                        #if defined(ENABLE_BMX280)
                        // GPS-05b: Der Kalman-Schaetzer liefert den langsamen
                        // Anteil, das Barometer die Form der letzten Minuten.
                        // Der absolute Anker des Barometers (eine einzige
                        // GPS-Stichprobe, GPS-08) kuerzt sich im Hochpass
                        // heraus. Ohne scharfe Druckreferenz bleibt es beim
                        // reinen Kalman-Wert, damit Boards ohne Sensor und die
                        // erste Minute nach dem Boot unveraendert laufen.
                        if((bBMPON || bBMEON) && fBasePress != 0.0f)
                        {
                            float baroAlt = getPressALTf();

                            if(baroAlt != 0.0f)
                            {
                                uint32_t fdtMs = (s_altFusionLastMs == 0) ? 0 : (nowMs - s_altFusionLastMs);
                                s_altFusionLastMs = nowMs;

                                altOut = altFusionUpdate(&s_altFusion, s_alt.x, baroAlt, fdtMs);

                                if(iGPSDEBUG > 1)
                                    printfdeb("[GPS ]...alt fused: %.1f m (kf %.1f baro %.1f)\n",
                                              (double)altOut, (double)s_alt.x, (double)baroAlt);
                            }
                        }
                        #endif

                        meshcom_settings.node_alt = (int)lroundf(altOut);
                    }
                }

                // Flanke: erst ab hier ist die Hoehe gut genug, um die
                // barometrische Referenz darauf festzunageln.
                if(!s_altConvergedOnce && altFilterConverged(&s_alt))
                {
                    s_altConvergedOnce = true;

                    baroBaseRelatch(s_alt.x);

                    if(iGPSDEBUG > 0)
                        printfdeb("[GPS ]...alt converged: %d m (P=%.1f)\n",
                                  (int)lroundf(s_alt.x), (double)s_alt.P);
                }
            }

            if(meshcom_settings.node_alt < 0)
                meshcom_settings.node_alt = 0;

            posinfo_age = gpsData.age_ms;

            #ifdef ESP32
            // Without a fix the node sends the stored position, so the fix is saved
            // (at most every 15 minutes) and survives a reboot.
            static unsigned long lastPosSave = 0;
            if(lastPosSave == 0 || (millis() - lastPosSave) >= 15 * 60 * 1000UL)
            {
                save_position();
                lastPosSave = millis();
            }
            #endif

            // GPS-11: war cround4abs(roh), jetzt die gespeicherten (gefilterten) Betraege
            igps = setSMartBeaconing(meshcom_settings.node_lat, meshcom_settings.node_lon);
        }
        else
        {
<<<<<<< HEAD
            if(gpsData.year > 2024)
=======
            // time -> variables
            // GPS-02/F1: gleiche Bereichspruefung wie im Fix-Zweig -- dieser
            // Pfad nimmt gerade die Stichproben auf, die das
            // Plausibilitaets-Gate verworfen hat.
            if(gpsData.year > 2024 && gps.time.isValid()
               && gpsDatePlausible((int)gpsData.year, (int)gpsData.month, (int)gpsData.day)
               && gpsTimePlausible((int)gpsData.hour, (int)gpsData.minute, (int)gpsData.second))
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
            {
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"GPS");
                
                meshcom_settings.node_date_year = MyClock.Year();
                meshcom_settings.node_date_month = MyClock.Month();
                meshcom_settings.node_date_day = MyClock.Day();
            
                meshcom_settings.node_date_hour = MyClock.Hour();
                meshcom_settings.node_date_minute = MyClock.Minute();
                meshcom_settings.node_date_second = MyClock.Second();
            }

            posinfo_direction = 0;
            posinfo_distance = 0;
            posinfo_age = 0;

            igps = POSINFO_INTERVAL;
        }
    }

    return igps;
}

<<<<<<< HEAD
=======
/**
 * @brief GPS-03: Hoehenschaetzer auf einen bekannten Wert setzen (--setalt).
 *
 * Der Wert ist ein Startpunkt, keine Festlegung: das GPS verfeinert danach
 * weiter. Die barometrische Referenz wird sofort nachgezogen, weil der
 * Bediener hier mehr weiss als der Empfaenger.
 */
void WZ_GPS_AltSeed(float alt)
{
    altFilterSeed(&s_alt, alt);
    s_altConvergedOnce = false;
    s_altLastMs        = 0;
    altFusionReset(&s_altFusion);
    s_altFusionLastMs  = 0;

    baroBaseRelatch(alt);
}

/**
 * @brief GPS-03: true, sobald die Kovarianz unter ALT_KF_P_CONV liegt.
 */
bool WZ_GPS_AltConverged()
{
    return altFilterConverged(&s_alt);
}

/**
 * @brief
 *
 * @return true | false
 */
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
bool WZ_GPS_HasFix() {
    return gpsInitDone && gpsData.valid && gpsData.age_ms < 5000;
}

String WZ_GPS_GetMaidenhead() {
    if (!WZ_GPS_HasFix()) return "------";

    double lon = gpsData.longitude + 180.0;
    double lat = gpsData.latitude + 90.0;

    char loc[7];
    loc[0] = 'A' + (int)(lon / 20);
    loc[1] = 'A' + (int)(lat / 10);
    loc[2] = '0' + (int)(fmod(lon, 20) / 2);
    loc[3] = '0' + (int)(fmod(lat, 10));
    loc[4] = 'a' + (int)(fmod(lon, 2) * 12);
    loc[5] = 'a' + (int)(fmod(lat, 1) * 24);
    loc[6] = '\0';

    return String(loc);
}

<<<<<<< HEAD
#endif // ENABLE_GPS
=======

// Viele Module starten mit 9600, min. 4800 max. 115200
// da aber grundsätzlich die Baudrate auf 38400 umgestellt werden soll,
// wird mit dieser der Check gestartet

/**
 * @brief Baudrate-Erkennung durch Ausprobieren
 * @todo mit $PCAS06 stimulieren
 * @todo nach "$" sammeln & auf if (indexOf("TXT,01,01,") >= 0) abfragen
 * @todo mit $PCAS03 Sätze reaktivieren
 * 
 * @return gpsInitDone = true | false
 */
/*
void WZ_L76Kreset() {
  gpsInitDone = false;
  Serial.printf("[GPS ]...Init auf GPIO RX=%d TX=%d\n", GPS_RX_PIN, GPS_TX_PIN);

  // Baudrate-Erkennung: Jede Baudrate kurz ausprobieren
  for (size_t i = 0; i < GPS_BAUD_COUNT; i++) {
    GPSSerial.begin(GPS_BAUDS[i], SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    Serial.printf("[GPS ]...test %lu Baud...\n", GPS_BAUDS[i]);

    uint32_t start = millis();
    bool found = false;

    // auf gueltige NMEA-Daten warten & sammeln
    while (millis() - start < WAIT_DURATION) {
      while (GPSSerial.available()) {
        char c = GPSSerial.read();
        USBSerial.print(c);
        if ((c == '$')) {  // NMEA-Satz beginnt immer mit '$'
          // sammeln beginnen
        }
      }
    }

    Serial.println("");
    if (gps.charsProcessed() > 10) {
      Serial.printf("[GPS ]...found %lu Baud (%lu chars)\n",
                        GPS_BAUDS[i], gps.charsProcessed());
      gpsInitDone = true;
      return;
    }

    GPSSerial.end();
  }

  USBSerial.printf("[GPS ]...not GPS-Modul found\n");
  gpsInitDone = false;
}
*/



#endif // ENABLE_GPS

// ---------------------------------------------------------------------------
// GPS-04: barometrische Referenzhoehe
//
// Die Drucksensoren rechnen ihren Messwert mit einer Basishoehe auf
// Meeresniveau um und nageln diese Basis beim ersten Aufruf fest. Mit GPS ist
// der erste Wert der erste Rohfix -- also genau der schlechteste, den die
// Sitzung zu bieten hat. Die beiden Helfer verschieben das: gelatcht wird
// erst, wenn der Hoehenschaetzer konvergiert ist, und --setalt zieht die
// Referenz sofort nach.
//
// Beide Funktionen sind auf JEDEM Board uebersetzt -- ein Board kann einen
// Drucksensor ohne GPS haben. Ohne ENABLE_GPS erlaubt der Latch wie bisher
// den ersten Wert.
// ---------------------------------------------------------------------------

void baroBaseRelatch(float alt)
{
    #if defined(ENABLE_BMX280)
    fBaseAltidude = alt;
    #endif

    #if defined(ENABLE_BMX680)
    fBaseAltidude680 = alt;
    #endif

    #if !defined(ENABLE_BMX280) && !defined(ENABLE_BMX680)
    (void)alt;   // kein Drucksensor an Bord
    #endif
}

bool baroBaseLatchAllowed()
{
    #if defined(ENABLE_GPS)
    // In TRACK laeuft kein Schaetzer (bewegter Knoten); dort gilt wie bisher
    // der erste Wert, sonst wuerde die Referenz nie gesetzt.
    //
    // GPS-04/F4: Zurueckgehalten wird nur, solange ein Fix vorliegt und der
    // Schaetzer noch nicht konvergiert ist. Ohne WZ_GPS_HasFix() haelt ein
    // abgeschatteter WX-Knoten, der nie fixt, fBaseAltidude fuer immer auf 0
    // und meldet QFE als QNH -- vor dem Patch hat dort der gespeicherte
    // node_alt gelatcht. Der erste getPressASL()-Aufruf faellt ausserdem auf
    // t~60 s, also vor TTFF. Die Konvergenzflanke latcht spaeter nach.
    if(bGPSON && gpsDetected && !bDisplayTrack && WZ_GPS_HasFix())
        return WZ_GPS_AltConverged();
    #endif

    return true;
}
>>>>>>> 58b25090db4751d94b5cefd5f430ddc53a0347b5
