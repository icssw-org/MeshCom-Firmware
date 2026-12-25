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
#include "pin_board.h"   // pinBoardClaimed()
#include "clock_valid.h"   // LIVE-HAZ-01: build-year clock validity
#include "cet_restamp.h"   // CET-RESTAMP-01: gpsStampFromSentence(), gpsStampNowMs(), GPS_NMEA_LATENCY_MS

// The three T-Decks: GSV on and a larger receive buffer
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
#define GPS_TDECK 1
#endif

// GSV (satellites in view) feeds the graphic GPS page: Heltec T114 and the T-Decks
#if defined(BOARD_HELTEC_T114) || defined(GPS_TDECK)
#define GPS_SKY_FEED 1
#include "gps_skyplot.h"   // GSV parser for the GPS page
#endif

// T-Decks: with GSV on, the default 256 B UART RX buffer overflows within ~70 ms at 38400 baud
// while LVGL renders. setRxBufferSize() only works on a stopped port, hence end() first (no-op if not started).
#if defined(GPS_TDECK)
#define GPS_RXBUF_PREPARE() do { GPSSerial.end(); GPSSerial.setRxBufferSize(2048); } while(0)
#else
#define GPS_RXBUF_PREPARE() do { } while(0)
#endif

#include "gps_filter.h"
#include "hex_digit.h"
#include "alt_fusion.h"
#include "alt_qnh.h"     // ALT_UNSET, altKnown, altStoreDue (ALT-QNH wave 6)
#include "pos_pipeline.h"
#include "node_position.h"   // nodeSignedLat/Lon for SmartBeaconing (#1279)

#if defined(ENABLE_BMX280)
#include "bmx280.h"
#endif
#if defined(ENABLE_BMX680)
#include "bme680.h"   // bme680BaseSet() (ALT-QNH wave 6)
#endif
#if defined(ENABLE_BMP390)
#include "bmp390.h"   // bmp390BaseSet() (ALT-QNH wave 6b rework: /F= means the same on every sensor)
#endif

#include "printfdeb_functions.h"
#include "mesh_log.h"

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

// ---------------------------------------------------------------------------
// ALT-QNH wave 6: stored vs live altitude (all boards, with or without GPS).
//
// meshcom_settings.node_alt is the STORED altitude only (typed, or GPS-stored by altStoreDue()); ALT_UNSET (-1)
// = not set. The GPS paths write the static live value below, never node_alt. nodeAltNow() is what every
// consumer (QNH, /A=, WX page) reads. The Kalman filter is deliberately NOT seeded from the stored altitude at
// boot: a node that was carried elsewhere would fight a wrong prior (the filter gate would reject the first
// samples). Until the GPS settles, nodeAltNow() simply returns the stored value, so QNH works right after boot.
// ---------------------------------------------------------------------------
static int      s_altLive = ALT_UNSET;
static bool     s_altLiveSettled = false;
static float    s_baroBaseAlt = 0.0f;       // last altitude pushed through baroBaseRelatch()
static bool     s_baroBaseKnown = false;
static uint32_t s_altStoreLastMs = 0;
static bool     s_altStoredOnce = false;

#if defined(ESP32)
void save_node_alt(void);                   // esp32_flash.cpp: the altitude key only
#elif defined(NRF52_SERIES)
bool save_settings(void);                   // nrf52_flash.cpp: keyed store, rewritten whole (at most hourly here)
#endif

// Persist the settled GPS altitude into node_alt when altStoreDue() says so (>5 m moved, >= 1 h apart, settled).
// Called from nodeAltLiveSet() ONLY: every GPS path (WZ_GPS_Loop, RAK getGPS, T-Deck Pro) stores through this one place.
static void nodeAltStoreCheck(void)
{
    const uint32_t now = (uint32_t)millis();
    if(!altStoreDue(meshcom_settings.node_alt, s_altLive, s_altLiveSettled, s_altStoreLastMs, s_altStoredOnce, now))
        return;

    meshcom_settings.node_alt = s_altLive;
    s_altStoredOnce = true;
    s_altStoreLastMs = now;

    // Boards without the Kalman relatch (RAK, T-Deck Pro): the barometer follows the stored altitude.
    if(!s_baroBaseKnown || abs(s_altLive - (int)lroundf(s_baroBaseAlt)) > ALT_STORE_MIN_DELTA_M)
        baroBaseRelatch((float)s_altLive);

    #if defined(ESP32)
    save_node_alt();
    #elif defined(NRF52_SERIES)
    save_settings();
    #endif
}

static void nodeAltLiveApply(int alt_m, bool settled)
{
    if(alt_m == ALT_UNSET)
        alt_m = 0;                          // a live -1 must never read as "not set"
    s_altLive = alt_m;
    s_altLiveSettled = settled;
}

void nodeAltLiveSet(int alt_m, bool settled)
{
    nodeAltLiveApply(alt_m, settled);
    nodeAltStoreCheck();
}

// TRACK mode: raw per-fix altitude, shown and used live but never stored (raw noise > 5 m would write hourly).
static inline void nodeAltLiveShow(int alt_m)
{
    nodeAltLiveApply(alt_m, true);
}

// Averaged GPS paths without the Kalman filter (RAK tinyGPS, T-Deck Pro): one EMA state, reset by nodeAltLiveReset()
// so a typed altitude reseeds the average instead of being overwritten by the old one.
static int s_altEma = ALT_UNSET;
static int s_altEmaFixes = 0;

void nodeAltEmaFeed(int sample_m)
{
    bool settled = false;
    s_altEma = altEmaStep(s_altEma, meshcom_settings.node_alt, sample_m, &s_altEmaFixes, &settled);
    nodeAltLiveSet(s_altEma, settled);
}

void nodeAltLiveReset(void)
{
    s_altLive = ALT_UNSET;
    s_altLiveSettled = false;
    s_altEma = ALT_UNSET;
    s_altEmaFixes = 0;
}

int nodeAltNow(void)
{
    if(s_altLiveSettled)
        return s_altLive;
    return meshcom_settings.node_alt;
}

#ifdef ENABLE_GPS

bool on_L76K;
bool on_UBLOX;

//SFE_UBLOX_GNSS myGPS;

#if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
extern Uart Serial1;
#elif defined(GPS_SOFTWARE_SERIAL)
no more in use
#else
// Eigene UART fuer GPS -- NICHT Serial0 (ist USB-CDC)!
// Serial1 auf die GPS-Pins legen
static HardwareSerial GPSSerial(1);  // UART1
#endif

// UART the GPS module hangs on (same call forms on both)
#if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
#define GPS_UART Serial1
#else
#define GPS_UART GPSSerial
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
            int v = mcHexVal(ch);
            if(v < 0) { nc->state = 0; break; }
            nc->want = (uint8_t)(v << 4);
            nc->state = 3;
            break;
        }

        case 3:
        {
            int v = mcHexVal(ch);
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

    for(int iGpsBaud=0; iGpsBaud < (int)GPS_BAUD_COUNT && ipos < 0; iGpsBaud++)
    {
        #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
        Serial1.begin(GPS_BAUDS[iGpsBaud]);
        Serial1.flush();
        #else
        GPS_RXBUF_PREPARE();
        GPSSerial.begin(GPS_BAUDS[iGpsBaud], SERIAL_8N1, s_gpsRxPin, s_gpsTxPin);
        GPSSerial.flush();
        #endif

        if (iGpsBaud == 0)
        {
            GPS_UART.write(0xFF);   // a module left in backup (--gps off, deep sleep) wakes on this edge
            delay(500);
        }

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
            // Die innere Schleife war unbegrenzt: bei einem dauerhaft
            // sendenden Modul bleibt available() beliebig lange wahr. Sie
            // erbt jetzt dasselbe 1500-ms-Fenster wie die äußere.
            while (GPS_UART.available() && (millis() - start < 1500) && !bFrameOK)
            {
                c = char(GPS_UART.read());

                // Pruefsumme ueber den ROHEN Strom -- der Filter unten laesst
                // '.' und '-' nicht durch, beide stehen in jedem realen Satz.
                if(nmeaCheckFeed(&nmeaCheck, c))
                    bFrameOK = true;

                // A-Z 0-9 $ , * CR LF
                if((c >='A' && c <='Z') || (c >='0' && c<= '9') || c=='!' || c=='$' || c=='*' || c==',' || c=='\\' || c==0x0A || c==0x0D)
                {
                  if(iGPSDEBUG == 3)
                  {
                      // TODO: nicht einzeln ausgeben, sondern sammeln in LineBuffer
                      // und erst ausgeben, wenn ein Satz vollständig ist \r\n
                      if (NMEAlineIndex < (int)maxNMEAline-2) {
                          msg_text[NMEAlineIndex] = c;
                          NMEAlineIndex++;
                      }
                  }

                  GPS_BAUDS_RX[iGpsBaud]++;
                }
            }
        }


        GPS_UART.end();

        if(bFrameOK)
            ipos = iGpsBaud;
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
        mlog('I', "gps.detect what=pins why=retry rx_pin=%d tx_pin=%d",
             (int)GPS_RX_PIN, (int)GPS_TX_PIN);

        s_gpsRxPin = GPS_FALLBACK_RX_PIN;
        s_gpsTxPin = GPS_FALLBACK_TX_PIN;
        pinMode(s_gpsRxPin, INPUT);
        pinMode(s_gpsTxPin, OUTPUT);

        ipos = gpsScanBauds();

        if(ipos >= 0)
        {
            mlog('I', "gps.detect what=pins why=swapped rx_pin=%d tx_pin=%d",
                 (int)s_gpsRxPin, (int)s_gpsTxPin);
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
        mlog('I', "gps.detect what=nmea why=found baud=%lu chars=%i took_ms=%lu",
             GPS_BAUDS[ipos], GPS_BAUDS_RX[ipos], (unsigned long)(millis() - tScan));

        gpsDetected = true;

        return GPS_BAUDS[ipos];
    }

    // Kein einziger Satz mit gueltiger Pruefsumme: kein Modul, falsch
    // verkabelt oder stumm. Frueher lieferte hier der Argmax ueber die
    // Zeichenzaehler eine Phantom-Baudrate (B-15) und der Aufrufer lief in
    // GPSprobe() gegen nichts.
    mlog('E', "gps.fail why=no_nmea n=%d took_ms=%lu",
         (int)GPS_BAUD_COUNT, (unsigned long)(millis() - tScan));

    return 0;
}
/* 9600 
unsigned long new_baud = 9600;
// B5 62 06 00 14 00 01 00 00 00 D0 08 00 00 80 25 00 00 07 00 02 00 00 00 00 00 A1 AF
const uint8_t UBX_CFG_PRT[] = {
0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x80, 0x25, 0x00, 0x00, 0x07, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA1, 0xAF
};
*/


/* 38400 */
unsigned long new_baud = 38400;
// B5 62 06 00 14 00 01 00 00 00 D0 08 00 00 00 96 00 00 07 00 02 00 00 00 00 00 92 8A
const uint8_t UBX_CFG_PRT[] = {
0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x00, 0x96, 0x00, 0x00, 0x07, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x92, 0x8A
};


/* 115200
unsigned long new_baud = 115200;
// B5 62 06 00 14 00 01 00 00 00 D0 08 00 00 00 C2 01 00 07 00 02 00 00 00 00 00 BF 78
const uint8_t UBX_CFG_PRT[] = {
0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x00, 0xC2, 0x01, 0x00, 0x07, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0xBF, 0x78
};
*/



void sendUBX_CFG_PRT() {  // Binäres Paket senden


  for (int i = 0; i < (int)sizeof(UBX_CFG_PRT); i++)
  {
    GPS_UART.write(UBX_CFG_PRT[i]);
  }
  delay(100); // Kurze Pause für das Modul
}

//B5 62 06 08 06 00 E8 03 01 00 01 00 01 39
const uint8_t UBX_CFG_RATE[] = {
  0xB5, 0x62,   // Header (sync)
  0x06, 0x08,   // Class, ID
  0x06, 0x00,   // Length (2 bytes, Little Endian)
  0xE8, 0x03,   // üayload
  0x01, 0x00,
  0x01, 0x00,
  0x01, 0x39    // CH_A, CH_B
};

void sendUBX_CFG_RATE() {  // Binäres Paket senden


  for (int i = 0; i < (int)sizeof(UBX_CFG_RATE); i++)
  {
    GPS_UART.write(UBX_CFG_RATE[i]);
  }
  delay(100); // Kurze Pause für das Modul
}

const uint8_t UBX_MON_VER[] = {  // Size 8, swVersion, hwVersion
  0xB5, 0x62,             // Header (sync)
  0x0A, 0x04,             // Class, ID
  0x00, 0x00,             // Length (2 Bytes, Little Endian)
  0x0E, 0x34              // CK_A, CK_B
};

void sendUBX_MON_VER() {  // Binäres Paket senden
  

  #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
  Serial1.write(UBX_MON_VER, sizeof(UBX_MON_VER));
  #else
  for (int i = 0; i < sizeof(UBX_MON_VER); i++)
  {
    GPSSerial.write(UBX_MON_VER[i]);
  }
  #endif
   delay(100); // Kurze Pause für das Modul
}

//<- B5 62 06 09 0D 00 00 00 00 00 FF FF 00 00 00 00 00 00 17 31 BF
const uint8_t UBX_CFG_CFG[] = {  // Size 21, 'Configuration'
  0xB5, 0x62,             // Header (sync)
  0x06, 0x09,             // Class, ID
  0x0D, 0x00,             // Length (2 Bytes, Little Endian)
  0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0x17,
  0x31, 0xBF              // CK_A, CK_B
};

void sendUBX_CFG_CFG() {  // Binäres Paket senden
  
  
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
  Serial1.write(UBX_CFG_CFG, sizeof(UBX_CFG_CFG));
  #else
  for (int i = 0; i < sizeof(UBX_CFG_CFG); i++)
  {
    GPSSerial.write(UBX_CFG_CFG[i]);
  }
  #endif
  delay(100); // Kurze Pause für das Modul
}

String readUBX() {
  startTimeout = millis() + 500;
  ver = "";
  while ((int32_t)(millis() - startTimeout) < 0) {
    // N-25/B-9: Das Timeout wird bei JEDEM empfangenen Byte neu gesetzt.
    // Gegen ein dauerhaft sendendes Modul hat diese Schleife daher keine
    // obere Schranke; ohne Fütterung reboot der Knoten mitten in der
    // GPS-Erkennung. Die Schranke selbst gehört noch gezogen (S2).
    meshcom_wdt_feed();
    while (GPS_UART.available()) {
      if (ver.length() > 500) { break; }  //TODO: mehr Zeichen für ganzen Versions-String
      ver = ver + char(GPS_UART.read());
      startTimeout = millis() + 500;  // retrigger timeout
    }
  }
  return ver;
}

String readUBXbin() {
  startTimeout = millis() + 500;
  ver = "";
    while ((int32_t)(millis() - startTimeout) < 0) {
    meshcom_wdt_feed();   // N-25/B-9: gleiches gleitendes Timeout wie readUBX()
    while (GPS_UART.available()) {
      int c = GPS_UART.read();

      if ((ver.length() > 500) || (c == 0x0D)) { break; }  //TODO: mehr Zeichen für ganzen Versions-String
      if (c == 0xB5) { c = 0x75; }
      if ((c < 0x20) || (c > 0x7E)) { c = 0x2E; }
      ver = ver + char(c);
      startTimeout = millis() + 500;  // retrigger timeout
    }
  }
  return ver;
}


void WaitPause() {
  meshcom_wdt_feed();   // N-25: die erste Schleife wartet bis zu 1000 ms
  startTimeout = millis() + 1000;
  while ((!GPS_UART.available()) && ((int32_t)(millis() - startTimeout) < 0)) { delay(5); } // auf Block von Zeichen warten
  startTimeout = millis() + 50;  // für Serial Sync Zeichenblock lesen und Pause von 50ms abwarten
  while ((int32_t)(millis() - startTimeout) < 0) {
    meshcom_wdt_feed();   // N-25: 50-ms-Timeout wird pro Byte neu gesetzt
    if (GPS_UART.available()) {
      GPS_UART.read();
      startTimeout = millis() + 50;  // retrigger timeout
    }
  }
}


/**
 * @brief auf 38400 Baud, 1s Rate, NMEA $GxGGA & $GxRMC umstellen
 * 
 */
// Hilfsfunktion zum Senden
void sendUBXCommand(String cmd)
{
  GPS_UART.println(cmd);
  delay(100); // Kurze Pause für das Modul
}

void SetupUBLOX()
{
  // ACHTUNG zu Beginn immer zuerst nur write Aktionen damit ein Modul das in einer 10Hz Rate sendet und nur auf 9600 baud steht umgestellt werdne kann
  // set baud new_baud
  sendUBX_CFG_PRT();

  // Baudrate von lokaler GPSSerial auf new_baud umstellen falls erforderlich
  if (detectedBaud != new_baud) {
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    Serial1.end();
    delay(250);
    Serial1.begin(new_baud);
    delay(250);
    #else
    GPSSerial.updateBaudRate(new_baud);
    delay(200);
    #endif
  }

  // 1. Alle Nachrichten (GSV) ausschalten, um Flut an Daten zu reduzieren
  #if defined(GPS_TDECK)
  // T-Deck: GSV on (UART1 rate 1) for the sky plot. GSV is ~1 kB/s and would saturate 9600 baud; the
  // guard follows the compile-time new_baud (38400 today). If the module stays at 9600 it cannot decode
  // this 38400 command, so GSV is never enabled on a slow link.
  if (new_baud >= 38400)
    sendUBXCommand("$PUBX,40,GSV,0,1,0,0,0,0*58");
  else
    sendUBXCommand("$PUBX,40,GSV,0,0,0,0,0,0*59");
  #else
  sendUBXCommand("$PUBX,40,GSV,0,0,0,0,0,0*59");
  #endif
  sendUBXCommand("$PUBX,40,VTG,0,0,0,0,0,0*5E");
  sendUBXCommand("$PUBX,40,GSA,0,0,0,0,0,0*4E");
  sendUBXCommand("$PUBX,40,GLL,0,0,0,0,0,0*5C");
  
  // 2. Nur GGA (Position) und RMC (Zeit/Datum/Speed) aktivieren
  sendUBXCommand("$PUBX,40,GGA,0,1,0,0,0,0*5B");
  sendUBXCommand("$PUBX,40,RMC,0,1,0,0,0,0*47");

  // set Rate to 1 sec
  sendUBX_CFG_RATE();

  // !!!ACHTUING!! hier noch baud-rate stellen aber zuerst testen und checksum setzen
  // Damit sauber auf NMEA only gesetzt wird
  //sendUBXCommand("$PUBX,41,1,0007,0002,38400,0*21"); // set UART1 to 38400 baud, send NMEA only

  //Save the current settings to flash and BBR
  sendUBX_CFG_CFG();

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
    mlog('I', "gps.detect what=version text=\"%s\"", ver.c_str());
  }
}

/**
 * @brief auf 38400 Baud, 1s Rate, NMEA $GxGGA & $GxRMC umstellen
 * 
 */
void SetupL76K() {
  // Initialize the L76K Chip, use GPS + GLONASS + GALILEO
  GPS_UART.write("$PCAS04,D,D,9*10\r\n");
  delay(250);
  // Wiederholrate 1s
  GPS_UART.write("$PCAS02,1000*2E\r\n");
  delay(250);
  // Switch to portable Mode
  GPS_UART.write("$PCAS11,0*1D\r\n");
  delay(250);
  // ask for only RMC and GGA
  #if defined(GPS_SKY_FEED)
  // T114 / T-Deck: GSV (satellites in view) in addition, for the graphic GPS page
  GPS_UART.write("$PCAS03,1,0,0,1,1,0,0,0,0,0,,,0,0*03\r\n");
  #else
  GPS_UART.write("$PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\r\n");
  #endif

  // Baudrate auf 38400 umstellen falls erforderlich
  if (detectedBaud != 38400) {
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    Serial1.write("$PCAS01,3*1F\r\n"); // set to new Baudrate 38400
    delay(250);
    Serial1.end();
    delay(250);
    Serial1.begin(38400);
    delay(250);
    Serial1.write("$PCAS00*01\r\n");  // save to Flash
    #else
    GPSSerial.write("$PCAS01,3*1F\r\n"); // set to new Baudrate 38400
    delay(250);
    GPSSerial.updateBaudRate(38400);
    GPSSerial.write("$PCAS00*01\r\n");  // save to Flash
    #endif

  }
}


/**
 * @brief check if L76K or UBLOX GPS-Modul,
 * @brief SetupL76K, SetupUBLOX
 * 
 * @return on_UBLOX = true || on_L76K = true || false 
 */
bool GPSprobe() {

  on_L76K = false;
  on_UBLOX = false;

  #if defined(ENABLE_L76K)
    on_L76K = true;
    mlog('I', "gps.detect what=l76k why=fix");
    return true;
  #elif defined(ENABLE_UBLOX)
    on_UBLOX = true;
    mlog('I', "gps.detect what=ublox why=fix");
    return true;
  #else

  ver = "";
  startTimeout = millis() + WAIT_DURATION;
  while (GPS_UART.available()) {  // clear RX-Buffer
    ver = ver + char(GPS_UART.read());

    meshcom_wdt_feed();   // N-25: bis zu WAIT_DURATION = 2000 ms

    if ((int32_t)(millis() - startTimeout) > 0) { // RC-Buffer muss nach WAIT_DURATION leer sein
      mlog('E', "gps.fail what=ublox_stop why=timeout");
      return false;
    }
  }

  // set device info
  // command --setl76k on
  // dient dazu um einen GPS-Modul L76K fix zu setzen
  if (bGPSL76K)
  {
    mlog('I', "gps.detect what=l76k why=setup");
    on_L76K = true;
    SetupL76K();
    return true;
  }

  // command --setublox on
  // dient dazu um einen GPS-Modul UBLOX fix zu setzen
  if (bGPSUBLOX)
  {
    // getestet auf UBLOX
    mlog('I', "gps.detect what=ublox why=setup");
    on_UBLOX = true;
    SetupUBLOX();
    return true;
  }
  
  // get device info
  WaitPause(); // Pause zwischen Blöcken erreicht
  GPS_UART.write("$PCAS06,0*1B\r\n");

  ver = readUBX();

  // bei L76K kommt: $GxTXT,01,01,02, ...
  // bei UBLOX kommt: $GxTXT,01,01,01,PCAS inv format (P || N)

  if (ver.indexOf("TXT,01,01,02") >= 0) {  // 02 = general information, zuvor startsWith
    mlog('I', "gps.detect what=l76k why=test_ok");
    SetupL76K();
    on_L76K = true;
    return true;
  }

  if (ver.indexOf("TXT,01,01,01,PCAS") >= 0) {  // 01 = warning message => no PCAS
    // getestet auf UBLOX
    mlog('I', "gps.detect what=ublox why=connected");
    SetupUBLOX();
    on_UBLOX = true;
    return true;
  }

  mlog('E', "gps.fail why=unknown text=\"%s\"", ver.c_str());
  on_UBLOX = false;
  on_L76K = false;

  return false;

  #endif
}


#endif // ENABLE_GPS (the power switching below is compiled on every board)

// GPS power switching, generic. Each variant describes in its configuration.h how its GPS is switched off
// (any subset of the following):
//   GPS_POWER_PIN + GPS_POWER_ON   dedicated enable switch; GPS_POWER_ON is the level for "on"
//   GPS_STANDBY_PIN                LOW = standby, released (INPUT) = run (L76K WAKEUP)
//   GPS_POWER_PMU 1                GPS rail on the PMU, chosen by chip model in pmuGpsRail()
// optional extras: GPS_WAKE_PIN (HIGH = run, LOW when off), GPS_RESET_PIN / RST_GPS (active LOW reset pulse of
// GPS_RESET_MS), GPS_POWER_SETTLE_MS (warm-up after power on, default 100), GPS_POWER_CYCLE_MS (opt-in: off-pulse
// before power on, WZ_GPS_Reset() only; T-Beam 1W 200 ms). GPS_TX_PIN and the reset pin are released (INPUT) while
// off so the unpowered module is not fed through its clamp diodes.
//
// Without a supply switch the rail is shared (LoRa, display, keyboard, WisBlock slots) or always on: a u-blox is
// sent to backup over its UART instead. An L76K without the WAKEUP pin keeps running, its protocol specification
// names no sleep command. Vision Master (GPS_SWITCH) is switched in the main loop.
#if defined(GPS_POWER_PMU)
    #include "esp32/esp32_pmu.h"
#endif
#if defined(GPS_POWER_PIN) && !defined(GPS_POWER_ON)
    #error "GPS_POWER_PIN needs GPS_POWER_ON (level for on)"
#endif
#if !defined(GPS_POWER_SETTLE_MS)
    #define GPS_POWER_SETTLE_MS 100
#endif
#if !defined(GPS_RESET_MS)
    #define GPS_RESET_MS 100
#endif
#if defined(GPS_RESET_PIN)
    #define GPS_RESET_LINE GPS_RESET_PIN
#elif defined(RST_GPS)
    #define GPS_RESET_LINE RST_GPS
#endif
#if defined(GPS_POWER_PIN) || defined(GPS_POWER_PMU) || defined(GPS_SWITCH)
    #define GPS_SUPPLY_SWITCHED 1
#endif
#if !defined(GPS_SUPPLY_SWITCHED) && (defined(ENABLE_GPS) || defined(ENABLE_RAK_GPS))
    #define GPS_SLEEP_BY_UART 1
#endif
#if defined(ENABLE_RAK_GPS) && !defined(ENABLE_GPS)
    #define GPS_UART Serial1
    extern bool on_UBLOX;   // nrf52_main.cpp
    extern bool GPSprobe();
#endif
#ifdef ENABLE_GPS
static void gpsDetectModule();
#endif

static bool s_gpsAsleep = false;   // the u-blox took the sleep command
static GpsOffState s_gpsOffState = GPS_OFF_RUNS;

GpsOffState WZ_GPS_OffState() { return s_gpsOffState; }

#if defined(GPS_SLEEP_BY_UART)
// u-blox does not acknowledge the sleep command: a module that took it stops sending (it reports every second).
static bool gpsSleepUblox()
{
    if (!GPS_UART)
        return false;

    uint8_t frame[GPS_PMREQ_LEN];
    gpsUbloxPmreq(frame);
    GPS_UART.write(frame, sizeof(frame));
    GPS_UART.flush();

    const uint32_t start = millis();
    while ((uint32_t)(millis() - start) < GPS_QUIET_MS)
    {
        meshcom_wdt_feed();
        if (!GPS_UART.available())
            delay(2);
        else if (gpsStillSends((char)GPS_UART.read(), millis() - start))
            return false;
    }
    return true;
}
#endif

void WZ_GPS_Deactivate() {

    const char *how = "none";
    bool cut = false, standbyPin = false, ublox = false;

    #if defined(GPS_SLEEP_BY_UART)
    ublox = on_UBLOX;
    if (ublox && !s_gpsAsleep) s_gpsAsleep = gpsSleepUblox();   // before the UART is closed
    #endif

    // Every power cut: close the nRF52 UART (FakeTec opens Serial1 at boot, T114 in WZ_GPS_Init()), so its TX line
    // does not feed the dead module. Serial1.end() only on an open port: on a closed one it hangs, because
    // Uart::end() of the Adafruit nRF52 core waits for events that a disabled UART never sends (see
    // nrf52_sleep.cpp). A later WZ_GPS_Reset() / WZ_GPS_Init() opens the port again.
    #if defined(NRF52_SERIES) && (defined(GPS_STANDBY_PIN) || defined(GPS_POWER_PIN) || defined(GPS_POWER_PMU))
    if (Serial1) Serial1.end();
    #endif

    #if defined(GPS_STANDBY_PIN)
        // L76K standby through its WAKEUP pin (Heltec T114, as Meshtastic does), supply stays on.
        // Quectel L76K Hardware Design V1.0: standby 3.3.3; module alone about 20 uA instead of about
        // 29 mA tracking (table 2). Datasheet URL and pin define: variants/heltec_t114/configuration.h.
        pinMode(GPS_STANDBY_PIN, OUTPUT);
        digitalWrite(GPS_STANDBY_PIN, LOW);
        how = "standby";
        standbyPin = true;
    #endif

    #if defined(GPS_POWER_PIN)
        #if defined(ARDUINO_ARCH_ESP32)
        gpio_hold_dis((gpio_num_t) GPS_POWER_PIN);   // a deep-sleep hold may still sit on the enable pad
        #endif
        pinMode(GPS_POWER_PIN, OUTPUT);
        digitalWrite(GPS_POWER_PIN, !GPS_POWER_ON);
        how = "pin";
        #if defined(GPS_WAKE_PIN)
        pinMode(GPS_WAKE_PIN, OUTPUT);
        digitalWrite(GPS_WAKE_PIN, LOW);
        #endif
        #if defined(GPS_RESET_PIN)
        pinMode(GPS_RESET_PIN, INPUT);   // reset idles HIGH: release it into the unpowered module
        #endif
    #endif

    #if defined(GPS_POWER_PMU)
        cut = pmuGpsRail(false);
        if (cut) how = "pmu";
    #endif

    // Release the UART TX line into the unpowered module (it idles HIGH), so the module is not fed through its
    // IO clamp diodes: on every power cut, pin or PMU rail (T-Beam: GPIO12 with GPSSerial open). GPSSerial.end()
    // is not used: on a UART that was never begun it takes a NULL mutex. A later WZ_GPS_Init() re-attaches TX.
    #if defined(GPS_TX_PIN) && !defined(NRF52_SERIES) && (defined(GPS_POWER_PIN) || defined(GPS_POWER_PMU))
        pinMode(GPS_TX_PIN, INPUT);
    #endif

    #if defined(GPS_POWER_PIN) || defined(GPS_SWITCH)
    cut = true;
    if (how[0] == 'n') how = "pin";
    #endif

    s_gpsOffState = gpsOffState(cut, standbyPin, ublox, s_gpsAsleep);
    if (s_gpsOffState == GPS_OFF_RUNS) how = "none";
    else if (ublox && s_gpsAsleep) how = "sleep";

    mlog('I', "gps.power to=off how=%s", how);
}

void WZ_GPS_Reset() {

    if(!bGPSON)
    {
        // GPS switched off (e.g. `--gps reset` while off): keep it off
        WZ_GPS_Deactivate();
        return;
    }

    #if defined(GPS_SLEEP_BY_UART) && !defined(ENABLE_GPS)
    // no WZ_GPS_Init() on this board: wake the module and repeat the boot-time setup
    if (s_gpsAsleep && GPS_UART)
    {
        GPS_UART.write(0xFF);
        delay(500);
        GPSprobe();
    }
    #endif
    s_gpsAsleep = false;

    #if defined(GPS_POWER_PIN)
        #if defined(ARDUINO_ARCH_ESP32)
        gpio_hold_dis((gpio_num_t) GPS_POWER_PIN);
        #endif
        pinMode(GPS_POWER_PIN, OUTPUT);
        #if defined(GPS_POWER_CYCLE_MS)
        // opt-in off-pulse before power on (T-Beam 1W: 200 ms); without it the pin goes straight to "on"
        digitalWrite(GPS_POWER_PIN, !GPS_POWER_ON);
        delay(GPS_POWER_CYCLE_MS);
        #endif
        digitalWrite(GPS_POWER_PIN, GPS_POWER_ON);
        #if defined(GPS_WAKE_PIN)
        pinMode(GPS_WAKE_PIN, OUTPUT);
        digitalWrite(GPS_WAKE_PIN, HIGH);
        #endif
        delay(GPS_POWER_SETTLE_MS);
    #endif

    #if defined(GPS_POWER_PMU)
        pmuGpsRail(true);
        delay(GPS_POWER_SETTLE_MS);   // module boot after a real rail cut, before detectBaudrate() starts
    #endif

    #if defined(PIN_VEXT_CTL) && defined(RST_GPS)
        // Enable the shared VEXT rail (GPS and TFT, T114 / T-Echo); never cut by --gps off
        pinMode(PIN_VEXT_CTL, OUTPUT);
        digitalWrite(PIN_VEXT_CTL, VEXT_ENABLE);
        delay(10);
    #endif

    #if defined(GPS_STANDBY_PIN)
        // wake the L76K from standby (WZ_GPS_Deactivate()): release the pin, the module pulls it up
        pinMode(GPS_STANDBY_PIN, INPUT);
    #endif

    #if defined(GPS_RESET_LINE)
        pinMode(GPS_RESET_LINE, OUTPUT);
        digitalWrite(GPS_RESET_LINE, LOW);
        delay(GPS_RESET_MS);
        digitalWrite(GPS_RESET_LINE, HIGH);
    #endif

    // nRF52 without ENABLE_GPS (FakeTec): WZ_GPS_Init() is not compiled, so nobody else re-opens the UART that
    // WZ_GPS_Deactivate() closed. The module comes back at its default 9600 baud; GPSprobe() (nrf52_main.cpp)
    // repeats the boot-time module setup. ENABLE_GPS builds (T114) re-open in WZ_GPS_Init().
    #if defined(NRF52_SERIES) && !defined(ENABLE_GPS) && defined(GPS_POWER_PIN) && defined(ENABLE_RAK_GPS)
    if (!Serial1)
    {
        extern bool GPSprobe();
        Serial1.begin(9600);
        Serial1.setTimeout(500);
        delay(100);
        GPSprobe();
    }
    #endif
}

// Boot with GPS off: the module would run unmanaged otherwise. Called once by the platform mains after the
// settings are loaded and the PMU / GPS probe is done.
void gpsBootApplyPower() {
    if(bGPSON)
        return;

    bool heard = false, l76k = false;

    // Without a supply switch the module runs again since the restart: find it once, so it can be put to sleep.
    // Where the GPS is an add-on only if the last --gps off put one to sleep and its pins have no other user now:
    // the pins may drive something else.
    #if defined(ENABLE_GPS) && !defined(GPS_SUPPLY_SWITCHED) && !defined(PIN_VEXT_CTL)
        #if defined(BOARD_T_DECK_PLUS) || defined(BOARD_TRACKER) || defined(BOARD_TBEAM_V3)
    const bool builtIn = true;
        #else
    const bool builtIn = false;
        #endif
    if (gpsSearchAtBoot(builtIn, meshcom_settings.node_gpssleep, pinBoardClaimed(PIN_FN_COUNT), {GPS_RX_PIN, GPS_TX_PIN},
                        bSOFTSERON, {meshcom_settings.node_ss_rx_pin, meshcom_settings.node_ss_tx_pin}))
    {
        gpsDetectModule();
        heard = detectedBaud > 0;
        l76k = on_L76K;
        gpsDetected = false;
    }
    #endif

    WZ_GPS_Deactivate();

    if (meshcom_settings.node_gpssleep && !gpsKeepSleepMark(s_gpsOffState == GPS_OFF_ASLEEP, heard, l76k))
    {
        meshcom_settings.node_gpssleep = false;   // module gone or replaced: no search at the next start
        save_settings();
    }
}

#ifdef ENABLE_GPS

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
  s_altLiveSettled = false;   // ALT-QNH: until the filter settles, nodeAltNow() is the stored node_alt

  // GPS-11: new session, new position filter.
  posPipelineReset(&s_pos);

  gpsDetectModule();
}

// Open the UART, find the baud rate, identify and set up the module.
static void gpsDetectModule()
{
  mlog('I', "gps.detect what=pins rx_pin=%d tx_pin=%d", GPS_RX_PIN, GPS_TX_PIN);
  
  #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
  Serial1.setPins(GPS_RX_PIN, GPS_TX_PIN);
  // A-8: Der ESP32-Zweig unten schliesst den Port vorsorglich, dieser nicht --
  // das Serial1.end() ist hier auskommentiert. Folge: "--gps on" und
  // "--gps reset" betreten auf T114/T-Echo Serial1.begin() erneut, ohne die
  // vorherige Instanz zu schliessen. Ob die nRF52-UARTE ein doppeltes begin()
  // vertraegt, ist aus diesem Repo nicht zu beantworten und wurde nicht auf
  // Hardware geprueft -- deshalb bleibt das Verhalten unveraendert und ist
  // hier nur benannt. Wer eines der beiden Boards auf der Bank hat: Re-Init
  // mehrfach ausloesen und pruefen, ob der Empfang danach noch laeuft.
  #else
  pinMode(GPS_RX_PIN, INPUT);
  pinMode(GPS_TX_PIN, OUTPUT);
  GPSSerial.end();  // vorsorglich schließen, damit Interrupt nicht gestört wird
  #endif
  
  detectedBaud = detectBaudrate();
  
  if (detectedBaud > 0)
  {
    mlog('I', "gps.detect what=baud baud=%ld", detectedBaud);

    // UART mit der erkannten Baudrate starten:
    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    Serial1.begin(detectedBaud);
    #else
    GPS_RXBUF_PREPARE();
    GPSSerial.begin(detectedBaud,SERIAL_8N1,s_gpsRxPin,s_gpsTxPin);
    #endif

    gpsDetected = true;

    if (GPSprobe())
    {
      if(on_L76K)
        mlog('I', "gps.detect what=l76k why=found");
      if(on_UBLOX)
        mlog('I', "gps.detect what=ublox why=found");
    }
  }
  else
  {
    mlog('E', "gps.fail what=detect why=timeout");
    gpsDetected = false;
  }
}


// CET-RESTAMP-01: last time sentence with the millis() it completed at (see WZ_GPS_Feed()).
static GpsTimeStamp s_gpsStamp = {false, 0, 0};

// date and time of the last copy may set the clock (#1451: independent of the position)
static bool gpsDataClockUsable()
{
    return gpsClockUsable(mcBuildYear(__DATE__), gps.time.isValid(),
                          (int)gpsData.year, (int)gpsData.month, (int)gpsData.day,
                          (int)gpsData.hour, (int)gpsData.minute, (int)gpsData.second);
}

// UTC ms now from the GPS time sentence, for the {CET} TX restamp: needs a fix and a sentence younger
// than GPS_STAMP_MAX_AGE_MS. Read-only; GPS_NMEA_LATENCY_MS (default 0) is added, see cet_restamp.h.
bool gpsNowUtcMs(uint64_t *out)
{
    return gpsStampNowMs(&s_gpsStamp, WZ_GPS_HasFix(), (uint32_t)millis(), (uint32_t)GPS_NMEA_LATENCY_MS, out);
}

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

    // Alle verfuegbaren Bytes lesen (non-blocking)
    while (GPS_UART.available())
    {
        int ic = GPS_UART.read();

        if (gps.encode(char(ic)))
        {
            updateGPSdata = true;

            // CET-RESTAMP-01: stamp the time sentence the moment it completes (RMC/GGA), not once per
            // 3 s evaluation. value() clears the "updated" flag so only the first sentence of a new time
            // is stamped; WZ_GPS_Loop() reads hour()/minute() before its own isUpdated() test, so the
            // flag was already cleared there. gpsData and MyClock are not touched.
            if (gps.time.isUpdated() && gps.date.isValid())
            {
                const uint32_t tv = gps.time.value();
                gpsStampFromSentence(&s_gpsStamp, gps.date.year(), gps.date.month(), gps.date.day(),
                                     tv, (uint32_t)millis());
            }
        }

        #if defined(GPS_SKY_FEED)
        gpsSkyFeed(char(ic), millis());   // satellites in view for the GPS page
        #endif

        // NMEA-Echo. msg_text ist der globale Kommandopuffer -- diese Schleife
        // laeuft in jedem loop()-Durchlauf, ein memset() darauf waere nicht
        // vertretbar. Ab Debugstufe 3 wird zeilenweise gesammelt und bei '\n'
        // genau einmal ausgegeben; darunter bleiben msg_text und
        // NMEAlineIndex vollstaendig unberuehrt.
        if(iGPSDEBUG > 2)
        {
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


    if (!gpsDetected) return igps;

    if (updateGPSdata)
    {
        // GPS-Daten in unsere Struktur uebertragen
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

        if (gps.date.isUpdated() || gps.time.isUpdated()) {
            //--GPS {on,off}
            //--GPSDEBUG {0,1,2} 0...kein Debug, 1...nur Pos/Zeit-Info, 2...mit NMEA-Daten
            /*
            if(iGPSDEBUG > 0)
                Serial.printf("[GPS ]...{\"date\":\"%04d-%02d-%02d\", \"time\":\"%02d:%02d:%02d\", \"sats\":%u, \"HDOP\":%.1f}\n",
                gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second,
                gpsData.satellites, gpsData.hdop);
            */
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
                                             (int)gpsData.month, (int)gpsData.day);

        if ((fposinfo_hdop < 6.0) && (posinfo_satcount > 5) && bPlausible)
        {
            has_gnss_location = true;
            posinfo_fix = true;
            posinfo_date_ok = gpsDataClockUsable();

            // #1451: a receiver with a week rollover. Say once per boot why the clock does not come from the GPS.
            static bool bOldDateLogged = false;
            if(!posinfo_date_ok && gps.date.isValid() && !bOldDateLogged)
            {
                bOldDateLogged = true;
                mlog('W', "gps.reject why=date date=%04d.%02d.%02d pos=used",
                     (int)gpsData.year, (int)gpsData.month, (int)gpsData.day);
            }
        }
        else
        {
            if((fposinfo_hdop < 6.0) && (posinfo_satcount > 5) && !bPlausible)
            {
                if(s_gpsRejectCount < 0xFFFF)
                    s_gpsRejectCount++;

                if(iGPSDEBUG > 0)
                    mlog('W', "gps.reject why=range lat=%.6f lon=%.6f date=%04d.%02d.%02d n=%u",
                         gpsData.latitude, gpsData.longitude,
                         (int)gpsData.year, (int)gpsData.month, (int)gpsData.day,
                         (unsigned int)s_gpsRejectCount);
            }

            posinfo_fix = false;
        }

        if (WZ_GPS_HasFix() && has_gnss_location)
        {
            // time -> variables
            //
            // GPS-02/F1: Bei einem gespleissten RMC kann der Datumsteil heil
            // durchkommen, waehrend der Zeitteil zerstoert ist ("1834" wird zu
            // 00:18:34, "999999.99" zu h=99). mktime() nimmt beides
            // widerspruchslos an -- nur eine eigene Bereichspruefung faengt es
            // ab, bevor die Systemzeit verstellt wird.
            if(gpsDataClockUsable())
            {
                CLK_SRC("GPS");
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"GPS");
            }

            syncNodeDateFromClock();


            // position -> variables
            // GPS-11: Das Filter (und die Gitterhaltung) laeuft einmal je neuem Fix; ohne neuen Fix
            // bleiben node_lat/node_lon wie sie sind.
            if(posNew)
            {
                double olat, olon;
                // isValid(), not isUpdated(): sticky over a cycle, speed/course were read above (:1063)
                bool velValid = gps.speed.isValid() && gps.course.isValid();
                float spd = gpsData.speed_kmh / 3.6f;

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
                    mlog('D', "gps.debug raw_lat=%.6f raw_lon=%.6f kf_lat=%.6f kf_lon=%.6f lat=%.6f lon=%.6f hdop=%.1f sig_m=%.1f rej=%u spd_ms=%.2f heading=%.1f mode=%s n_moving=%u",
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

                // ALT-QNH: node_alt is the stored altitude only; the live fix altitude goes to the live value.
                nodeAltLiveShow((int)lroundf((float)gpsData.altitude));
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
                                    mlog('D', "gps.debug what=alt_fused alt=%.1f kf_m=%.1f baro_m=%.1f",
                                         (double)altOut, (double)s_alt.x, (double)baroAlt);
                            }
                        }
                        #endif

                        nodeAltLiveSet((int)lroundf(altOut), altFilterConverged(&s_alt));

                        // Settled GPS altitude moved away from the barometer base: re-anchor (base pressure and the
                        // fusion reset with it). The decision uses the KALMAN value, never the fused output: that one
                        // carries the barometer's own offset and would feed back into its own base.
                        if(altRelatchDue(s_altConvergedOnce, altFilterConverged(&s_alt), s_baroBaseKnown, s_alt.x, s_baroBaseAlt))
                            baroBaseRelatch((float)lroundf(s_alt.x));
                    }
                }

                // Flanke: erst ab hier ist die Hoehe gut genug, um die
                // barometrische Referenz darauf festzunageln.
                if(!s_altConvergedOnce && altFilterConverged(&s_alt))
                {
                    s_altConvergedOnce = true;

                    // A base from the stored altitude stays unless the settled GPS is > 5 m away from it.
                    if(!s_baroBaseKnown || fabsf(s_alt.x - s_baroBaseAlt) > (float)ALT_STORE_MIN_DELTA_M)
                        baroBaseRelatch((float)lroundf(s_alt.x));

                    if(iGPSDEBUG > 0)
                        mlog('D', "gps.debug what=alt_converged alt=%d p=%.1f",
                             (int)lroundf(s_alt.x), (double)s_alt.P);
                }
            }

            // ALT-QNH: negative altitudes are real; no clamp. The store check runs inside nodeAltLiveSet().

            posinfo_age = gpsData.age_ms;

            #ifdef ESP32
            // Without a fix the node sends the stored position, so the fix is saved
            // (at most every 15 minutes) and survives a reboot. Lat/lon only: save_position() no longer
            // stores an altitude (ALT-QNH, altitude has its own altStoreDue() path above).
            static unsigned long lastPosSave = 0;
            if(lastPosSave == 0 || (millis() - lastPosSave) >= 15 * 60 * 1000UL)
            {
                save_position();
                lastPosSave = millis();
            }
            #endif

            // GPS-11: stored (filtered) position. setSMartBeaconing() needs signed degrees:
            // the TRACK turn beacon takes the hemisphere from the sign (#1279).
            igps = setSMartBeaconing(nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c),
                                     nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c));
        }
        else
        {
            // time -> variables
            // GPS-02/F1: gleiche Bereichspruefung wie im Fix-Zweig -- dieser
            // Pfad nimmt gerade die Stichproben auf, die das
            // Plausibilitaets-Gate verworfen hat.
            // Ohne Fix ist die Modulzeit nur so gut wie die interne Uhr des GPS-Moduls (bis 1 s
            // daneben). Ist NTP gueltig, setzt esp32loop/nrf52loop die Uhr bei jedem Durchlauf aus
            // NTP; dann darf dieser Zweig sie nicht zurueckstellen, sonst springt die sekuendliche
            // Uhrzeile zwischen beiden Quellen hin und her. Rangfolge: GPS mit Fix, NTP, GPS ohne Fix.
            if(!bNTPDateTimeValid && gpsDataClockUsable())
            {
                CLK_SRC("GPS");
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"GPS");
                
                syncNodeDateFromClock();
            }

            posinfo_direction = 0;
            posinfo_distance = 0;
            posinfo_age = 0;

            igps = POSINFO_INTERVAL;
        }
    }

    return igps;
}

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
    s_altLiveSettled   = false;   // typed value wins until the GPS settles on its own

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
bool WZ_GPS_HasFix() {
    return gpsInitDone && gpsData.valid && gpsData.age_ms < 5000;
}

// CET-SCATTER-01: same validity tests as the no-fix clock branch in WZ_GPS_Loop(), plus freshness.
// gpsData.* holds the last copy; TinyGPS date/time accessors are not read here (year() clears isUpdated).
bool WZ_GPS_TimeLive() {
    return bGPSON && gpsDetected && gps.date.isValid() && gps.time.isValid() && gps.time.age() < 5000
        && gpsDataClockUsable();
}

/**
 * @brief Maidenhead-Locator berechnen (6-stellig)
 * Nuetzlich fuer Amateurfunk-Anwendungen (z.B. MeshCom, APRS)
 */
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
    GPS_RXBUF_PREPARE();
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
    s_baroBaseAlt = alt;
    s_baroBaseKnown = true;

    #if defined(ENABLE_GPS)
    // The fusion high-pass must restart with the base: the re-anchored barometer reads exactly the new base, and
    // against the old baroLp that step would show up in the fused output (and trigger the next relatch).
    altFusionReset(&s_altFusion);
    s_altFusionLastMs = 0;
    #endif

    // Both set the base altitude AND reset the base pressure (re-anchored on the next read).
    #if defined(ENABLE_BMX280)
    bmxBaseSet(alt);
    #endif

    #if defined(ENABLE_BMX680)
    bme680BaseSet(alt);
    #endif

    #if defined(ENABLE_BMP390)
    bmp390BaseSet(alt);
    #endif

    #if !defined(ENABLE_BMX280) && !defined(ENABLE_BMX680) && !defined(ENABLE_BMP390)
    (void)alt;   // kein Drucksensor an Bord
    #endif
}

// "Altitude not set": no barometric altitude may be shown or sent until a base exists again.
void baroBaseClear(void)
{
    s_baroBaseKnown = false;
    s_baroBaseAlt = 0.0f;
    meshcom_settings.node_press_alt = 0;

    #if defined(ENABLE_BMX280)
    bmxBaseClear();
    #endif
    #if defined(ENABLE_BMX680)
    bme680BaseClear();
    #endif
    #if defined(ENABLE_BMP390)
    bmp390BaseClear();
    #endif
}

bool baroBaseKnown(void)
{
    return s_baroBaseKnown;
}

// Called at every pressure site right before the barometric altitude is read. A node without a (settled) GPS has
// nobody who calls baroBaseRelatch(): a stored altitude (typed or GPS-stored) anchors the base here, once.
void baroBaseEnsure(void)
{
    if(s_baroBaseKnown)
        return;

    if(altKnown(nodeAltNow()) && baroBaseLatchAllowed())
        baroBaseRelatch((float)nodeAltNow());
}

bool baroBaseLatchAllowed()
{
    // ALT-QNH: a known stored altitude (typed or GPS-stored) may anchor the base without waiting for convergence.
    // This function only ALLOWS; baroBaseEnsure() does the latch at the pressure sites. The convergence flank and
    // the altRelatchDue() check in WZ_GPS_Loop() re-anchor later.
    if(altKnown(meshcom_settings.node_alt))
        return true;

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
    // Der Schaetzer s_alt wird nur bei sats > 5 && hdop < 6 gespeist; bei
    // schwachem Fix (WZ_GPS_HasFix() ohne diese Guete) bleibt er ungeseedet und
    // konvergiert nie. Dann darf nicht zurueckgehalten werden (QNH == QFE).
    return baroLatchAllowed(bGPSON && gpsDetected && WZ_GPS_HasFix(),
                            bDisplayTrack, s_alt.init, altFilterConverged(&s_alt));
    #endif

    return true;
}

// Heltec V4 GNSS (Meshtastic variants/esp32s3/heltec_v4/variant.h): GNSS TX -> ESP RX is GPIO39, ESP TX -> GNSS RX
// is GPIO38, enable GPIO34 (active LOW), reset GPIO42, PPS GPIO41. I2C therefore must not sit on 41/42 (it moved to 4/3).
#if defined(BOARD_HELTEC_V4)
static_assert(GPS_RX_PIN == 39 && GPS_TX_PIN == 38, "Heltec V4: GNSS RX must be 39 (GNSS TX) and TX 38 (GNSS RX), not swapped");
static_assert(HV4_GPS_EN_PIN == 34 && HV4_GPS_RST_PIN == 42, "Heltec V4: GNSS enable must be 34 and reset 42");
static_assert(I2C_SDA != 41 && I2C_SDA != 42 && I2C_SCL != 41 && I2C_SCL != 42, "Heltec V4: I2C must not use 41/42 (GNSS PPS / reset)");
#endif
