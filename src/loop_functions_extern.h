#pragma once

// (C) 2023 OE1KBC Kurt Baumann, OE1KFR Rainer
// (C) 2016, 2017, 2018, 2018, 2019, 2020 OE1KBC Kurt Baumann
//
// 20230326: Version 4.00: START
/**
 *  @author      Ralph Weich (DD5RW)
 *  @date        2025-12-03
 */

#include <atomic>

// WQ-01 (2026-09-05): queue panel on the rxlog web page -- pulls in
// struct setlogStatFields (below) for the last-window copy. Plain C-style
// header (stdint/stdbool/stddef/string only, no Arduino dependency), so it
// compiles cleanly for every TU that includes this extern header.
#include "setlog_lines.h"

// AppLink phone-link owner (BLE or NET), defined in loop_functions.cpp.
#include "phone_link.h"
extern PhoneLinkState g_phoneLink;
extern bool bAPPLINK;

extern bool gpsDetected;
extern bool gpsInitDone;

extern bool bnextread;

extern int ifalseping;

extern int BOARD_HARDWARE;
extern bool bUSER_BOARD_LED;

// Which LEDs this build/node has (board LED / charge LED), shared by --info, BLE SN/SN1 and the web GUI.
#include "board_led.h"
LedFitted ledFittedNow(void);

// RM "led on|off": steady LED held on by the remote command (rm_runtime.cpp), never persisted.
// REMOTE_LED_PIN is the pad it drives: always BOARD_LED (every board with an LED defines it, the
// Heltec V2/V3/V4 white LED included). Not defined on boards without an LED. A pad shared with
// OneWire (ttgo_tbeam: GPIO4) is checked at run time (boardLedPinUsable()). Needs configuration.h
// included before this header.
// LED-07: nRF52 variants state the polarity as LED_STATE_ON (1 = active high); BOARD_LED_ACTIVE_LOW follows it.
#if defined(NRF52_SERIES) && defined(BOARD_LED) && !defined(BOARD_LED_ACTIVE_LOW) && defined(LED_STATE_ON)
    #if LED_STATE_ON
        #define BOARD_LED_ACTIVE_LOW 0
    #else
        #define BOARD_LED_ACTIVE_LOW 1
    #endif
#endif
#if !defined(REMOTE_LED_PIN) && defined(BOARD_LED)
    #define REMOTE_LED_PIN BOARD_LED
#endif
#if defined(REMOTE_LED_PIN)
// LED-POL: the RM levels follow the board LED polarity (BOARD_LED_ACTIVE_LOW 1 = common anode, LOW is lit),
// so an active-low shared pad is not inverted by "led on".
#if defined(BOARD_LED_ACTIVE_LOW) && BOARD_LED_ACTIVE_LOW != 0 && BOARD_LED_ACTIVE_LOW != 1
    #error "BOARD_LED_ACTIVE_LOW must be 0 or 1"
#endif
#if defined(BOARD_LED_ACTIVE_LOW) && BOARD_LED_ACTIVE_LOW
    #define REMOTE_LED_ON_LEVEL  LOW
    #define REMOTE_LED_OFF_LEVEL HIGH
#else
    #define REMOTE_LED_ON_LEVEL  HIGH
    #define REMOTE_LED_OFF_LEVEL LOW
#endif
static_assert((REMOTE_LED_ON_LEVEL) != (REMOTE_LED_OFF_LEVEL), "REMOTE_LED_ON_LEVEL must differ from OFF_LEVEL");

#define REMOTE_LED_FLASH_ON_MS 30     // RM "led flash": same 30 ms / 2 s pattern as the board flasher
#define REMOTE_LED_FLASH_PERIOD_MS 2000

extern bool bRemoteLed;           // true while RM holds the pin ("led on" or "led flash"); the BOARD_LED blinker yields
extern bool bRemoteLedFlash;      // true while the hold is the flash pattern (implies bRemoteLed)
bool remoteLedPinUsable(void);   // false while OneWire owns a pad shared with BOARD_LED
void remoteLedSet(int mode);      // 0 = release (pin dark), 1 = steady on, 2 = flash pattern
void remoteLedTick(void);         // main loop: drives the flash pattern while bRemoteLedFlash
void remoteLedForceOff(void);     // pin off + hold released; call before deep sleep
#endif
extern bool bCHARGE_LED;

// Board LED helpers (loop_functions.cpp, decision logic in board_led.h). No-op bodies on boards without
// BOARD_LED / LED_PIN, so callers need no guard.
int boardLedModeGet(void);      // WEB-LED-01: BOARD_LED_MODE_OFF / FLASH / STEADY from the stored settings
bool boardLedPinUsable(void);   // false while OneWire owns the LED pin (LED-04) or no LED pin exists
void boardLedTick(void);        // main loop: the 30 ms / 2 s heartbeat while bUSER_BOARD_LED
void boardLedForceOff(void);    // LED dark + flasher phase reset; call before deep sleep (LED-12)

extern unsigned long rebootAuto;

extern bool bRadio;

extern bool bLED_RED;
extern bool bLED_BLUE;
extern bool bLED_GREEN;
extern bool bLED_ORANGE;

extern int iWlanWait;

extern volatile bool bSetLoRaAPRS;

extern bool bDEBUG;
extern bool bDEBUGCSV;
extern bool bDEBUGEN;
extern bool bDEBUGLNG;
extern bool bLORADEBUG;
extern bool bNBRDEBUG;
extern bool bNBRRELAY;                  // --nbrrelay count|on (Stufe 2), siehe loop_functions.cpp
extern bool bNBRCANCEL;                 // --nbrrelay on
extern bool bNBRSYM;                    // --nbrsym on|off (Stufe 2, Symmetrie-Annahme), default on
extern uint32_t stat_nbr_relay_a, stat_nbr_relay_b, stat_nbr_cancel, stat_nbr_cancel_possible, stat_nbr_refuse_alone;
extern bool bBLEDEBUG;
extern bool bWXDEBUG;
extern bool bIODEBUG;
extern bool bLED_CLEAR;
extern bool bLED_DELAY;
extern bool bTDECKDEBUG;
extern bool bCHECKMESH;

extern bool bPingSend;

extern bool bPosDisplay;
extern bool bDisplayOff;
extern bool bDisplayIsOff;
extern bool bMsgWake;       // T114-DARK-01: --msgwake (default true)
extern bool bDisplayDark;   // T114-DARK-01: --theme dark on the T114 (default false = light)
extern bool bDisplayVolt;
extern bool bDisplayInfo;
extern bool bDisplayVia;
extern bool bDisplayCont;

extern bool bDisplayLog;
extern char LogCallsign[10];

extern bool bDisplayRetx;
extern unsigned long DisplayOffWait;
extern int DisplayTimeWait;
// retransmit_timer/mcp_refresh_timer: each platform main defines its OWN
// `unsigned long`, same name, no prior shared extern (D1-10 loop scheduler
// needs one to build the shared table in loop_scheduler.cpp).
extern unsigned long retransmit_timer;
extern unsigned long mcp_refresh_timer;
extern unsigned long BattTimeWait;
extern unsigned long BattTimeAPP;
extern unsigned long BMXTimeWait;
extern unsigned long BMP3TimeWait;
extern unsigned long MCU811TimeWait;
extern unsigned long INA226TimeWait;
extern bool bButtonCheck;
extern uint8_t iButtonPin;

extern bool bAnalogCheck;
extern float fAnalogValue;
extern bool bAnalogFilter;

extern float fBattFaktor;

extern bool bDisplayTrack;
extern bool bOneButton;
extern bool bEnterDfu;       // --dfu (nur nRF52): UF2-Bootloader statt normalem Neustart
extern bool bDisplayDirty;   // ALT-35: Render-Anforderung, unabhaengig vom Tastendruck

extern bool bGPSON;
extern bool bGPSAutosymbol;
extern bool bGPSUBLOX;
extern bool bGPSL76K;
extern bool bBMPON;
extern bool bBMP3ON;
extern bool bAHT20ON;
// WX-01 (upstream #999): UV / wind switches (mirrors of node_wx_flags); the state below exists on ESP32 only
extern bool bAPRSWX;   // MCFW-WX1: mirror of node_aprswx (always false on nRF52)
extern bool bUVON;
extern bool bWINDON;
#if defined(ENABLE_LTR390) || defined(ENABLE_WIND)
#include "wx_avg.h"
#include "pos_uv_tag.h"
extern wx_mean_t wx_uv_mean;
extern wx_mean_t wx_wind_mean;
extern wx_gust_t wx_wind_gust;
extern bool ltr390_found;
extern uint32_t wx_uv_raw;     // last LTR390 raw counts
extern float wx_uv_last;       // last UVI
extern PosUvState wx_uv_state; // POS-CFG-01 w3: last UVI is a real, fresh reading (pos_uv_tag.h)
extern float wx_wind_last_kmh; // last 1 s wind sample
#endif
#if defined(ENABLE_WIND)
bool wxWindPinOk(int pin); // command_functions.cpp: false for LoRa/I2C/GPS/button/flash/input-only pins
#endif
extern bool bSHT21ON;
extern bool bBMEON;
extern bool bBME680ON;
extern bool bMCU811ON;
extern bool bINA226ON;
extern bool bRTCON;
extern bool bSMALLDISPLAY;
extern bool bSOFTSERON;
extern bool bSOFTSERREAD;
extern bool bNoMSGtoALL;

extern bool bTCA9548A;
extern bool bMCP23017;

extern bool bONEWIRE;

extern bool bLPS33;

extern bool bme680_found;
extern bool bmx_found;
extern bool bmx_is_bme;
extern int bmx_start;
extern bool bmp3_found;
extern bool aht20_found;
extern bool sht21_found;
extern bool mcu811_found;
extern bool one_found;
extern bool ds18_found;   // onewire_functions.cpp: CRC-valid DS18x20 reading seen (SENS-03)
extern int one_start;
extern bool ina226_found;
extern bool shtc3_found;
extern bool dht_found;
extern uint8_t dht_probe_left;   // onewire_functions.cpp: DHT-PROBE-01 first-read attempts left (0 = decided)
extern bool dht_ok;      // onewire_functions.cpp: last DHT read gave valid T and H (SENS-03)
// Concept B.8 (runtime, not persisted): node_temp / node_temp2 hold a good reading. Every writer of the two
// fields sets the flag true with a good value and false with a fallback value or when its sensor drops out;
// the position frame and the APRS-IS report send "no value" (not 0.0 C) while the flag is false.
extern bool node_temp_ok;
extern bool node_temp2_ok;

extern bool bSHORTPATH;
//extern bool bGPSDEBUG;
extern int iGPSDEBUG;
extern bool bSOFTSERDEBUG;

extern bool bBLElong;

extern bool bBOOSTEDGAIN;

extern bool bGATEWAY;
extern bool bGATEWAY_NOPOS;
extern bool bMESH;
extern bool bVIA;
extern bool bWEBSERVER;
extern bool bWIFIAP;
extern bool bEXTUDP;
extern bool bNETCONSOLE;
extern bool bKISS;
extern bool bKISSTX;
extern bool bKISSMETA;
extern bool bKISSAUTH;

extern float fBaseAltidude;
extern float fBaseAltidude680;
extern float fBasePress;

extern unsigned long onewireTimeWait;
extern unsigned long lastHeardTime;


// common variables
extern char msg_text[MAX_MSG_LEN_PHONE * 2];

extern unsigned int _GW_ID; // ID of our Node

extern unsigned int msg_counter;

extern uint8_t RcvBuffer[UDP_TX_BUF_SIZE * 2];

extern uint8_t own_msg_id[MAX_RING][5];
extern bool bAckInfo;
extern bool bAPPLINKDEBUG;   // --applinkdebug on: AppLink login/session log lines on serial, runtime only

// TELEMTRY global variables
extern int iNextTelemetry;
extern String strTelemetry;

// ANALOG values
extern unsigned long analog_oversample_timer;
// ADC-filtering variables
extern uint16_t ADCraw;
extern float ADCalpha;
extern float ADCexp1;
extern float ADCexp2;

// same set of variables for BATT
extern float BATTalpha;
extern float BATTexp1;
extern float BATTexp1pre;
extern float BATTexp12;
extern float BATexp12pre;
extern float BATexp2;

// ring_index_t liegt jetzt in ring_index.h (reine Verschiebung), damit
// einzelne Ringe in eigene Uebersetzungseinheiten wandern koennen.
#include "ring_index.h"

// RINGBUFFER for incoming UDP lora packets for lora TX
extern unsigned char ringBuffer[MAX_RING][UDP_TX_BUF_SIZE+5];
extern int iRetransmit;
extern uint8_t retryCount[MAX_RING];
extern uint8_t ringPriority[MAX_RING];         // Prio 1-5 pro Slot
extern uint32_t ringEnqueueTime[MAX_RING];     // millis() timestamp when enqueued

// Welle 2 (edge pool, nbr_mask.h): wie in loop_functions.h nur vorwaerts
// deklariert, nicht per Include gezogen -- gleiche Begruendung dort.
struct NbrMask;

// N-14: kanonische Deklaration mit Default-Argumenten steht in loop_functions.h
// (ein Default darf pro Parameter nur einmal je Uebersetzungseinheit stehen);
// diese Zeile deckt nur TUs ab, die ausschliesslich dieses Extern-Header ziehen.
// Stufe-2-Parameter (kind/need/alone): siehe loop_functions.h.
int addTxRingEntry(const uint8_t* frame, uint16_t len, uint8_t ring_status,
                    const char* source, int retryCountIn, bool clearSlotFirst,
                    uint8_t kind, const NbrMask *need, const NbrMask *alone);

// P15: kanonische Deklaration mit Default-Argumenten steht in loop_functions.h
// (siehe Kommentar bei addTxRingEntry() oben) -- gleiche Begruendung.
int addTxRingEntryOnce(const uint8_t* frame, uint16_t len, const char* source,
                        int retryCountIn, bool clearSlotFirst,
                        uint8_t kind, const NbrMask *need, const NbrMask *alone);

// BP-01 (BACKLOG) / TM-37: back-pressure to the sender, in Q-codes.
//
// sendMessage() has no transport parameter, so the only way it can answer on
// the transport a message came in on is a tag the caller sets immediately
// before the call and clears right after. Relay, ACK and beacon paths never
// go through sendMessage() and never set this -- so a station on the air can
// never push this node into "not accepting".
#include "backpressure.h"

void setMsgOrigin(MsgOrigin origin);
MsgOrigin getMsgOrigin(void);

// WQ-01 (2026-09-05): queue panel on the rxlog web page -- read-only view
// onto bp_state (loop_functions.cpp). Plain int, not BpState, so callers
// that only need this extern header don't need the enum.
int bpCurrentState(void);      // (int)BpState: 0 QUIET, 1 QRS, 2 QRT
int bpRefuseThreshold(void);
int bpQrsThreshold(void);
int bpQrsForecast(int depth); // WQ-02: depth at which the next own msgs raise QRS
const char* bpStateName(void); // "QUIET" / "QRS" / "QRT"

// E5 (2026-09-01): msg_id must stay unique across every BP frame or the chat
// app's dedup filter swallows whichever of two notices lands in the same
// millisecond -- see the comment at the definition in loop_functions.cpp.
// Welle 3 (BP-09) cleanup: this used to be a hand-written extern local to
// extudp_functions.cpp because loop_functions_extern.h was out of scope for
// that wave; a header declaration is compiler-checked against the
// definition, the hand-written one was not.
uint32_t bpNextMsgId(void);

// Per-loop drain check. Closes a back-pressure episode with QRV once the ring
// has emptied again, even when no further user message arrives to observe it.
void bpPollDrain(void);

// BP-01: the EXTUDP reply path for a notice -- framed as a regular text
// message from the node's own callsign on the same socket the message
// arrived on. Defined in extudp_functions.cpp; declared here rather than in
// extudp_functions.h so the whole BP contract sits in one place. No-op
// unless bEXTUDP and a peer address are set.
//
// BP-06: dst is the destination of the triggering message (group, DM call,
// or "*"), not a hardcoded broadcast.
void sendExternNotice(const char *text, const char *dst);

// R1-04: erst beim ersten Blick auf die rxlog-Seite angelegt, siehe
// loop_functions.cpp. NULL heisst "noch nicht angesehen", nicht "Fehler".
typedef unsigned char rawLogLine_t[UDP_TX_BUF_SIZE+5];
extern rawLogLine_t *ringbufferRAWLoraRX;
bool rawLogEnsure(void);
extern int RAWLoRaWrite;
extern int RAWLoRaRead;

// Die drei Ausgangsringe als Byte-Ringe (src/byte_fifo.h); Groessen in
// configuration_global.h (RING_BYTES_*), Definition in loop_functions.cpp.
#include "byte_fifo.h"
extern byte_fifo_t udpOutRing;    // UDP-Ausgang (LoRa -> Gateway)
extern byte_fifo_t phoneRing;     // BLE-Daten zum Telefon (+4 Byte Zeit je Frame ausser 'D')
extern byte_fifo_t phoneComRing;  // BLE-Kommandos zum Telefon

// Classic ESP32 with the AU BLE pause: the two phone rings live on the heap, only while BLE is
// up (heap verdict 2026-10-18, lever 3: 5 KB back at the AU gate). Everywhere else the storage
// stays static and attach/detach are no-ops that report success.
#if defined(ESP32)
#include "sdkconfig.h" // CONFIG_IDF_TARGET_ESP32
#endif
#if defined(AU_BLE_PAUSE)
#define PHONE_RINGS_DYNAMIC (AU_BLE_PAUSE)
#elif defined(ESP32) && defined(CONFIG_IDF_TARGET_ESP32)
#define PHONE_RINGS_DYNAMIC 1
#else
#define PHONE_RINGS_DYNAMIC 0
#endif
bool phoneRingsAttach(void);   // allocate both rings (idempotent); false = no memory, rings stay empty/drop
void phoneRingsDetach(void);   // drop queued frames, free both rings; producers then drop

// ESP32 [HEAP] boot marks (loop_actions_esp32.cpp)
void heapMarkBle(void);
void heapMarkTft(void);
void heapMarksPoll(void);

extern bool hasMsgFromPhone;

// ringBufferLoraRX/loraWrite werden jetzt in dedup_functions.h deklariert.

// is_receiving: same reasoning as ch_util_rx_start_t below -- on ESP32, OnRxDone()/OnTxDone()
// and friends run synchronously off the esp32loop() -> checkRX() call chain (no ISR, no
// second task touches this flag there), so the atomic is unnecessary overhead. nRF52
// registers these as real interrupt callbacks -- genuine concurrency, keep std::atomic. N-13.
#if defined(ESP32)
struct is_receiving_t {
    bool v = false;
    is_receiving_t() = default;
    is_receiving_t(bool nv) : v(nv) {}
    is_receiving_t &operator=(bool nv) { v = nv; return *this; }
    operator bool() const { return v; }
};
#else
using is_receiving_t = std::atomic<bool>;
#endif
extern is_receiving_t is_receiving;   // flag to store we are receiving a lora packet.
extern std::atomic<bool> tx_is_active;   // flag to store we are transmitting  a lora packet.

extern int cad_attempt;
extern unsigned long csma_timeout;
extern uint8_t csma_armed_prio;       // CSMA-01: priority the running CSMA wait was armed for (0xFF = none)
extern long    csma_armed_jitter;     // CSMA-01: jitter slot drawn for that wait
extern unsigned long iReceiveTimeOutTime; // CSMA wait anchor (0 = no wait armed); defined in esp32_main/nrf52_main
extern int rx_irq_defer_count;
extern std::atomic<bool> cad_in_progress;
extern std::atomic<bool> cad_done_flag;
extern std::atomic<bool> cad_double_check;


// Channel utilization tracking (10s window)
#if defined(ESP32)
// ESP32 never registers OnHeaderDetect as a radio callback (see esp32_main.cpp),
// so ch_util_rx_start has no writer reachable from an ISR or any concurrent task
// on this platform -- no atomic needed. N-13.
struct ch_util_rx_start_t {
    unsigned long v = 0;
    ch_util_rx_start_t() = default;
    ch_util_rx_start_t(unsigned long nv) : v(nv) {}
    ch_util_rx_start_t &operator=(unsigned long nv) { v = nv; return *this; }
    unsigned long exchange(unsigned long nv) { unsigned long old = v; v = nv; return old; }
};

// Same reasoning for the accumulators/timestamps below: on ESP32 they are only touched
// from OnRxDone()/OnTxDone()/checkRX(), all called synchronously from esp32loop() -- no
// ISR, no second task. nRF52 runs these as real interrupt callbacks, keep std::atomic.
struct ch_util_ulong_t {
    unsigned long v = 0;
    ch_util_ulong_t() = default;
    ch_util_ulong_t(unsigned long nv) : v(nv) {}
    ch_util_ulong_t &operator=(unsigned long nv) { v = nv; return *this; }
    operator unsigned long() const { return v; }
    unsigned long exchange(unsigned long nv) { unsigned long old = v; v = nv; return old; }
    unsigned long fetch_add(unsigned long nv) { unsigned long old = v; v += nv; return old; }
};
#else
using ch_util_rx_start_t = std::atomic<unsigned long>;
using ch_util_ulong_t = std::atomic<unsigned long>;
#endif
extern ch_util_rx_start_t ch_util_rx_start;
extern ch_util_ulong_t ch_util_tx_start;
extern ch_util_ulong_t ch_util_rx_accum;
extern ch_util_ulong_t ch_util_tx_accum;

// SL-05 -- Zaehler der 5-Minuten-STAT-Zeile unter `--setlog on`.
// Definitionsstelle ist loop_functions.cpp neben ch_util_*_accum; alle sind
// std::atomic, weil LORA-Task (SL-01/SL-04) und loop() (SL-03/SL-05) sie
// gleichzeitig anfassen. Zuruecksetzen im STAT-Druck per exchange(0).
extern std::atomic<uint32_t> stat_newid;       // neue msg_id im Dedup-Ring
extern std::atomic<uint32_t> stat_dup;         // erkannte Kopien
extern std::atomic<uint32_t> stat_rx_err;      // RX-/CRC-Fehler
extern std::atomic<uint32_t> stat_txn;         // eigene Sendungen
extern std::atomic<uint32_t> stat_txfail;      // vom TX-Watchdog abgebrochen
extern std::atomic<uint32_t> stat_util_rx_5m;  // RX-Luftzeit im Fenster (ms)
extern std::atomic<uint32_t> stat_util_tx_5m;  // TX-Luftzeit im Fenster (ms)
extern std::atomic<uint8_t>  stat_ring_max;    // Hochwasser von txRingDepth()

// SL-05: fills the STAT fields from the interval counters (drains them), the
// neighbour-count/trickle/version globals and uptime; heap is platform-specific and passed in.
// stat_drop_count[] is read, not cleared -- the platform tick clears it.
void setlogFillStat(struct setlogStatFields *f, uint32_t heap);

// WQ-01 (2026-09-05): queue panel on the rxlog web page -- copy of the last
// completed 5-minute STAT window, updated at the end of every setlogFillStat()
// call. stat_last_window_ms == 0 means no window has completed since boot.
extern struct setlogStatFields stat_last_window;
extern uint32_t stat_last_window_ms;


// Trickle-HEY state
extern unsigned long trickle_interval_ms;       // Aktuelles Intervall (Imin..Imax)
extern uint8_t trickle_consistent_count;        // Konsistente HEYs seit letztem Reset
extern int trickle_last_neighbor_count;         // Nachbarzahl beim letzten Check

// Priority statistics (5-minute window, reset after output)
extern uint16_t stat_tx_count[6];               // Index 1-5 = Prio 1-5
extern uint16_t stat_drop_count[6];             // Drops per priority
extern uint16_t stat_preempt_count;             // doTX picked a slot that was not the oldest occupied one (enqueue time)
extern uint32_t stat_latency_sum[6];            // Sum of queue-to-TX latency per prio (ms)
extern uint32_t stat_latency_max[6];            // Max latency per prio (ms)
extern uint8_t  stat_queue_hwm;                 // Queue high-water mark since boot
extern uint16_t stat_csma_hwm_attempts;         // Max CAD attempts since boot
extern uint32_t stat_csma_aged_boot[3];         // Sends per age stage since boot
extern uint32_t stat_wait_hwm_ms;               // Max queue latency since boot
extern int      tx_cad_attempt;                 // cad_attempt at CAD_FREE (for the TX log)
extern unsigned long stat_prio_timer;           // Timer for periodic stat output
extern unsigned long stat_hwm_timer;            // Timer for HWM output

extern int isPhoneReady;      // flag we receive from phone when itis ready to receive data
extern bool bPhoneTimeValid;
extern bool bNTPDateTimeValid;
extern bool ble_disconnect_requested; // set on auth failure to trigger platform BLE disconnect

// timers
extern double gps_refresh_intervall;   // sec
extern unsigned long posinfo_interval; // check interval
extern unsigned long posfixinterall;

extern unsigned long currentWiFiMillis;
extern unsigned long previousWiFiMillis;

// Timer variables for persitence to SD
extern unsigned long lastsavePOSPersistence;

extern double posinfo_distance;
extern double posinfo_direction;
extern double posinfo_lat;
extern double posinfo_lon;
extern double posinfo_last_lat;
extern double posinfo_last_lon;
extern double posinfo_prev_lat;
extern double posinfo_prev_lon;
extern double posinfo_last_direction;
extern uint32_t posinfo_satcount;
extern float fposinfo_hdop;
extern bool posinfo_fix;
extern bool posinfo_date_ok;   // the date and time of the last fix are usable (#1451), set together with posinfo_fix = true
// A fix says only that the position is good. Everything that takes the GPS as a clock asks this instead:
// a receiver with a week rollover reports a right position and a date 1024 weeks in the past (#1451).
static inline bool gpsFixHasTime() { return posinfo_fix && posinfo_date_ok; }
extern bool posinfo_shot;
extern uint32_t posinfo_age;
extern bool pos_shot;
extern bool wx_shot;
extern int no_gps_reset_counter;
extern int gps_refresh_track;

extern unsigned long posinfo_timer;      // we check periodically to send GPS
extern unsigned long posinfo_timer_min;
extern unsigned long heyinfo_timer;      // we check periodically to send HEY
extern unsigned long nbrsnap_timer;      // --nbrdebug: 15-min-Takt fuer nbrLogSnapshot()

void nbrDebugApply(void);                // nbrLogOn an bNBRDEBUG angleichen (lora_functions.cpp)

extern unsigned long telemetry_timer;    // we check periodically to send TELEMETRY
extern unsigned long temphum_timer;      // we check periodically get TEMP/HUM
extern unsigned long druck_timer;        // we check periodically get AIRPRESURE
extern unsigned long hb_timer;           // GW Server-Heartbeat-Timer
extern unsigned long web_timer;          // Refreshtime WEbServer

// batt
extern float global_batt;
extern int global_proz;
#include "batt_charge.h"
extern BattChargeInfo global_batt_charge;   // BAT-04, see src/batt_charge.h

extern char cTimeSource[10];

extern char cBLEName[60];

// SOFTSER global variables
extern String strSOFTSER_BUF;
extern bool bSOFTSER_APP;
extern int lastSOFTSER_MINUTE;
extern int softserFunktion;

extern String strSOFTSERAPP_ID;    // ID der Messstelle
extern String strSOFTSERAPP_NAME;  // Name der Messstelle

// SOFTSER app telemetry (UNIT list, "T:"+values): runtime only, NOT part of meshcom_settings, so the
// user's own --unit/--values survive (sendTelemetry ID 1 wipes these after one T# frame)
extern char softserTeleUnit[50];
extern char softserTeleValues[50];

extern String strSOFTSERAPP_PEGEL;
extern String strSOFTSERAPP_PEGEL2;
extern String strSOFTSERAPP_TEMP;
extern String strSOFTSERAPP_BATT;

extern String strSOFTSERAPP_FIXPEGEL;
extern String strSOFTSERAPP_FIXPEGEL2;
extern String strSOFTSERAPP_FIXTEMP;

extern int iDisplayType;

#if defined(BOARD_T_ECHO)
#define maxdisplines 11
#define PAGE_MAX 6
#elif defined(BOARD_WIRELESS_PAPER) || defined(BOARD_E213) || defined(BOARD_E290)
#define maxdisplines 7
#define PAGE_MAX 10   // Wireless Paper / Vision Master E213: bis zu 9 gespeicherte Nachrichten durchblaettern
#else
#define maxdisplines 7
#define PAGE_MAX 6
#endif

// RAM-Rueckgewinn (2026-09-20): Zeilenkoordinaten als int16_t statt int.
// Werte sind Pixelkoordinaten (x, y, hoechstens 320) und eine Textlaenge
// (20); y kann -1 sein, daher vorzeichenbehaftet. Halbiert pageLine und
// pageLastLine.
extern int16_t pageLine[maxdisplines][3];
extern char pageText[maxdisplines][25];
extern char pageTextLong1[25];
extern char pageTextLong2[200];
extern int pageLineAnz;


extern int16_t pageLastLine[PAGE_MAX][maxdisplines][3];
extern char pageLastText[PAGE_MAX][maxdisplines][25];
// Langtext-Seiten nur auf TFT/E-Paper-Boards, siehe display_pages_cfg.h.
#include "display_pages_cfg.h"
#if defined(HAS_LONG_PAGE_TEXT)
extern char pageLastTextLong1[PAGE_MAX][25];
extern char pageLastTextLong2[PAGE_MAX][200];
#endif
extern int pageLastLineAnz[PAGE_MAX];
extern int pageLastPointer;
extern int pagePointer;
extern int pageHold;

extern bool bShowHead;

// ONRXDONE_TIME monitoring
extern unsigned long onrxdone_max_ms;
extern unsigned int  onrxdone_warn_count;

// Deferred display update from OnRxDone
extern volatile bool bPendingDisplayText;
extern volatile bool bPendingDisplayPos;

// SPI bus guard — prevent LoRa ISR from accessing SPI while Ethernet (W5100S) is active
extern volatile bool bSPI_ETH_Active;
extern volatile bool bPendingRadioRx;
extern struct aprsMessage pendingDisplayMsg;
extern int16_t pendingDisplayRssi;
extern int8_t  pendingDisplaySnr;

// special
extern int g_dispRotOffset;