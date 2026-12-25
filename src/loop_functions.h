#ifndef _LOOP_FUNCTIONS_H_
#define _LOOP_FUNCTIONS_H_

#include <Arduino.h>
#include <configuration.h>
#include "display_pages_cfg.h"   // HAS_LONG_PAGE_TEXT
#include <debugconf.h>
#include <aprs_functions.h>
#include "pos_text_budget.h"   // PosTextFit (PositionToAPRS out parameter)

#ifdef ESP32
    #include <esp32/esp32_flash.h>
#else
    #include <nrf52/WisBlock-API.h>
#endif

unsigned long getUnixClock();

void sendDisplay1306(bool bClear, bool bTransfer, int x, int y, char *text);
void sendDisplayHead(bool bInit);
#if defined(WP_DISP)
void wpShowStoredMessage(int slot, int idx);   // idx = Index oben rechts (neueste=N..aelteste=1, 0=keiner)
void wpShowDeepSleep();                         // E-Ink nur loeschen (kein Text) vor dem Deepsleep -> Sleep sichtbar
#endif
void sendDisplayTrack();
void sendDisplayWX();
void sendDisplayMainline();
void sendDisplayTime();
void mainStartTimeLoop();

void E290DisplayUpdate();


void init_loop_function();

void initAnalogPin();

void sendDisplayText(struct aprsMessage &aprsmsg, int16_t rssi, int8_t snr);
void flushDeferredSettingsSave(void);
// Writes the message counter if a frame marked it dirty, without a time window.
// Loop task only; call right before a planned restart and before deep sleep.
void flushDeferredCounters(void);
void sendDisplayPosition(struct aprsMessage &aprsmsg, int16_t rssi, int8_t snr);

String getDateString();
String getTimeString();

void printBuffer(uint8_t *buffer, int len);
void printAsciiBuffer(uint8_t *buffer, int len);
// Packet lines (rx.pkt / tx.pkt). PKT_TX: the node sends or has just made the frame.
enum PktDir : uint8_t { PKT_RX, PKT_TX };
// Reception values of the log line (via=log); dup: msg id already seen, own: own call in the path.
struct PktRx { int16_t rssi; int8_t snr; bool dup; bool own; };
// via: the word of the line ("log", "mh", "rf", "rf2", "udp", "new_pos", ..). With rx the line is rx.pkt.
void printBuffer_aprs(PktDir dir, const char *via, struct aprsMessage &aprsMessage, const PktRx *rx = nullptr);
void charBuffer_aprs(struct aprsMessage &aprsMessage);
// ACK frames: with rx the received frame (via=log), without it the sent one (via=rf).
void printBuffer_ack(uint8_t payload[UDP_TX_BUF_SIZE+10], int16_t size, const PktRx *rx = nullptr);

void addBLEOutBuffer(uint8_t *buffer, uint16_t len);
void addBLEComToOutBuffer(uint8_t *buffer, uint16_t len);
void addBLECommandBack(char *text);
// addLoraRxBuffer() wird jetzt in dedup_functions.h deklariert.
// Welle 2 (edge pool, nbr_mask.h): NbrMask nur vorwaerts deklariert, nicht
// per Include gezogen -- dieser Header wird sehr breit eingebunden, und
// nbr_mask.h braucht NBR_MAX_ROWS bereits definiert (siehe dessen
// Kopfkommentar). Ein Zeiger auf einen unvollstaendigen Typ ist als
// Funktionsparameter gueltig; die volle Definition holt sich jede TU, die
// need/alone tatsaechlich dereferenziert (txring_functions.h/.cpp), selbst.
struct NbrMask;
// N-14: kompletter TX-Ring-Enqueue (Slot-Wahl, Payload-Kopie, Prio/Eviction)
// in einer Funktion unter einem Lock (nRF52) -- siehe
// lora_functions.cpp fuer Details/Locking-Begruendung. Rueckgabe: Slot-Index
// oder < 0 (immer mit `< 0` testen, nie mit `== -1`): -1 = ungueltig
// (nicht konfiguriertes Rufzeichen, Laenge 0 / > UDP_TX_BUF_SIZE),
// RING_ENQUEUE_FULL (-2) = Ring voll, nichts Niedrigeres zum Verdraengen.
// retryCountIn: -1 (Default) laesst retryCount[Slot] unangetastet.
// kind/need/alone: Nachbarschaftsmatrix Stufe 2 (docs/nbr-wichtigkeit-konzept.md
// 5.1, txring_functions.h) -- kind=0 ist RING_KIND_OTHER, need/alone=nullptr
// die leere Maske; der Default gilt fuer jeden Aufrufer, der die Matrix nicht
// kennt. Literale statt RING_KIND_OTHER, weil dieser Header txring_functions.h
// nicht einbindet.
#define RING_ENQUEUE_FULL (-2)

// sendMessage(): braucht ein abgewiesener Eintrag den QTA-Nack? -2 immer
// (Ring voll, auch bei Tiefe < refuseThreshold, QRT Finding 5); -1 nur als
// Tiefen-Proxy (Validitaetsfehler liegen typisch unter der Schwelle).
static inline bool sendMessageNeedsQtaNack(int rc, int depth, int refuseThreshold)
{
    return rc == RING_ENQUEUE_FULL || (rc < 0 && depth >= refuseThreshold);
}

int addTxRingEntry(const uint8_t* frame, uint16_t len, uint8_t ring_status,
                    const char* source, int retryCountIn = -1, bool clearSlotFirst = false,
                    uint8_t kind = 0, const NbrMask *need = nullptr, const NbrMask *alone = nullptr);

// P15: wie addTxRingEntry(), aber fuer eine eigene Nachricht, die nie
// wiederholt werden soll (DM/Gruppe/Broadcast mit Status DONE) UND trotzdem
// als eigene Nachricht klassifiziert wird, nicht als Relay -- siehe den
// P15-Doc-Kommentar in txring_functions.cpp fuer den Hintergrund (die
// SendAckMessage()-Falle: ein Status-Nachtrag nach addTxRingEntry() liegt
// ausserhalb des Locks und kann sich mit doTX() auf nRF52 ueberschneiden).
// kind/need/alone: siehe addTxRingEntry() oben, gleiche Defaults.
int addTxRingEntryOnce(const uint8_t* frame, uint16_t len, const char* source,
                        int retryCountIn = -1, bool clearSlotFirst = false,
                        uint8_t kind = 0, const NbrMask *need = nullptr, const NbrMask *alone = nullptr);

// RM-LOSTREPLY-01 (D2): own RM1 reply. Like addTxRingEntryOnce(), but on a full
// ring it may evict the oldest QUEUED (DONE, not in-flight) ACK when nothing of
// lower priority can be evicted. Everything else keeps the tail-drop rule.
int addTxRingEntryRmReply(const uint8_t* frame, uint16_t len, const char* source);

// checkOwnRx()/checkServerRx() werden jetzt in dedup_functions.h deklariert.
int checkOwnTx(unsigned int msg_id);
void insertOwnTx(unsigned int id);
void setOwnMsgStatus(int idx, uint8_t state);   // the one write path of own_msg_id[idx][4]

int esp32_isSSD1306(int address);   // liefert 1 = 0,9"/SSD1306, 2 = 1,3"/SH1106, <0 = keins
class U8G2;
U8G2 *mcSelectU8g2(int idtype);     // DISP-01: die EINE Zuordnung, siehe loop_functions.cpp

void DisplayPong(char line1[20], char line2[20], char line3[20], char line4[20]);
// sendPing() kann eine Ping-Anfrage aus zwei ganz verschiedenen Gruenden nicht
// absetzen: TRACK-Modus unterdrueckt sie bewusst (SUPPRESSED_TRACK), waehrend
// ein voller TX-Ring einen Versuch ist, der den Ring tatsaechlich erreicht hat
// und node_pingcount verbraucht haben kann (RING_REFUSED). Der Aufrufer muss
// beide Faelle unterscheiden koennen, um den Ping-Zaehler korrekt zu fuehren.
enum PingResult : uint8_t
{
    PING_QUEUED = 0,
    PING_SUPPRESSED_TRACK = 1,
    PING_RING_REFUSED = 2,
    PING_INVALID_TARGET = 3   // LRF 2.1: group/special/own/junk target, nothing was queued
};

PingResult sendPing(char msg_call[10]);
void SendPong(String msg_source_call, unsigned int msg_id);
void PongFail(String msg_source_call);

// BP-09: return value is a BpSendResult (see backpressure.h) -- lets a caller
// keep the operator's typed text instead of clearing an input field for a
// message that never went out.
// src_override: NULL = send under the node call (normal case). A non-empty
// string sends the message under that callsign instead -- used by the KISS
// interface to preserve the client's callsign (its base must match the node
// call, checked by the caller).
// out_msg_id: when non-NULL, receives the assigned msg_id on BP_SEND_OK (the
// KISS interface needs it for the TX-result frame and the ack map).
int sendMessage(char *msg_text, int len, const char *src_override = nullptr,
                unsigned int *out_msg_id = nullptr);

// Inject an APRS position received over the KISS interface, under srcCall.
// posData is the APRS position payload without the leading data-type char
// (and without any timestamp). The caller has already verified srcCall.
// Returns the assigned msg_id, or 0 on a bad argument.
unsigned int sendInjectedPosition(const char *srcCall, const char *posData);
String PositionToAPRS(bool bConvPos, bool bWeather, bool bFuss, double lat, char lat_c, double lon, char lon_c, int alt, float press, float hum, float temp, float temp2, float gasres, float co2, int qfe, float qnh, bool dryRun = false, PosTextFit *fitOut = NULL);
String buildOwnPositionPayload(bool dryRun, char *dropped, size_t droppedLen, int *tagsAt = NULL);   // tagsAt (POS-CFG-01 w5): offset of the tag block in the payload, -1 = none

// POSFRAME-BUILDER (wave 2 contract, implemented in loop_functions.cpp by wave 2a, used by the console and the web):
// the lengths the position budget counts at their current value: comment after wire sanitising, "#name" (0 without
// a name), and the whole "/R=...;" groups tag. teleOn is always false: /Y=1 comes only with the manual --sendtele,
// and a frame that then overflows drops its last selected value like any other overflow (no reservation).
void posBudgetInputs(size_t *atxtLen, size_t *nameLen, size_t *grcLen, bool *teleOn);
// One entry per optional value of the table in pos_values.h, in table order: letter, whether a reading exists now,
// and the tag it would send now ("" without a reading; temperature swap applied). Returns the number written.
struct PosValueNow { char letter; bool present; char tag[16]; };
size_t posValuesNow(PosValueNow *out, size_t max);
// Letters of the selected values the last built frame left out because the budget was exceeded ("" = none).
// Written only by buildOwnPositionPayload() and the sendPosition() beacon paths, never by sendAPPPosition() (which
// currently has no caller); the console reads it right after a fresh dry build.
const char *posValsDroppedLast(void);
bool telemetryPreview(char *out, size_t outLen);
void sendPosition(unsigned long intervall, double lat, char lat_c, double lon, char lon_c, int alt, float press, float hum, float temp, float temp2, float gasres, float co2, int qfe, float qnh);
// Time of the last position TX of any kind (sendPosition(): periodic, track, instant) -- spacing
// for automatic beacons in the main loops (POSINFO_AUTO_MIN_MS, beacon_rate.h / posinfo_timer.h).
bool haveOwnPosTx(void);
unsigned long lastOwnPosTxMs(void);
// First argument of sendPosition() for the two manual commands. Above every interval a beacon can have
// (--postime allows up to 86400 s), so an automatic beacon is never taken for a command.
#define POS_SEND_TELE  0xFFFFEEEEUL   // --sendtele
#define POS_SEND_TRACK 0xFFFFFFFFUL   // --sendtrack
// Did the last sendPosition() queue or upload a frame? false when spacing, TRACK off
// (--sendtrack), a missing position or a full TX ring held it. Loop task only.
bool posSendDone(void);
void sendAPPPosition(double lat, char lat_c, double lon, char lon_c, float temp2);
// Send a MeshCom message ACK to dest_call. src_override (when set) puts the ACK
// on air under a foreign source callsign — used by the KISS interface to relay a
// directly-connected client's APRS ack. Returns the assigned msg_id.
unsigned int SendAckMessage(String dest_call, unsigned int iAckId, const char *src_override = nullptr);
void sendHey();
bool sendHeyShot();
// F6 (hey_policy.h): true = skip this trickle HEY. Non-gateways: consistent >= k
// as before; a gateway is not suppressed when its next decision would come
// later than Imax after its last own HEY.
bool heyTrickleSuppress(int consistent, uint32_t interval_ms, uint32_t extra_ms);
// F6: --gateway on/off -- reset the trickle to Imin and announce the new state
// with a HEY at once (sendHeyShot(), 30 s floor).
bool heyGatewayChanged();   // false = the shot was held by the 30 s floor
// HN-Bericht (Nachbarschaftsmatrix Stufe 3): periodischer, von
// sendHey() unabhaengiger Bericht "wen ich direkt hoere" an Ziel "HN",
// max_hop 0. Der Aufrufer (nbrReportTick()) entscheidet den Takt; diese
// Funktion sendet immer, wenn gerufen.
void sendNbrReport();
// Eigener Takt fuer sendNbrReport(), UNABHAENGIG vom Trickle-Intervall und nie
// unterdrueckt: erster Bericht NBR_REPORT_FIRST_S + 0..NBR_REPORT_JITTER_S s nach dem
// Start, danach alle NBR_REPORT_INTERVAL_S (15 min) + 0..NBR_REPORT_JITTER_S s. HN-RELAY-01
// (2026-12-17): sendet jeder Knoten, auch Mesh-Relay/Gateway (Rollback
// NBR_REPORT_FROM_RELAYS 0 = BL-01: nur ohne bMESH/bGATEWAY, nbr_report_policy.h). Von esp32loop()/nrf52loop() je einmal pro Durchlauf gerufen,
// gleiche Stelle wie der Trickle-HEY-Block.
void nbrReportTick();
// GWUP-01: gateway announcement follows the server liveness (gw_announce.h).
// gwAnnounceTick() runs once per loop pass next to nbrReportTick(); sendHey()
// sends "HG" only while gwAnnouncedGateway() is true.
void gwAnnounceTick();
bool gwAnnouncedGateway();
void sendTelemetry(int ID);

unsigned int setSMartBeaconing(double flat, double flon);

String convertCallToShort(char callsign[10]);

uint8_t shortVERSION();
char shortSUBVERSION();

double cround4(double dvar);
double cround4abs(double dvar);

int conv_fuss(int alt_meter);
int conv_meter(int alt_fuss);

#if defined(BOARD_E290) || defined(BOARD_WIRELESS_PAPER) || defined(BOARD_E213)
void DrawDirection(float angle, int cx, int cy, int radius);
void DrawRssi(int cx, int cy, int16_t rssi);
double degreesToRadians(double degrees);
#endif


String getTimeZone();

int count_char(String s, char c);

void addRingPointer(volatile int &toWrite, volatile int &toRead, int iMAX, const char* bufName = "?");

void oledStat();
void oledInvalidate();
extern bool bOledLog;
bool is_equ(const char* buf1, const char* buf2);
int is_pos(const char* buf, const char* comp_buf);

#endif // _LOOP_FUNCTIONS_H_