#ifndef _LORA_FUNCTIONS_H_
#define _LORA_FUNCTIONS_H_

#include <Arduino.h>
#include <configuration.h>
#include <debugconf.h>
#include <aprs_functions.h>

// Issue 962 / --deepsleep: put the RadioLib radio object to sleep so it stops
// burning RX current before esp_deep_sleep_start(). Only declared/compiled
// where lora_functions.cpp already has an extern `radio` of a matching
// RadioLib type in scope (see the #ifdef ladder at the top of that file) --
// a no-op declaration would either fail to link or bind to the wrong object.
// WP_DISP boards (Wireless Paper, Vision Master E213) are excluded: they
// keep their own Platform::loraToSleep() call at the --deepsleep call site.
#if (defined(SX127X) || defined(BOARD_E220) || defined(SX1262X) || defined(SX126X) || \
     defined(SX1262_E22) || defined(USING_SX1262) || defined(SX1268_E22) || \
     defined(SX1262_V3) || defined(SX1262_E290) || defined(SX1262_V4) || \
     defined(BOARD_T5_EPAPER)) && !defined(WP_DISP)
void loraDeepSleep();
#endif

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);
bool pnRxIsRepeat(const struct aprsMessage &aprsmsg, uint8_t msg_type); // SNF-GW-03: XOR repeat of a PN already in the RX ring
void OnRxTimeout(void);
void OnRxError(void);
// is_new_packet() wird jetzt in dedup_functions.h deklariert.

void StartReceiveAgain();

bool doTX();
//bool doTX(int iReadTX, bool bRTX);
void OnTxDone(void);
void OnTxTimeout(void);
void OnPreambleDetect(void);
void OnHeaderDetect(void);

bool updateRetransmissionStatus(void);

// PN-Wiederholung (XOR-Form, pn_retry.h): stoppt die Wiederholung einer
// eigenen Meldung. Vergleicht msg_id ueber pnRetryCore() (Wiederholungsbits
// 10-11 ausmaskiert), damit ein :ackNNN auch einen Slot stoppt, der schon auf
// eine Retry-Variante umgeschrieben wurde. Auch vom Server-ACK-Pfad
// (udp_frame.cpp) aufgerufen. Slot oder -1.
int findAndStopRingSlot(uint32_t msgId);
// As above, but skips an own RM1 command slot (binary/DM/server ACKs must not stop it).
int findAndStopRingSlotNoRm1(uint32_t msgId);
// A new own RM1 command was enqueued under origMsgId: drop a stale "RM1 stopped" entry with the same
// id core (left by a stop that missed long after its ladder ended: expiry, forget, eviction), so it
// cannot release the new command's slot at its first threshold.
void rm1StoppedForget(uint32_t origMsgId);

unsigned long csma_compute_timeout(int attempt);
// Same without the age floor (CAD_BUSY ladder, external TX busy retry).
unsigned long csma_compute_timeout_nofloor(int attempt);
unsigned long csma_compute_timeout_prio(int attempt, uint8_t priority);
void csma_reset(void);
unsigned long lora_time_on_air_ms(int len);

// RELAY-NOISE-HOLD-01: receiver noise estimate (published snapshot, lock-free). True when an
// estimate exists; n (sample count) and age_s (since the newest sample) are filled either way.
bool relayNoiseInfo(int16_t *est, uint8_t *n, uint32_t *age_s);

// getMessagePriority/getNextTxSlot: siehe txring_functions.h (verschoben,
// QA-Welle 2026-08-22, N-14).

#if defined(EXTERNAL_RADIO)
// --- asynchronous external-radio TX queue ownership -----------------------
// Narrow internal seams the ESP32 glue uses to submit a ring slot to the bridge
// and resolve the async TX_RESULT WITHOUT redesigning queue ownership. They are
// driven by the external-radio glue (externalRadioTxStep / the TxSink resolvers),
// not by doTX() or the local RadioLib path.
//
// All operate on the single global external-TX ownership record and the local
// TX ring. A successful socket write is NOT TX success: only externalTxResolve*
// based on a final bridge TX_RESULT completes a slot.

// Claim a freshly selected ring slot for external transmission. Sets the slot to
// RING_STATUS_EXT_PENDING and returns a non-zero identity token, or 0 if a slot
// is already pending or the slot is empty. The slot content is retained; it is
// not consumed at submission (unlike the local radio path).
uint32_t externalTxMarkPending(int slot);

// Resolve the outstanding external TX with the final bridge outcome, keyed by the
// token from externalTxMarkPending(). A non-matching/late token is rejected
// (returns false, ring untouched). Each returns true if it applied a transition.
bool externalTxResolveSuccess(uint32_t token);     // TXR_SUCCESS
bool externalTxResolveChannelBusy(uint32_t token); // TXR_CHANNEL_BUSY (delayed retry)
bool externalTxResolveUncertain(uint32_t token);   // TIMEOUT/RADIO_ERROR/UNKNOWN/disconnect

// True while an external TX is owned and awaiting a bridge result.
bool externalTxPending(void);

// Select the next eligible TX-ring slot via the normal priority selection, mark
// it externally pending, and copy its raw MeshCom payload (the exact bytes the
// local path would transmit) into out[0..*out_len). Returns the nonzero ownership
// token on success, or 0 if nothing is eligible / already pending / out too small.
// The slot content is retained (not consumed) until a bridge result resolves it.
uint32_t externalTxMarkPendingNext(uint8_t *out, uint16_t out_cap, uint16_t *out_len);

// Bounded delay (ms) to apply after a CHANNEL_BUSY result before the next external
// submission, derived from the existing CSMA backoff timing.
unsigned long externalTxBusyBackoffMs(void);
#endif

#endif