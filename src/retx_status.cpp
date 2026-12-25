// The TX ring retry ladder (updateRetransmissionStatus()) and the "not sent"
// reports for own texts. Kept apart from lora_functions.cpp so the host suite
// test/test_retx_status runs them with the real ring.

#include <Arduino.h>
#include <configuration.h>

#include "retx_status.h"

#include <mesh_log.h>
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include "phone_gw.h"           // gwHasWay()
#include <txring_functions.h>
#include <aprs_functions.h>
#include <dedup_functions.h>
#include <udp_frame.h>          // externAckMirror()
#include "ack_attribution.h"    // ACK_STATUS_*, phone ACK frame
#include "ack_text.h"           // ackTextParse()
#include "dm_stats.h"           // dmstat_giveup*
#include "mc_text.h"            // mcIndexOfStrFrom()

/**
 * Extract the 4-byte message ID from a ring buffer slot.
 * ringBuffer layout: [0]=len, [1]=status, [2]=msg_type, [3..6]=msg_id (LE)
 */
uint32_t extractRingMsgId(int slot)
{
    return ((uint32_t)ringBuffer[slot][6] << 24) |
           ((uint32_t)ringBuffer[slot][5] << 16) |
           ((uint32_t)ringBuffer[slot][4] << 8)  |
            (uint32_t)ringBuffer[slot][3];
}

// ORIGINAL ids of own RM1 commands the RM layer stopped (reply verified).
// findAndStopRingSlotImpl() skips READY slots and slots doTX() cleared to len
// 0, so it can miss the copy that is READY / CSMA-waiting / on air and return
// -1. The 40 s ladder (updateRetransmissionStatus) looks the slot up here at
// the threshold and releases it instead of producing another copy: at most
// that one in-flight copy goes out after the stop, nothing behind it. RAM
// only, zero-initialised (= empty). Task scope as ringBuffer: guarded by the
// RAK critical section like the ring itself.
Rm1StoppedSet rm1Stopped;
static_assert(PN_RM1_STOPPED_MAX >= MAX_RING, "one RM1-stopped entry per TX ring slot");

// Messages are to retransmit
// based on:
// unsigned char ringBuffer[MAX_RING][UDP_TX_BUF_SIZE] = {0};

// Maximum retransmit attempts per message
#define MAX_RETRANSMIT 3
// PN-Wiederholung (XOR, pn_retry.h): k = retryCount+1 muss 1..3 bleiben,
// k=4 wuerde die Retry-Variante auf die urspruengliche id zurueckdrehen.
static_assert(MAX_RETRANSMIT <= 3, "MAX_RETRANSMIT must stay <=3: pnRetryId's k=retryCount+1 wraps onto the original id at k=4");

// Report "failed" for an own DM: message status, phone and EXTUDP. A DM that a
// store node holds (0x04) or the destination has acked (0x02) is not failed.
static void reportDmFailed(uint32_t msg_id, const char *dst)
{
    int idx = checkOwnTx(msg_id);

    if(idx >= 0 && (own_msg_id[idx][4] == 0x04 || own_msg_id[idx][4] == 0x02))
        return;

    if(idx >= 0)
        setOwnMsgStatus(idx, 0x03);

    uint8_t phoneBuff[ACK_PHONE_MAX_LEN];
    uint16_t plen = buildAckPhoneFrame(phoneBuff, msg_id, ACK_STATUS_FAILED, dst);
    addBLEOutBuffer(phoneBuff, plen);
    externAckMirror(false, msg_id, ACK_STATUS_FAILED, dst, "lora");   // EXTUDP-STATUS-01 A6: main loop -> loop ring
}

// FNK-01: own texts the full ring threw away. A DM gets "failed", a group text
// the QTA notice, unless it is known to have arrived or to have failed already.
static void reportEvictedOwnTexts(void)
{
    TxEvictedOwn ev;
    while(txRingTakeEvictedOwn(&ev))
    {
        const uint32_t msg_id = pnOwnTxLookupId(ev.msgId, _GW_ID);   // a retry copy carries a variant id
        const bool dm = strcmp(ev.dst, "*") != 0 && CheckGroup(ev.dst) == 0;
        int idx = checkOwnTx(msg_id);
        uint8_t st = (idx >= 0) ? own_msg_id[idx][4] : 0x00;

        if(st == 0x02 || st == 0x03 || st == 0x04 || (!dm && st == 0x01))
            continue;

        if(dm)
            reportDmFailed(msg_id, ev.dst);
        else
            bpNoticeEvictedText(ev.dst);
    }
}

bool updateRetransmissionStatus()
{
    reportEvictedOwnTexts();

    for(int ircheck = 0; ircheck < MAX_RING; ircheck++)
    {
        // TXP W1b: a slot doTX() is sending right now is neither aged nor
        // coerced nor retransmitted; doTX() ends the INFLIGHT window itself.
        if(ringBuffer[ircheck][1] == RING_STATUS_INFLIGHT)
            continue;

#if defined(EXTERNAL_RADIO)
        // owned-slot reuse invariant: a slot owned by an in-flight external TX must not be
        // aged, coerced to DONE, retransmitted, or dropped here. Its outcome is
        // owned solely by externalTxResolve*() once the bridge TX_RESULT arrives.
        if(ringBuffer[ircheck][1] == RING_STATUS_EXT_PENDING)
            continue;
#endif

        // Non-text messages: force no-retransmit
        if(ringBuffer[ircheck][2] != MSG_TYPE_TEXT)
        {
            ringBuffer[ircheck][1] = RING_STATUS_DONE;
        }

        int size = ringBuffer[ircheck][0];

        if(size > 0 && ringBuffer[ircheck][1] != RING_STATUS_READY && ringBuffer[ircheck][1] != RING_STATUS_DONE)
        {
            ringBuffer[ircheck][1]++;

            // Fixed-interval retransmit: 40s per retry (20 ticks × 2s)
            //   Retry 1-3: each waits 40s → total max 120s (2 min)
            uint8_t threshold = 0x15;

            if(ringBuffer[ircheck][1] == threshold)
            {
                // PN-Wiederholung (XOR, pn_retry.h), M1: das Ziel hat schon
                // geackt (own_msg_id 0x02), dieser Slot ist aber trotzdem
                // faellig -- z.B. weil :ackNNN eintraf, waehrend die letzte
                // Kopie noch READY/CSMA wartete; findAndStopRingSlot()
                // fasst READY-Slots absichtlich nicht an (ein READY-Slot
                // kann gerade von doTX() uebernommen werden). Slot hier
                // freigeben statt erneut
                // zu senden oder aufzugeben (kein zusaetzlicher FAILED).
                if(pnFrameIsOwnPn(&ringBuffer[ircheck][2], (uint16_t)size, _GW_ID, meshcom_settings.node_call))
                {
                    uint32_t pnSlotOrigId = pnRetryId(pnFrameMsgId(&ringBuffer[ircheck][2]), _GW_ID, 0);
                    int pnAckedIdx = checkOwnTx(pnSlotOrigId);
                    if(pnAckedIdx >= 0 && own_msg_id[pnAckedIdx][4] == 0x02)
                    {
                        ringBuffer[ircheck][1] = RING_STATUS_DONE;
                        ringBuffer[ircheck][0] = 0;
                        retryCount[ircheck] = 0;

                        if(bDisplayRetx)
                            mlog('I', "ring.stop why=pn_ack slot=%d msg=%08lX", ircheck, (unsigned long)pnSlotOrigId);

                        continue;
                    }
                }

                // RM1 command: the RM layer stopped it (verified reply) while a
                // copy was READY / on air, so findAndStopRingSlot() missed this
                // slot. Release it instead of another copy or a give-up (same
                // idea as M1 above; status 0x02 cannot be used here, a gateway
                // ACK sets it). The stop is consumed with the release.
                if(pnFrameIsOwnRm1Cmd(&ringBuffer[ircheck][2], (uint16_t)size, _GW_ID, meshcom_settings.node_call))
                {
                    uint32_t rm1SlotOrigId = pnRetryId(pnFrameMsgId(&ringBuffer[ircheck][2]), _GW_ID, 0);
                    bool rm1WasStopped;
#if defined(BOARD_RAK4630)
                    taskENTER_CRITICAL();
#endif
                    rm1WasStopped = pnRm1StoppedTake(&rm1Stopped, rm1SlotOrigId);
                    if(rm1WasStopped)
                    {
                        ringBuffer[ircheck][1] = RING_STATUS_DONE;
                        ringBuffer[ircheck][0] = 0;
                        retryCount[ircheck] = 0;
                    }
#if defined(BOARD_RAK4630)
                    taskEXIT_CRITICAL();
#endif
                    if(rm1WasStopped)
                    {
                        if(bDisplayRetx)
                            mlog('I', "ring.stop why=rm slot=%d msg=%08lX", ircheck, (unsigned long)rm1SlotOrigId);

                        continue;
                    }
                }

                // QRT Finding 1: an own group text that was heard (0x01) or
                // acked (0x02) meanwhile needs no further copy.
                if(pnFrameIsRetryEligibleGroupText(&ringBuffer[ircheck][2], (uint16_t)size, _GW_ID, meshcom_settings.node_call))
                {
                    int heardIdx = checkOwnTx(extractRingMsgId(ircheck));
                    if(heardIdx >= 0 && (own_msg_id[heardIdx][4] == 0x01 || own_msg_id[heardIdx][4] == 0x02))
                    {
                        ringBuffer[ircheck][1] = RING_STATUS_DONE;
                        ringBuffer[ircheck][0] = 0;
                        retryCount[ircheck] = 0;

                        if(bDisplayRetx)
                            mlog('I', "ring.stop why=heard slot=%d msg=%08lX", ircheck, (unsigned long)extractRingMsgId(ircheck));

                        continue;
                    }
                }

                // Check retry cap
                if(retryCount[ircheck] >= MAX_RETRANSMIT)
                {
                    // Give up — max retries exhausted
                    ringBuffer[ircheck][1] = RING_STATUS_DONE;
                    ringBuffer[ircheck][0] = 0;  // free slot so getNextTxSlot skips it

                    // 0.3 (D8): report failure to app + GUI, scoped to
                    // user-originated DMs only. ACK frames and broadcast
                    // texts are also retransmit-eligible and legitimately
                    // give up (advisor m6) -- reporting those unscoped would
                    // give every node in a sparse net bogus failure notices
                    // about its own ACKs/broadcasts. `size` was captured
                    // above before ringBuffer[ircheck][0] was cleared; the
                    // payload bytes at [2..] are untouched by that clear, so
                    // decoding here is the same decodeAPRS() doTX() already
                    // runs on this slot's content just before transmit.
                    {
                        unsigned int ring_msg_id = (ringBuffer[ircheck][6]<<24) | (ringBuffer[ircheck][5]<<16) | (ringBuffer[ircheck][4]<<8) | ringBuffer[ircheck][3];

                        // PN-Wiederholung (XOR, pn_retry.h), neu fuer den Fork:
                        // nach mind. einem Retry traegt der Slot die XOR-
                        // Variante der id, nicht mehr die Original-id -- vor
                        // checkOwnTx() zurueckfalten, sonst findet weder die
                        // 0x04-Held-Pruefung noch das 0x03-Telefonframe unten
                        // den eigenen own_msg_id-Eintrag.
                        // Ein eigenes RM1-Kommando (auch handgetippt mit '{' ab
                        // Index 1) traegt dieselben Retry-ids.
                        if(pnFrameIsOwnPn(&ringBuffer[ircheck][2], (uint16_t)size, _GW_ID, meshcom_settings.node_call) ||
                           pnFrameIsOwnRm1Cmd(&ringBuffer[ircheck][2], (uint16_t)size, _GW_ID, meshcom_settings.node_call))
                            ring_msg_id = pnRetryId(ring_msg_id, _GW_ID, 0);

                        struct aprsMessage giveupMsg;
                        uint16_t giveupType = decodeAPRS(&ringBuffer[ircheck][2], (uint16_t)size, giveupMsg);

                        if(giveupType == MSG_TYPE_TEXT &&
                           strcmp(giveupMsg.msg_source_call, meshcom_settings.node_call) == 0 &&
                           strcmp(giveupMsg.msg_destination_call, "*") != 0 &&
                           CheckGroup(giveupMsg.msg_destination_call) == 0)
                        {
                            int iGiveupEnqPos = mcIndexOfStrFrom(giveupMsg.msg_payload, "{", 1);

                            if(ackTextParse(giveupMsg.msg_payload).kind == ACK_TEXT_NONE && iGiveupEnqPos > 0)
                            {
                                dmstat_giveup.fetch_add(1);

                                int idx = checkOwnTx(ring_msg_id);

                                // S4: a store node is holding this DM (docs/dm-stage4-plan-
                                // 20260914.md, decision 3) -- the ladder giving up on its own
                                // ring slot is not a failure, the message stays "held" until
                                // the destination's real :ack flips it. reportDmFailed() skips
                                // the 0x03 frame and the failed mark then, and also after an ack
                                // (M1). dmstat_giveup already counted this give-up above (F2,
                                // fable-dm-stage4-verdict-20260914.md): dmstat_giveup_held
                                // additionally marks the held subset, it does not replace the
                                // giveup count.
                                if(idx >= 0 && own_msg_id[idx][4] == 0x04)
                                    dmstat_giveup_held.fetch_add(1);

                                reportDmFailed(ring_msg_id, giveupMsg.msg_destination_call);

                                if(bLORADEBUG)
                                    mlog('W', "ring.stop what=dm why=giveup msg=%08lX dst=%s",
                                         (unsigned long)ring_msg_id, giveupMsg.msg_destination_call);
                            }
                        }
                    }

                    if(bLORADEBUG)
                    {
                        unsigned int ring_msg_id = (ringBuffer[ircheck][6]<<24) | (ringBuffer[ircheck][5]<<16) | (ringBuffer[ircheck][4]<<8) | ringBuffer[ircheck][3];
                        if(bLORADEBUG)
                            mlog('W', "ring.stop why=giveup retries=%d msg=%08lX",
                                 (int)retryCount[ircheck], (unsigned long)ring_msg_id);
                    }

                    continue;
                }

                if(bLORADEBUG)
                {
                    unsigned int ring_msg_id = (ringBuffer[ircheck][6]<<24) | (ringBuffer[ircheck][5]<<16) | (ringBuffer[ircheck][4]<<8) | ringBuffer[ircheck][3];
                    if(bLORADEBUG)
                        mlog('I', "ring.retx slot=%d retry=%d after_sec=%d msg=%08lX",
                             ircheck, retryCount[ircheck] + 1, (ringBuffer[ircheck][1] - 1) * 2, (unsigned long)ring_msg_id);
                }


                if(bDisplayRetx)
                {
                    unsigned int ring_msg_id = (ringBuffer[ircheck][6]<<24) | (ringBuffer[ircheck][5]<<16) | (ringBuffer[ircheck][4]<<8) | ringBuffer[ircheck][3];
                    mlog('I', "ring.retx slot=%d status=%02X len=%d type=%c msg=%08lX retry=%d",
                         ircheck, (unsigned)ringBuffer[ircheck][1], (int)ringBuffer[ircheck][0], (char)ringBuffer[ircheck][2], (unsigned long)ring_msg_id, retryCount[ircheck] + 1);
                }

                // PN-Wiederholung (XOR, pn_retry.h): eigene PN-Kopie bekommt
                // eine neue msg-id statt der 1:1-Kopie, damit ein reiner
                // msg-id-Dedup beim Relay sie nicht verwirft. Fremde PNs und
                // Nicht-Text bleiben byte-identisch (LOCAL buffer, der Ring
                // wird nie nachtraeglich gepatcht -- ein anderer Task koennte
                // den Slot gerade senden).
                bool pnRewritten = false;
                uint32_t pnNewId = 0;
                bool pnEligible;
#if defined(NRF52_SERIES)
                static uint8_t pnLocalFrame[UDP_TX_BUF_SIZE];
#else
                uint8_t pnLocalFrame[UDP_TX_BUF_SIZE];
#endif

                // Groesse+Typ unter Lock erneut lesen und dort kopieren -- ein
                // Nebenlaeufer (TX/Retransmit) koennte den Slot zwischen dem
                // `size`-Read oben und hier veraendert haben. Bail-out
                // (pnEligible=false) faellt unten auf den unveraenderten
                // 1:1-Pfad zurueck.
#if defined(BOARD_RAK4630)
                taskENTER_CRITICAL();
#endif
                {
                    int pnLockedSize = ringBuffer[ircheck][0];
                    pnEligible = (pnLockedSize == size) && (pnLockedSize > 0) &&
                                 (size_t)pnLockedSize <= sizeof(pnLocalFrame) &&
                                 ringBuffer[ircheck][2] == MSG_TYPE_TEXT;
                    if(pnEligible)
                        memcpy(pnLocalFrame, &ringBuffer[ircheck][2], (size_t)pnLockedSize);
                }
#if defined(BOARD_RAK4630)
                taskEXIT_CRITICAL();
#endif

                // Nur eigene PN (eigenes Rufzeichen als Quelle): eine PN, die
                // sendMessage() fuer einen KISS-Client sendet, bleibt 1:1.
                // Wave 3a: own RM1 commands take the same retry-id path.
                if(pnEligible &&
                   (pnFrameIsOwnPn(pnLocalFrame, (uint16_t)size, _GW_ID, meshcom_settings.node_call) ||
                    pnFrameIsOwnRm1Cmd(pnLocalFrame, (uint16_t)size, _GW_ID, meshcom_settings.node_call)))
                {
                    pnNewId = pnRetryId(pnFrameMsgId(pnLocalFrame), _GW_ID,
                                        (uint8_t)(retryCount[ircheck] + 1));

                    if(pnFrameSetMsgId(pnLocalFrame, (uint16_t)size, pnNewId))
                        pnRewritten = true;
                    // else: kein FCS-Feld gefunden -- 1:1-Pfad unten greift
                }

                // TXP W1c: die Wiederholung wird in den geparkten Original-Slot
                // zurueckgeschrieben (kein Kopieren in einen anderen Slot, kein
                // Freigeben danach): in einem vollen Pool ging die Kopie sonst
                // verloren, und ein ACK konnte das Original zwischen Kopie und
                // Freigabe loeschen. Prio/Quelle/Kind/Need/Alone bleiben im Slot.
                // Der Status wird unter Lock neu geprueft (Schwelle 0x15); hat ein
                // ACK/RM1-Stopp den Slot inzwischen freigegeben, passiert nichts.
                if(!txRingRearmRetry(ircheck, pnRewritten ? pnLocalFrame : &ringBuffer[ircheck][2],
                                     (uint16_t)size, threshold))
                    continue;

                if(pnRewritten)
                {
                    // Eigene Retry-id registrieren wie sendMessage() (sonst
                    // faelschlich als fremdes eigenes Echo erkannt).
                    if(bGATEWAY && gwHasWay())
                        addLoraRxBuffer(pnNewId, true);
                    else
                        addLoraRxBuffer(pnNewId, false);

                    if(bDisplayRetx)
                        mlog('I', "ring.retx kind=%s k=%u msg=%08lX",
                             pnFrameIsOwnRm1Cmd(pnLocalFrame, (uint16_t)size, _GW_ID, meshcom_settings.node_call)
                                 ? "RM1RETRY" : "PNRETRY",
                             (unsigned)retryCount[ircheck], (unsigned long)pnNewId);
                }

                return true;
            }
        }
    }

    return false;
}
