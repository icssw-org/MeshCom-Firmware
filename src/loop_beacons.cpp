// Position beacon, Trickle-HEY with the neighbour ticks, and ping scheduler: one code for both main loops.
#include <Arduino.h>
#include <configuration.h>   // board switches: ENABLE_SOFTSER

#include "loop_beacons.h"

#include "beacon_rate.h"       // POSINFO_AUTO_MIN_MS
#include "command_functions.h"
#include "gps_functions.h"     // nodeAltNow()
#include "instrument.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "mesh_log.h"
#include "meshcom_settings.h"
#include "nbr_matrix.h"
#include "nbr_views.h"         // nbrNcnt()
#include "node_position.h"     // nodeSignedLat()
#include "ping_budget.h"       // PING-NRF-01
#include "posinfo_timer.h"     // POSINFO-LAG-01
#include "uptime_min.h"

extern bool bHeyFirst;   // esp32_main.cpp, nrf52_main.cpp

static bool bPosFirst = true;
static unsigned long resendPing = 0;

// POSINFO-LAG-01: no position beacon on a neighbour count change. The beacon follows the configured
// interval; neighbour count and signal go out in the HEY frames.
void loopPositionBeacon(void)
{
    // posinfo_interval in Seconds
    if (posinfoDue(millis(), posinfo_timer, posinfo_interval, (millis() > 100000 && millis() < 130000 && bPosFirst), posinfo_shot))
    {
        // automatic beacons: at least POSINFO_AUTO_MIN_MS after the last position TX of any kind (D6, aprs.fi)
        if(posinfoAutoSpacingOk(millis(), posinfo_timer_min, haveOwnPosTx(), lastOwnPosTxMs(), POSINFO_AUTO_MIN_MS))
        {
            if(bDisplayInfo)
            {
                mlog('D', "pos.send initial=%i shot=%i", bPosFirst, posinfo_shot);
            }

            bPosFirst = false;

            // posinfo_prev is SmartBeaconing's TRACK point; with TRACK off (or none yet) send the node position
            if(posinfo_shot && bDisplayTrack && (posinfo_prev_lat != 0.0 || posinfo_prev_lon != 0.0))
            {
                double node_lat = cround4(posinfo_prev_lat);
                double node_lon = cround4(posinfo_prev_lon);

                char node_lat_c = 'N';
                char node_lon_c = 'E';

                if(posinfo_prev_lat < 0.0)
                    node_lat_c='S';

                if(posinfo_prev_lon < 0.0)
                    node_lon_c='W';

                { INSTR_SECTION("pos_tx"); sendPosition(posinfo_interval, node_lat, node_lat_c, node_lon, node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl); }
            }
            else
            {
                { INSTR_SECTION("pos_tx"); sendPosition(posinfo_interval, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl); }
            }

            posinfo_shot=false;

            posinfo_prev_lat = 0.0; // done
            posinfo_prev_lon = 0.0; // done

            posinfo_last_lat=posinfo_lat;
            posinfo_last_lon=posinfo_lon;

            posinfo_last_direction=posinfo_direction;
            posinfo_distance = 0.0;

            posinfo_timer = millis();

            if(pos_shot)
            {
                commandAction((char*)"--pos", isPhoneReady, false);
                pos_shot = false;
            }

            posinfo_timer_min = millis();
        }
    }
    // POSINFO-LAG-01: posinfo_timer_min = time of the last send; not refreshed on idle passes
}

void loopHeyBeacon(bool firstAllowed)
{
    // Trickle-HEY: adaptive interval (RFC 6206)
    unsigned long extra_hey_time = 0;
    #if defined(ESP32) && defined(ENABLE_SOFTSER)
        extra_hey_time = 10 * 60 * 1000; // 10 minutes extra
    #endif
    if (((uint32_t)(millis() - heyinfo_timer) >= (trickle_interval_ms + extra_hey_time)) || (bHeyFirst && firstAllowed))
    {
        bHeyFirst = false;

        // Topology change (neighbor count changed): local comparison, the Trickle reset sends nothing (concept 4.8).
        int current_neighbors = nbrNcnt(nbrMatrix, uptimeMin16());
        if(trickle_last_neighbor_count >= 0 && current_neighbors != trickle_last_neighbor_count)
        {
            // Topology changed — reset to fastest interval
            trickle_interval_ms = TRICKLE_IMIN_S * 1000UL;
            trickle_consistent_count = 0;
            if(bLORADEBUG)
                mlog('D', "hey.trickle action=reset old_neighbors=%d neighbors=%d interval_ms=%lu",
                    trickle_last_neighbor_count, current_neighbors, trickle_interval_ms);
        }
        trickle_last_neighbor_count = current_neighbors;

        // Trickle suppression: skip HEY if enough consistent HEYs heard
        // F6: a gateway keeps sending at least one HG per Imax (hey_policy.h).
        if(heyTrickleSuppress(trickle_consistent_count, trickle_interval_ms, extra_hey_time))
        {
            if(bLORADEBUG)
                mlog('D', "hey.trickle action=suppress consistent=%d k=%d interval_ms=%lu neighbors=%d",
                    trickle_consistent_count, TRICKLE_K, trickle_interval_ms, current_neighbors);
        }
        else
        {
            { INSTR_SECTION("hey_tx"); sendHey(); }
            if(bLORADEBUG)
                mlog('D', "hey.trickle action=send consistent=%d k=%d interval_ms=%lu neighbors=%d",
                    trickle_consistent_count, TRICKLE_K, trickle_interval_ms, current_neighbors);
        }

        // Double interval (Trickle step), cap at Imax
        trickle_interval_ms = min(trickle_interval_ms * 2, (unsigned long)(TRICKLE_IMAX_S * 1000UL));
        trickle_consistent_count = 0;

        heyinfo_timer = millis();
    }

    // HN report (neighbour matrix): own schedule, independent of the Trickle interval and never suppressed,
    // see nbrReportTick() in loop_functions.cpp.
    nbrReportTick();
    gwAnnounceTick();   // GWUP-01: HG only while the server answers

    // --nbrdebug: 15-minute snapshot. Loop task only, never the timer task (1 kB stack on nRF52).
    // nbrDebugApply() resets nbrsnap_timer when the flag is switched on.
    if(bNBRDEBUG && (uint32_t)(millis() - nbrsnap_timer) >= 900000UL)
    {
        nbrsnap_timer = millis();
        nbrLogSnapshot(nbrMatrix, uptimeMin16());
        const bool has_pos = meshcom_settings.node_lat != 0.0;
        if(has_pos)
            nbrLogPos(uptimeMin16(), meshcom_settings.node_call,
                      (float)nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c),
                      (float)nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c), bMESH, 0);
    }

    // Neighbour matrix minute sweep (nbrSweep(), CONTRACT in nbr_matrix.h): always, independent of --nbrdebug.
    // Loop task like the snapshot above. The minute guard only saves the call on every other pass.
    {
        static uint16_t s_nbr_sweep_min = 0xFFFF;
        uint16_t now_min_sweep = uptimeMin16();
        if(now_min_sweep != s_nbr_sweep_min)
        {
            s_nbr_sweep_min = now_min_sweep;
            nbrSweep(nbrMatrix, now_min_sweep);
            // Consistency check masks <-> edge pool (nbr.rec kind=CHECK), once a minute with --nbrdebug only:
            // on nRF52 the instrument for a task switch in the middle of a change (concept 5).
            if(bNBRDEBUG)
                nbrLogCheck(nbrMatrix, now_min_sweep);
        }
    }
}

void loopPingTick(void)
{
    if (resendPing == 0)
        resendPing = millis();

    // LAST-PONG-01: armed after the last send; one more check tick gives it its fail verdict.
    static bool pingFinalArmed = false;
    const bool pingBudgetIsOpen = pingBudgetOpen(meshcom_settings.node_pingtime, meshcom_settings.node_pingcall, meshcom_settings.node_pingcount);

    if(pingFailCheckDue(pingFinalArmed, pingBudgetIsOpen, (int32_t)(millis() - (resendPing + meshcom_settings.node_pingtime * 1000)) > 0))
    {
        pingFinalArmed = false;
        // A target cleared since the last send (--pingcall none) gets no verdict.
        if(bPingSend && meshcom_settings.node_pingcall[0] != 0x00)
        {
            mlog('W', "msg.ping res=no_pong call=%s", meshcom_settings.node_pingcall);
            PongFail(meshcom_settings.node_pingcall);
        }
        bPingSend = false;
    }

    if(pingBudgetIsOpen)
    {
        if((int32_t)(millis() - (resendPing + meshcom_settings.node_pingtime * 1000)) > 0)
        {
            if(bPingSend)
            {
                mlog('W', "msg.ping res=no_pong call=%s", meshcom_settings.node_pingcall);
                PongFail(meshcom_settings.node_pingcall);
            }

            resendPing = millis();

            PingResult pingResult = sendPing(meshcom_settings.node_pingcall);

            // PING-FAIL-REPEAT-01: no new ping queued (refused ring, TRACK, invalid target): drop the
            // stale flag so the unanswered ping is not reported again on the next tick. Cleared after
            // sendPing(), not before: sendPing() draws "SENT" only while !bPingSend, and the
            // "PONG FAILED" frame drawn just above must stay on the OLED.
            if(pingResult != PING_QUEUED)
                bPingSend = false;

            // PING_INVALID_TARGET logs its own once-per-episode notice in sendPing().
            if(pingResult != PING_INVALID_TARGET)
            {
                if(pingResult == PING_QUEUED)
                    mlog('I', "msg.ping res=send call=%s n=%i", meshcom_settings.node_pingcall, meshcom_settings.node_pingcount);
                else
                    mlog('W', "msg.ping res=fail call=%s n=%i", meshcom_settings.node_pingcall, meshcom_settings.node_pingcount);
            }

            // TRACK is a static state: spending the budget there would run it to zero in N x pingtime
            // without anything sent. A refused ring is a real attempt and counts.
            // PING_INVALID_TARGET (LRF 2.1) is no send attempt either.
            const int pingCountBefore = meshcom_settings.node_pingcount;
            meshcom_settings.node_pingcount = pingCountAfterSend(meshcom_settings.node_pingcount, pingResult == PING_SUPPRESSED_TRACK, pingResult == PING_INVALID_TARGET);
            pingFinalArmed = pingFinalArmAfterSend(pingCountBefore, meshcom_settings.node_pingcount, pingResult == PING_QUEUED);
        }
    }
}
