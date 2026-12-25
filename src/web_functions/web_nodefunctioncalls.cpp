#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
/*
This file contains all web-based remotely callable functions
*/
#include "web_nodefunctioncalls.h"
#include "mesh_log.h"
#include "num_parse.h"   // mcTrimSpan / mcParseInt: strict slot number of mboxpurge / mboxdeliver (B5)
#include <command_functions.h>
#if defined(ESP32)
#include "aprs_is_client.h" // WEBUI-EXT-APRSWX B.7: aprsWxRefuseNow()
#endif
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <batt_functions.h> // QA-AU-09: battHardwarePresent
#include <string> 
#include <spectral_sweep.h> // B8: spectrumscan
#if defined(ENABLE_MSGSTORE)
#include <msgstore_api.h> // msgstorePurge / msgstorePurgeAll / msgstoreDeliverNow, MSGSTORE_SLOTS_MAX
#endif
#ifdef ESP32
#include <esp_partition.h> // updapply: Safeboot partition present
#include "esp32/fw_update_net.h" // AU-09 (#1187): FwNetStatus for the update callfunctions
#endif



#ifdef ESP32
#define AU_BLE_COOLDOWN_MS 300000u // "Pause Bluetooth and check": 5 min between guarded checks
#endif

#if defined(ENABLE_MSGSTORE)
// Stage 3 store node operator actions (docs/dm-stage3-wave-plan-20260914.md), moved here from call_function() (FORMAL-02 9f):
// the same WF_RETURNCODE_OKAY/FAIL convention, so the mailbox page's callfunction() calls need no special handling.
// true = handled (returnCode set). Static: test/test_web_diff/live/extract_live.py cuts this function out by name.
static bool webMsgstoreCall(funCallStruct *functionData)
{
    if (functionData->functionName.equals("mboxpurge"))
    {
        if (functionData->functionParameter.equals("all"))
        {
            msgstorePurgeAll();
            functionData->returnCode = WF_RETURNCODE_OKAY;
        }
        else
        {
            // B5: space/tab trimmed, then a whole number 0..MSGSTORE_SLOTS_MAX-1; "abc", "", "1x", "+1" are refused (were slot 0 / 1)
            const char *ps = functionData->functionParameter.c_str();
            size_t pn = functionData->functionParameter.length();
            mcTrimSpan(&ps, &pn);
            int32_t slot = 0;
            functionData->returnCode = (mcParseInt(ps, pn, 0, MSGSTORE_SLOTS_MAX - 1, &slot) && msgstorePurge(slot)) ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;
        }
    }
    else if (functionData->functionName.equals("mboxdeliver"))
    {
        const char *ps = functionData->functionParameter.c_str();
        size_t pn = functionData->functionParameter.length();
        mcTrimSpan(&ps, &pn);
        int32_t slot = 0;
        functionData->returnCode = (mcParseInt(ps, pn, 0, MSGSTORE_SLOTS_MAX - 1, &slot) && msgstoreDeliverNow(slot)) ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;
    }
    else
        return false;
    return true;
}
#endif

void webFunctionCall(funCallStruct* functionData) {
#if defined(ENABLE_MSGSTORE)
    if (webMsgstoreCall(functionData))
        return;
#endif
    bool bPhoneReady = (isPhoneReady == 1);

    //Serial.printf("##### Executing: %s with param: %s\n", functionData->functionName, functionData->functionParameter);
    // B8 (FORMAL-02 wave 8): the spectrum sweep runs only on this explicit action (/callfunction/), never
    // on the page GET. One blocking run; LoRa is off air meanwhile.
    if(functionData->functionName.compareTo("spectrumscan")==0) {
        functionData->returnCode = spectralSweepRun() == SPS_OK ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;
        return;
    } else
    if(functionData->functionName.compareTo("sendpos")==0) {
        functionData->returnCode = WF_RETURNCODE_OKAY;
        if(bDisplayTrack) {
            commandAction((char*)"--sendtrack", bPhoneReady);
            //Serial.println("SendTrack");
        } else {
            commandAction((char*)"--sendpos", bPhoneReady);
            //Serial.println("SendPos");
        }
        functionData->returnCode = posSendDone() ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;   // nothing went out: no position, 30 s spacing
        return;
    } else
    if(functionData->functionName.compareTo("reboot")==0) {
                commandAction((char*)"--reboot", bPhoneReady);
    }
    #ifdef ESP32
    if(functionData->functionName.compareTo("otaupdate")==0) {
                // OTA-BTN-01: commandAction() returns only when auRebootToSafeboot() refused (a success restarts the node
                // and the request gets no answer). Report the reason: {"otaupdate":"failed","why":"dio|nopart|bootset"}.
                auSafebootRefuseReset();
                commandAction((char*)"--ota-update", bPhoneReady);
                functionData->returnCode = WF_RETURNCODE_FAIL;
                functionData->why = auSafebootRefuseWhy();
                return;
    }
    #endif
    #ifdef ESP32
    // MCFW-WX1 / WEB-UI-02: "Send weather report now" of the APRS-IS weather card, through the console command
    // (it refuses without a WX call and says why on the console; the card shows the state on the Info page).
    if(functionData->functionName.compareTo("sendaprswx")==0) {
        // WEBUI-EXT-APRSWX B.7: the same refusal as the console, with its reason in "why"
        const char *awWhy = aprsWxRefuseNow();
        if(awWhy != NULL) {
            functionData->returnCode = WF_RETURNCODE_FAIL;
            functionData->why = awWhy;
            return;
        }
        commandAction((char*)"--sendaprswx", bPhoneReady);
        functionData->returnCode = WF_RETURNCODE_OKAY;
        return;
    }
    #endif
    #ifdef ESP32
    // AU-09 (#1187) / AU web GUI: firmware update actions of the Info page row, routed through "--update <verb>".
    // OKAY when the job started (or the image is already staged), FAIL otherwise.
    if(functionData->functionName.compareTo("updcheck")==0) {
        // "Pause Bluetooth and check" (state G, campaign section 7): only right after a lowheap_phone result and while
        // a phone still holds the link. The cooldown is its own (5 min), apart from the 60 s of the manual check.
        if(functionData->functionParameter.equals("ble")) {
            static uint32_t s_lastBleMs = 0;
            static bool s_bleDone = false;
            const uint32_t bleNowMs = millis();
            FwNetStatus bs;
            fwNetGetStatus(bs);
            if(bs.state == FWS_BUSY || auBleGuardActive() || !fwNetPhoneHeld() ||
               strncmp(bs.lastErr, "lowheap_phone", 13) != 0 || (bs.lastErr[13] != '\0' && bs.lastErr[13] != ' ') ||
               (s_bleDone && (uint32_t)(bleNowMs - s_lastBleMs) < AU_BLE_COOLDOWN_MS)) {
                functionData->returnCode = WF_RETURNCODE_FAIL;
                return;
            }
            // state C (a newer installable release is known, nothing staged): check and download under one guard
            const bool chain = bs.availNewer && bs.availTag[0] != '\0' && bs.installable && !bs.staged;
            const bool ok = auBleGuardRequest(chain);
            if(ok) {
                s_lastBleMs = bleNowMs;
                s_bleDone = true;
            }
            mlog('I', "au.web ble=%s chain=%d", ok ? "ok" : "refused", chain ? 1 : 0);
            functionData->returnCode = ok ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;
            return;
        }
        // GitHub allows 60 unauthenticated API calls per hour per public IP: 60 s between manual checks
        static uint32_t s_lastCheckMs = 0;
        static bool s_checked = false;
        const uint32_t nowMs = millis();
        if(s_checked && (uint32_t)(nowMs - s_lastCheckMs) < 60000u) {
            functionData->returnCode = WF_RETURNCODE_FAIL;
            return;
        }
        commandAction((char*)"--update check", bPhoneReady);
        FwNetStatus au;
        fwNetGetStatus(au);
        const bool started = (au.state == FWS_BUSY);
        if(started) {
            s_lastCheckMs = nowMs;
            s_checked = true;
        }
        functionData->returnCode = started ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;
        return;
    } else
    if(functionData->functionName.compareTo("updinstall")==0) {
        commandAction((char*)"--update install", bPhoneReady);
        FwNetStatus au;
        fwNetGetStatus(au);
        const bool already = au.staged && au.availTag[0] != '\0' && strcmp(au.stagedTag, au.availTag) == 0;
        functionData->returnCode = (au.state == FWS_BUSY || already) ? WF_RETURNCODE_OKAY : WF_RETURNCODE_FAIL;
        return;
    } else
    if(functionData->functionName.compareTo("updapply")==0) {
        // validate first, answer the real result, reboot after the answer left (auRequestApplyReboot, 500 ms)
        FwNetStatus au;
        fwNetGetStatus(au);
        FwStageRecord rec;
        if(!fwBattOk(battHardwarePresent(), global_batt)) {   // QA-AU-09
            mlog('W', "au.apply res=refuse why=low_batt");
            functionData->returnCode = WF_RETURNCODE_FAIL;
            return;
        }
        if(au.state == FWS_BUSY || !fwNetLoadRecord(rec) || !fwNetSafebootCapable() ||
           esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, "safeboot") == nullptr) {
            functionData->returnCode = WF_RETURNCODE_FAIL;
            return;
        }
        if(fwNetVerifyPending(rec.tag)) {
            // AU-30: the dry run was deferred (no memory after the download): restart into the app for the verify
            // boot, which hands over itself when it passes. Same answer-first timing as the handover.
            if(!fwNetArmVerifyBoot(rec.tag)) {
                functionData->returnCode = WF_RETURNCODE_FAIL;
                return;
            }
            mlog('I', "au.apply res=verify ver=%s", rec.tag);
            auRequestVerifyReboot();
            functionData->returnCode = WF_RETURNCODE_OKAY;
            return;
        }
        if(!fwNetMarkHandover(rec.tag)) {   // before the reboot, as in --update apply
            functionData->returnCode = WF_RETURNCODE_FAIL;
            return;
        }
        mlog('I', "au.apply res=handover ver=%s", rec.tag);
        auRequestApplyReboot();
        functionData->returnCode = WF_RETURNCODE_OKAY;
        return;
    }
    #endif


    //if nothiung matched, then the function is not known.
    functionData->returnCode = WF_RETURNCODE_FAIL;
    return;
}
#endif
