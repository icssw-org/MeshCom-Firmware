// D1-10 loop scheduler: ESP32 action/enabled bodies, moved verbatim out of
// esp32loop() (src/esp32/esp32_main.cpp). See src/loop_scheduler.h for the
// audit trail and why some of these are duplicated rather than shared with
// src/nrf52/loop_actions_nrf52.cpp.

#include <Arduino.h>
#include "mesh_log.h"
#include <WiFi.h>
#include <configuration.h>
#include "loop_scheduler.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "batt_functions.h"
#include "batt_pipeline.h"
#include "lora_functions.h"
#define CET_AGE_WITH_CLOCK
#include "cet_age.h"
#include "txring_functions.h"
#include "command_functions.h"
#if defined(ENABLE_MSGSTORE)
#include "msgstore_api.h"
#endif
#include <printfdeb_functions.h>

#if defined(ENABLE_MCP23017)
#include "io_functions.h"
#endif
#if defined(ENABLE_BMP390)
#include "bmp390.h"
#include "gps_functions.h"
#include "alt_qnh.h"
#include "sens_valid.h"
#endif
#if defined(ENABLE_MC811)
#include "mcu811.h"
#endif
#if defined(ENABLE_INA226)
#include "ina226_functions.h"
#endif

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
#include <t-deck/tdeck_main.h>
#endif
#if defined(BOARD_T_DECK_PRO)
#include <t-deck-pro/tdeck_pro.h>
#endif
#if defined(BOARD_T5_EPAPER)
#include <t5-epaper/t5epaper_main.h>
#endif
#include "batt_charge.h"

// heapMonTimer body reads/writes these two globals, still defined (as plain,
// non-static globals) in esp32_main.cpp.
extern unsigned long lFreeHeap;
extern unsigned long lFreePsram;

// Same PMU forward-declaration esp32_main.cpp itself carries for the
// MODUL_FW_TBEAM branch below (see esp32_main.cpp, next to `extern
// XPowersLibInterface *PMU;`).
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
#include "XPowersAXP192.tpp"
#include "XPowersAXP2101.tpp"
#include "XPowersLibInterface.hpp"
extern XPowersLibInterface *PMU;
#endif

// ---- retransmit_timer -------------------------------------------------

bool loopEnabled_retransmit(void)
{
    // esp32loop() only reaches this block `if(bRadio)`; nRF52 has no such
    // guard (see loop_scheduler.h).
    return bRadio;
}

void loopAction_retransmit(void)
{
    updateRetransmissionStatus();
#if defined(ENABLE_MSGSTORE)
    msgstoreLoop();   // S3: the main radio tick (advisor F1), not the EXTERNAL_RADIO one
#endif
    // BP-03 (DJ8MEH-RCA): age out stale BACKGROUND (HEY) ring
    // entries here, in the main-loop tick -- NOT in getNextTxSlot(),
    // which also runs on the nRF52 timer task (Advisor F1).
    txRingAgeBackground(millis(), cetDeviceClock());
}

// ---- mcp_refresh_timer -------------------------------------------------

#if defined(ENABLE_MCP23017)
void loopAction_mcpRefresh(void)
{
    // get i/o state
    if(loopMCP23017())
    {
    }
}
#endif

// ---- heapMonTimer --------------------------------------------------------

bool loopEnabled_heapMon(void)
{
    // Under `--setlog on` this block prints nothing anyway -- the heap is
    // reported once per STAT window in the `heap=` field instead -- so the
    // timer no longer runs at all, the same way it does not on nRF52. The old
    // ESP32 version kept it ticking and refreshed lFreeHeap/lFreePsram, which
    // nothing outside this block reads (see loop_scheduler.h). Console output
    // is identical either way.
    bool on = !bDisplayLog;

    if (on && heapMonTimer == 0)
        heapMonTimer = millis();

    return on;
}

// ---- [HEAP] boot marks (heap verdict 2026-10-18, 6.5) ------------------------
// One line per service, once per boot, in the format of the (init) line, so a heap drop is
// attributable from a single boot log. Unlike (init) they print under --setlog on as well
// (bench and field nodes run setlog); one short line each. The services come up in different
// places (setup, loop), so heapMarksPoll() runs once per loop pass after the service block and
// prints each mark the first time its service is up. Anchors:
//   wifi  WiFi.status()==WL_CONNECTED          udp  hasIPaddress (set by startMeshComUDP())
//   web   bweb_server_running                  mdns web up and MDNS.begin() did not fail (bMDNSOK)
//   kiss  bKISS and the link is up (kissLoop() has opened the listener in this pass)
//   netconsole  bNETCONSOLE and iWlanWait==0 (startNetConsole()/loopNetConsole() ran this pass)
//   ble   heapMarkBle(), called right after the boot bleStackStart()
//   tft   heapMarkTft() (HAS_TFT), called right after the boot initTFT()
extern bool bweb_server_running;   // web_functions.cpp
extern bool bMDNSOK;               // web_functions.cpp
extern bool hasIPaddress;          // udp_functions.cpp

static uint8_t s_heapMarksDone = 0;
#define HM_WIFI 0x01
#define HM_WEB 0x02
#define HM_MDNS 0x04
#define HM_UDP 0x08
#define HM_KISS 0x10
#define HM_NETCON 0x20
#define HM_BLE 0x40
#define HM_TFT 0x80

#define HEAP_MARK(bit, label)                                                              \
    do                                                                                     \
    {                                                                                      \
        s_heapMarksDone |= (bit);                                                          \
        mlog('I', "sys.heap free=%lu min=%d max_alloc=%d tag=%s",                              \
             (unsigned long)ESP.getFreeHeap(), (int)ESP.getMinFreeHeap(),                          \
             (int)ESP.getMaxAllocHeap(), label);                                                   \
    } while (0)

void heapMarkBle(void)
{
    if (!(s_heapMarksDone & HM_BLE))
        HEAP_MARK(HM_BLE, "ble");
}

void heapMarkTft(void)
{
    if (!(s_heapMarksDone & HM_TFT))
        HEAP_MARK(HM_TFT, "tft");
}

void heapMarksPoll(void)
{
    // HM_BLE is set by heapMarkBle() (BLE start), not by this poll.
    const uint8_t pollBits = HM_WIFI | HM_WEB | HM_MDNS | HM_UDP | HM_KISS | HM_NETCON;
    if ((s_heapMarksDone & pollBits) == pollBits)
        return;

    // Boot window over: services that are disabled or absent never reach their mark. Declare
    // them done (no line printed) so the poll stops instead of running every loop forever.
    if (millis() >= 120000UL)
    {
        s_heapMarksDone |= pollBits;
        return;
    }

    const bool wifiUp = (WiFi.status() == WL_CONNECTED);
    if (wifiUp && !(s_heapMarksDone & HM_WIFI))
        HEAP_MARK(HM_WIFI, "wifi");
    if (wifiUp && hasIPaddress && !(s_heapMarksDone & HM_UDP))
        HEAP_MARK(HM_UDP, "udp");
    if (bweb_server_running && !(s_heapMarksDone & HM_WEB))
        HEAP_MARK(HM_WEB, "web");
    if (bweb_server_running && bMDNSOK && !(s_heapMarksDone & HM_MDNS))
        HEAP_MARK(HM_MDNS, "mdns");
#ifndef DISABLE_KISS_TCP
    if (bKISS && wifiUp && !(s_heapMarksDone & HM_KISS))
        HEAP_MARK(HM_KISS, "kiss");
#else
    s_heapMarksDone |= HM_KISS;
#endif
#ifndef DISABLE_NET_CONSOLE
    if (bNETCONSOLE && iWlanWait == 0 && !(s_heapMarksDone & HM_NETCON))
        HEAP_MARK(HM_NETCON, "netconsole");
#else
    s_heapMarksDone |= HM_NETCON;
#endif
}

void loopAction_heapMon(void)
{
    if(ESP.getFreeHeap() != lFreeHeap || ESP.getFreePsram() != lFreePsram)
    {
        lFreeHeap = ESP.getFreeHeap();
        lFreePsram = ESP.getFreePsram();

#if defined(BOARD_HAS_PSRAM)
        mlog('I', "sys.heap free=%lu min=%u max_alloc=%u tag=mon psram=%lu",
             (unsigned long)lFreeHeap, (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMaxAllocHeap(), (unsigned long)lFreePsram);
#else
        mlog('I', "sys.heap free=%lu min=%u max_alloc=%u tag=mon",
             (unsigned long)lFreeHeap, (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
#endif
    }
}

// ---- BMP3TimeWait ----------------------------------------------------

#if defined(ENABLE_BMP390)
void loopAction_bmp3(void)
{
    if(loopBMP390())
    {
        // APP-SENS-01: a bad read never overwrites a quantity another good read stamped within the limit (sensMayWrite)
        const uint32_t now = (uint32_t)millis();
        const bool press_good = isfinite(getPress3()) && getPress3() > 0.0;   // a pressure of 0 is no reading
        if(sensMayWrite(SENSQ_PRES, press_good, now))
        {
            meshcom_settings.node_press = getPress3();
            if(press_good)
                sensStamp(SENSQ_PRES, now);
        }
        if(!aht20_found)
        {
            const bool temp_good = isfinite(getTemp3());
            if(sensMayWrite(SENSQ_TEMP, temp_good, now))
            {
                meshcom_settings.node_temp = getTemp3();
                node_temp_ok = temp_good;   // concept B.8: loopBMP390() delivered
                if(temp_good)
                    sensStamp(SENSQ_TEMP, now);
            }
        }
        // ALT-QNH wave 6b: one QNH formula (0.0 = unknown). /F= is the barometric altitude against the base
        // (bmp390BaseSet via baroBaseRelatch), the same meaning as on BMx280/BME680; 0 until a base exists.
        const float qnh_bmp3 = qnhFromQfe((float)getPress3(), (float)getTemp3(), nodeAltNow());
        if(sensMayWrite(SENSQ_QNH, press_good && isfinite(qnh_bmp3), now))
        {
            meshcom_settings.node_press_asl = isfinite(qnh_bmp3) ? qnh_bmp3 : 0.0f;
            if(press_good && isfinite(qnh_bmp3))
                sensStamp(SENSQ_QNH, now);
        }
        baroBaseEnsure();   // a stored altitude anchors the base before the altitude is read
        const int alt_bmp3 = getPressALT3();
        if(sensMayWrite(SENSQ_ALT, press_good && alt_bmp3 != 0, now))   // 0 = no base yet
        {
            meshcom_settings.node_press_alt = alt_bmp3;
            if(press_good && alt_bmp3 != 0)
                sensStamp(SENSQ_ALT, now);
        }
    }
}
#endif

// ---- MCU811TimeWait ----------------------------------------------------

#if defined(ENABLE_MC811)
bool loopEnabled_mcu811(void)
{
    // ESP32 never seeds MCU811TimeWait (unlike nRF52 -- see loop_scheduler.h);
    // it starts at its 0 default and fires whenever it first crosses 60 s.
    return bMCU811ON && mcu811_found;
}

void loopAction_mcu811(void)
{
    // read MCU-811 Sensor
    if(loopMCU811())
    {
        meshcom_settings.node_co2 = geteCO2();
        if(isfinite(geteCO2()))
            sensStamp(SENSQ_CO2, (uint32_t)millis());   // APP-SENS-01: loopMCU811() is true only for a good read

        if(wx_shot)
        {
            commandAction((char*)"--wx", isPhoneReady, false);
            wx_shot = false;
        }
    }
}
#endif

// ---- INA226TimeWait ----------------------------------------------------

#if defined(ENABLE_INA226)
bool loopEnabled_ina226(void)
{
    bool on = bINA226ON && ina226_found;

    // Old code's `if(INA226TimeWait==0) INA226TimeWait=millis()-10000;` ran
    // nested inside this exact guard, every pass -- keep it nested here too
    // (it must NOT run while disabled: the sensor can be turned on well
    // after boot via a runtime command, and re-seeding only takes effect
    // once, guarded by INA226TimeWait still being its 0 default).
    if (on && INA226TimeWait == 0)
        INA226TimeWait = millis() - 10000;

    return on;
}

void loopAction_ina226(void)
{
    // read INA226 Sensor
    if(loopINA226())
    {
        // APP-SENS-01: after a bus error the library returns 0 for all four: that is no reading, it does not overwrite a
        // value read within the limit (sensMayWrite), and it never stamps
        const uint32_t now = (uint32_t)millis();
        const bool ina_good = ina226ReadOk();
        if(sensMayWrite(SENSQ_INA, ina_good, now))
        {
            meshcom_settings.node_vbus = getvBUS();
            meshcom_settings.node_vshunt = getvSHUNT();
            meshcom_settings.node_vcurrent = getvCURRENT();
            meshcom_settings.node_vpower = getvPOWER();
            if(ina_good)
                sensStamp(SENSQ_INA, now);
        }
    }
}
#endif

// ---- BattTimeWait ----------------------------------------------------
// The scheduler entry is the 100 ms TICK of the battery sampler, not a 30 s
// read (loopInterval_battCheck, see src/loop_scheduler.h). enabled() carries
// the `tx_is_active == false && is_receiving == false` guard: a tick that
// falls into a TX/RX window is skipped, which is the battery concept's "no
// samples during TX". What is actually sampled, and how often, is decided
// per board by batt_pipeline.h battSchedTick() (read_batt() for the ADC
// path, the local FIXED 1 s scheduler for the PMU path below).

// Sample counter both battery files export (incremented once per real READ).
// Declared here so this file compiles no matter which of them a board links.
uint32_t battSampleCount(void);

#if defined(MODUL_FW_TBEAM) && !defined(DISABLE_BATTERY)
// PMU path: one PMU read per second (FIXED profile, never ARM), the battery
// voltage goes through the shared EMA and the percent comes from the shared
// curve, same as every other board.
static batt_sched_t s_pmuSched;
static batt_ema_t   s_pmuEma;
static bool         s_pmuInit = false;
#endif

void loopAction_battCheck(void)
{
    #if defined(DISABLE_BATTERY)

        // Board without battery measurement: report "not measurable", as the
        // MODUL_FW_TBEAM branch below does without a PMU.
        global_batt = 0;
        global_proz = 0;
        battProbeState = BATT_PROBE_NONE;

    #elif defined(MODUL_FW_TBEAM)
        if(!s_pmuInit)
        {
            battSchedInit(&s_pmuSched, BATT_SCHED_PROFILE_FIXED);
            battEmaInit(&s_pmuEma, BATT_EMA_TAU_MS_DEFAULT);
            s_pmuInit = true;
        }

        const uint32_t now = millis();
        if(battSchedTick(&s_pmuSched, now) != BATT_SCHED_READ)
            return;   // cached global_batt/global_proz stay valid between reads

        int pmu_proz=0;
        if(PMU != NULL)
        {
            const float pmu_mv = (float)PMU->getBattVoltage();

            // BAT-04: charge state (+ net current on the AXP192 only), one store.
            BattChargeInfo bci = { BCS_UNKNOWN, false, 0 };
            bci.state = battChargeClassify(PMU->isVbusIn(), PMU->isBatteryConnect(), PMU->isCharging());
            if(PMU->getChipModel() == XPOWERS_AXP192)
            {
                // AXP2101 has no battery current ADC: ma stays invalid there.
                XPowersAXP192 *axp = static_cast<XPowersAXP192 *>(PMU);
                const float chg_ma = axp->getBatteryChargeCurrent();
                const float dis_ma = axp->getBattDischargeCurrent();
                // 13-bit ADC x 0.5 mA tops out at 4095.5 mA; a failed I2C read returns 0xFFFF
                // (32767.5 mA), which must not show up as a measurement.
                if(chg_ma <= 4095.5f && dis_ma <= 4095.5f)
                {
                    bci.ma = battNetMa(chg_ma, dis_ma);
                    bci.ma_valid = true;
                }
            }
            global_batt_charge = bci;
            pmu_proz = (int)PMU->getBatteryPercent();   // only the "no battery" verdict, see below

            // no BATT
            if(pmu_proz < 0)
            {
                if(bDisplayCont)
                    mlog('D', "batt.state why=no_pack");

                // Fresh seed when a cell is plugged in later.
                battEmaInit(&s_pmuEma, BATT_EMA_TAU_MS_DEFAULT);

                // No cell: report "not measurable" like every other board without one (0 mV, 0 %, probe NONE):
                // no /B= tag on air, "USB" on display and web. Before, the 5 V USB rail went out as battery
                // voltage with 100 % (T-Beam, 2026-12-12).
                global_batt = 0;
                global_proz = 0;
                battProbeState = BATT_PROBE_NONE;
            }
            else
            {
                battProbeState = BATT_PROBE_ACTIVE_HIGH;   // a cell plugged in later: /B= is sent again
                global_batt = battEmaUpdate(&s_pmuEma, pmu_mv, now);
                global_proz = (int)battPercent(global_batt, meshcom_settings.node_maxv * 1000.0f);

                if(global_proz < 1.0 && global_batt < 3200.0)
                    global_proz = 2;
            }
        }
        else
        {
            global_batt = 0;
            global_proz = 0;
            global_batt_charge = { BCS_UNKNOWN, false, 0 };

            // Ohne PMU gibt es keine Messung. Ohne diese Zeile wuerde
            // PositionToAPRS() jetzt dauerhaft "/B=000" senden und damit
            // "Akku leer" behaupten, wo in Wahrheit "nicht messbar" gilt --
            // genau die Falschmeldung, die der /B=000-Fix beseitigen soll.
            battProbeState = BATT_PROBE_NONE;
        }

        // One PMU read per second now: print at most every 10 s (upstream cadence),
        // or --display cont floods the console.
        static uint32_t s_lastPmuPrint = 0;
        if(bDisplayCont && (uint32_t)(millis() - s_lastPmuPrint) >= 10000UL)
        {
            s_lastPmuPrint = millis();
            char chgtxt[40];
            const BattChargeInfo chg_snap = global_batt_charge;
            battChargeFormat(chgtxt, sizeof(chgtxt), chg_snap);
            mlog('D', "batt.state raw_v=%.1f pct=%d pmu_pct=%d text=\"%s\"", global_batt, global_proz, pmu_proz, chgtxt);
        }
    #else

        // read_batt() returns the FILTERED mV (cached between its own samples,
        // see batt_pipeline.h); print/label only when it took a new sample.
        static uint32_t s_lastSampleCount = 0;

        global_batt = read_batt();
        global_proz = mv_to_percent(global_batt);

        #if defined(BOARD_T_DECK_PRO) || defined(BOARD_T5_EPAPER)
        // BAT-04b: BQ25896 + BQ27220 charge state, every 5 s (shared I2C bus), only after both inits.
        {
            static uint32_t s_lastBqRead = 0;
            #if defined(BOARD_T_DECK_PRO)
            const bool bq_ok = peri_init_st[E_PERI_BQ25896] && peri_init_st[E_PERI_BQ27220];
            #else
            const bool bq_ok = peri_buf[E_PERI_BQ25896] && peri_buf[E_PERI_BQ27220];
            #endif
            const uint32_t bq_now = millis();
            if(bq_ok && (s_lastBqRead == 0 || (uint32_t)(bq_now - s_lastBqRead) >= 5000UL))
            {
                s_lastBqRead = bq_now ? bq_now : 1;
                BQ27220BatteryStatus bq_bs;
                bq_bs.full = 0xFFFF;
                const bool bq_read_ok = bq27220.getBatteryStatus(&bq_bs);
                // LIVE-14: bq values only when the read succeeded (BATTPRES bit), else keep the old charge state
                const bool bq_batt = bq_read_ok && battBqPresent(bq_bs.full, bq27220.getVoltage());
                if(bq_read_ok)
                    global_batt_charge = battChargeFromBq(PPM.isVbusIn(), bq_batt, PPM.isCharging(), bq27220.getCurrent());
            }
        }
        #endif

        const uint32_t sampleCount = battSampleCount();
        if(sampleCount != s_lastSampleCount)
        {
            s_lastSampleCount = sampleCount;

            #ifndef USE_BATT
            // FIXED boards sample every second now: print at most every 10 s
            // (upstream cadence), or --display cont floods the console.
            static uint32_t s_lastBattPrint = 0;
            if(bDisplayCont && (uint32_t)(millis() - s_lastBattPrint) >= 10000UL)  // neue Ausgabe erfolgt in batt_functions
            {
                s_lastBattPrint = millis();
                #if not defined(BOARD_T_DECK_PRO) and not defined(BOARD_TBEAM_1W)
                mlog('D', "batt.state v=%.2f pct=%d max_v=%.3f", global_batt/1000., global_proz, meshcom_settings.node_maxv);
                #endif
            }
            #endif

            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            // Only touch the label (a TFT flush) when the shown text changes.
            static int s_lastLabelCv = -1;
            static int s_lastLabelPct = -1;
            const int labelCv = (int)(global_batt / 10.0f);
            if(labelCv != s_lastLabelCv || (int)global_proz != s_lastLabelPct)
            {
                s_lastLabelCv = labelCv;
                s_lastLabelPct = (int)global_proz;
                tdeck_update_batt_label(global_batt/1000., global_proz);
            }
            #endif
        }

    #endif
}
