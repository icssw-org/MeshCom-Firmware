// PWR-02: nRF52 (RAK4631) glue of the low-power relay profile. Overview and constants: lowpower_nrf52.h.
#include "lowpower_nrf52.h"

#if defined(NRF52_SERIES) && MC_LP_SUPPORTED

#include <Arduino.h>
#include <nrf_soc.h>
#include <Wire.h>   // sd_power_mode_set()

#include "configuration.h"          // TRICKLE_IMAX_S, POSINFO_INTERVAL
#include "loop_functions_extern.h"  // bGPSON, bDisplayOff, bDisplayIsOff, bGATEWAY, bWEBSERVER, bEXTUDP, bAPPLINK
#include "meshcom_settings.h"
#include "loop_functions.h"         // sendDisplay1306()

void lowpowerNrf52Apply(void)
{
    // Runtime flags only, no save_settings(): the stored settings stay as they are.
    bGPSON = false;
    bDisplayOff = true;
    bGATEWAY = false;
    bWEBSERVER = false;
    bEXTUDP = false;
    bAPPLINK = false;

    const uint32_t postime = lpEffectivePosIntervalS(true, (uint32_t)(meshcom_settings.node_postime > 0 ? meshcom_settings.node_postime : POSINFO_INTERVAL));

    // The mode is printed at boot (and by --info): a node switched to low power by mistake has no web page
    // until it is switched back over BLE or serial.
    Serial.printf("[LPR];profile;on;board;rak4631;gps;off;display;off;eth;off;ble;on;postime;%lu;heymax;%u;power_mode;%s;rail_3v3s;%s\n",
                  (unsigned long)postime, (unsigned)TRICKLE_IMAX_S,
                  LP_NRF_LOWPWR_MODE ? "lowpwr" : "constlat", LP_NRF_CUT_3V3S ? "off" : "on");
}

void lowpowerNrf52LoopTail(void)
{
    static bool s_done = false;
    if (!s_done)
    {
        s_done = true;

        // Display: the blank the loop does when the display-off timer ends (nrf52loop() DisplayOffWait branch).
        bDisplayIsOff = true;
        sendDisplay1306(true, true, 0, 0, (char *)"#C");

        // GPS: setup() probed it and gpsBootApplyPower() found nothing to cut on the RAK (no GPS_POWER_PIN), so the
        // RAK12500 stays powered. Close its UART (only an open port: end() of a closed one hangs, see
        // WZ_GPS_Deactivate()) and cut the 3V3_S rail, the same cut as nrf52EnterDeepSleep(). The rail also feeds the
        // W5100S and the slot modules; a later --gps on does not bring the rail back, the profile ends with a reboot.
        bool railCut = false;
        #if LP_NRF_CUT_3V3S
        #if defined(ENABLE_RAK_GPS)
        if (Serial1)
            Serial1.end();
        #endif
        // Scan the I2C bus while the rail is still on: every answering device may sit on 3V3_S (slot modules, IO
        // expander, OLED header) and would hang the timeout-less nRF52 Wire once unpowered. Cut only an empty bus.
        uint8_t found[16];
        unsigned nfound = 0;
        for (uint8_t a = 0x08; a < 0x78; a++)
        {
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0)
            {
                if (nfound < sizeof(found))
                    found[nfound] = a;
                nfound++;
            }
        }
        if (lpRailCutAllowed(nfound))
        {
            pinMode(WB_IO2, OUTPUT);
            digitalWrite(WB_IO2, LOW);
            railCut = true;
        }
        else
        {
            char names[120];
            lpFormatFound(found, nfound < sizeof(found) ? nfound : sizeof(found), names, sizeof(names));
            char hint[220];
            snprintf(hint, sizeof(hint), "3.3 V slot rail stays on, found on I2C: %s. These modules keep drawing power.", names);
            lowpowerSetKeptReason(hint);
            Serial.printf("[LPR];kept;rail_3v3s;found;%s\n", names);
            Serial.printf("Low power hint: %s\n", hint);
        }
        #endif

        // The boot code set NRF_POWER_MODE_CONSTLAT (late in nrf52setup()); this is the SoftDevice call, the mode
        // only changes how the CPU idles in sd_app_evt_wait().
        #if LP_NRF_LOWPWR_MODE
        (void)sd_power_mode_set(NRF_POWER_MODE_LOWPWR);
        #endif

        Serial.printf("[LPR];hw;display;blank;gps_uart;closed;rail_3v3s;%s;power_mode;%s\n",
                      railCut ? "off" : "on", LP_NRF_LOWPWR_MODE ? "lowpwr" : "constlat");
    }

    // The Ethernet hardware is not initialised in the profile (and its rail is off): a runtime --gateway/--webserver/
    // --extudp/--applink would run the W5100S socket code on dead hardware and block the loop (N-20). Keep them off.
    if (bGATEWAY || bWEBSERVER || bEXTUDP || bAPPLINK)
    {
        Serial.printf("[LPR];refused;eth;gateway;%d;webserver;%d;extudp;%d;applink;%d (low-power profile: no Ethernet)\n",
                      (int)bGATEWAY, (int)bWEBSERVER, (int)bEXTUDP, (int)bAPPLINK);
        bGATEWAY = false;
        bWEBSERVER = false;
        bEXTUDP = false;
        bAPPLINK = false;
    }
}

#endif // NRF52_SERIES && MC_LP_SUPPORTED
