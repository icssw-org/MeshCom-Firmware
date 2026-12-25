// PWR-02: ESP32 glue of the low-power relay profile. Decision logic: lowpower_relay.h.
// Compiled into the Heltec V3 images only (BOARD_HELTEC_V3); runs when lowpowerActive() (lowpower_profile.h: stored
// setting node_lowpower, latched at boot), the hooks in esp32_main.cpp call it only then.
//
// Hardware facts this relies on (Heltec V3, ESP32-S3):
// - Console is UART0 behind the CP2102 bridge (ARDUINO_USB_CDC_ON_BOOT unset in the env), so the
//   serial port survives every light sleep; there is no USB-CDC re-enumeration. Bytes arriving
//   while the chip sleeps are lost (UART clock gated); the UART wake below wakes the node on the
//   first edges and the console hold (LP_CONSOLE_HOLD_MS) then keeps it awake for typing.
// - millis() is esp_timer_get_time() / 1000; esp_timer is corrected from the RTC timer after a
//   light sleep (IDF sleep_modes.c), so millis() keeps counting across the sleep. FreeRTOS tick
//   count is NOT advanced by esp_light_sleep_start() (no tickless idle here): tick-based waits
//   (vTaskDelay, xTaskGetTickCount) see no time pass while asleep.
// - The SX1262 keeps receiving in continuous RX while the host sleeps. DIO1 is mapped to RX_DONE
//   only (RADIOLIB_IRQ_RX_DEFAULT_MASK), so the first host-visible event of a packet is its end.
// - BLE (NimBLE, stays on: the only remote path back out): the controller has no modem sleep in the prebuilt
//   sdkconfig, it advertises only while the chip is awake, host timers (FreeRTOS tick) stand still in a light sleep.
//   Hence the duty cycle: sleep <= LP_SLEEP_CAP_MS, then awake >= LP_AWAKE_WINDOW_MS (lpCanSleep), and no sleep
//   while a phone is connected. Default advertising interval 30-60 ms: no setting needed.

#include "mesh_log.h"
#if defined(BOARD_HELTEC_V3)

#include "lowpower_relay.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <soc/gpio_struct.h>
#include <atomic>

#include "configuration.h"          // LORA_DIO1 (variants/heltec_wifi_lora_32_V3/configuration.h:59)
#include "loop_functions_extern.h"  // tx_is_active, is_receiving, iReceiveTimeOutTime, csma_timeout, timers, b* flags
#include "meshcom_settings.h"
#include "gps_functions.h"          // WZ_GPS_Deactivate()
#include "lora_rx_park.h"           // rxParkCount()
#include "txring_functions.h"       // txRingDepth()
#include "esp32_sleep.h"            // esp32SleepOledPowerSave(), esp32SleepConsoleDrain()

#if !defined(LORA_DIO1)
#error "PWR-02: LORA_DIO1 (SX1262 DIO1/IRQ pin) is not defined for this board"
#endif
static_assert(LORA_DIO1 < 32, "PWR-02: the GPIO.status_w1tc clear below covers GPIO 0-31 only");

// Radio state, all defined in esp32_main.cpp (radio block, lines 1245-1265).
extern std::atomic<bool> receiveFlag;               // DIO1 fired, packet not read yet
extern std::atomic<bool> bEnableInterruptReceive;   // RX IRQ gate (false during CAD/scan/restart)
extern std::atomic<bool> transmittedFlag;           // TX-done IRQ not yet handled
extern std::atomic<bool> bEnableInterruptTransmit;  // TX started, TX-done IRQ pending
extern volatile bool deviceConnected;               // BLE client connected (BLC-01)
void setFlagReceive(void);                          // the DIO1 ISR RadioLib calls (esp32_main.cpp)

bool lowpowerPacketMidAir(void);                    // a preamble/header is in the air (esp32_main.cpp, wraps loraPacketMidAir)

static bool     s_consoleSeen = false;
static uint32_t s_lastConsoleMs = 0;
static bool     s_bootHoldDone = false;   // one-shot, see lpBootHoldDone()
static bool     s_haveSlept = false;
static uint32_t s_lastWakeMs = 0;         // millis() at the end of the last light sleep

// Counters for PWR-01 measurements, printed every 15 min as one [LPR] line.
static uint32_t s_sleeps = 0, s_sleptMs = 0, s_wakeDio1 = 0, s_wakeTimer = 0, s_wakeUart = 0, s_rejects = 0;
static uint32_t s_rejectHoldUntil = 0;
// Power hint (what held the sleep off), static buffers only.
static LpAcct s_acct;
static bool   s_acctInit = false;
static char   s_keptText[240];     // composed hint (live blocker or last finished period)
static char   s_keptShares[160];   // machine line
static LpAcct s_prev;              // last finished period, kept to refresh the "N min ago" text
static uint32_t s_prevTotalMs = 0, s_prevEndMs = 0;
static bool   s_prevValid = false;
static bool   s_hintInit = false, s_hintPhone = false, s_hintWifi = false;
static uint32_t s_hintAge = 0, s_hintSerial = 0, s_prevSerial = 0;

void lowpowerRelaySetup(void)
{
    // WiFi off: runtime flags only, the stored settings stay as they are (no save_settings()).
    // These are every flag esp32loop()'s network block starts WiFi for; the boot start in setup()
    // also asks for the auto update (node_autoupd) and is gated at its call site (lowpowerActive()).
    bWEBSERVER = false;
    bWIFIAP = false;
    bGATEWAY = false;
    bEXTUDP = false;
    bNETCONSOLE = false;
    bKISS = false;
    bAPRSWX = false;
    WiFi.mode(WIFI_OFF);

    // Display off (runtime). The OLED goes into power-save; Vext stays on: the display wake paths
    // (message wake, button) still draw over I2C and would hit an unpowered panel.
    bDisplayOff = true;
    bDisplayIsOff = true;
    esp32SleepOledPowerSave();

    // GPS off (runtime), same calls as --gps off without the save.
    bGPSON = false;
    gpsDetected = false;
    WZ_GPS_Deactivate();

    // POS at most hourly. HEY keeps the normal ceiling TRICKLE_IMAX_S (neighbour matrix timing, operator 2026-12-17).
    // The loop re-applies this before every beacon-due test (lpEffectivePosIntervalS, esp32_main.cpp): the GPS block,
    // --postime and the GPS commands overwrite posinfo_interval.
    posinfo_interval = lpEffectivePosIntervalS(true, (uint32_t)(meshcom_settings.node_postime > 0 ? meshcom_settings.node_postime : POSINFO_INTERVAL));

    setCpuFrequencyMhz(LP_CPU_MHZ);

    if (!LP_LIGHT_SLEEP_ENABLED)
        lowpowerSetKeptReason("Light sleep is off in this build: the CPU stays awake between packets.");   // power hint, set once

    // The mode is printed at boot (and by --info): a node switched to low power by mistake has no WiFi and no web page
    // until it is switched back over BLE or serial.
    mlog('I', "sys.low_power what=profile on=1 board=heltec_v3 cpu=%u postime=%lu heymax=%u light_sleep=%u sleep_cap_ms=%u awake_ms=%u boot_hold_ms=%u",
         (unsigned)getCpuFrequencyMhz(), (unsigned long)posinfo_interval, (unsigned)TRICKLE_IMAX_S,
         (unsigned)LP_LIGHT_SLEEP_ENABLED, (unsigned)LP_SLEEP_CAP_MS, (unsigned)LP_AWAKE_WINDOW_MS,
         (unsigned)LP_BOOT_HOLD_MS);
}

static void lpFillState(LpState &s, uint32_t now)
{
    s.nowMs = now;
    s.radioUp = bRadio;
    s.txActive = tx_is_active;
    s.txIrqArmed = bEnableInterruptTransmit;
    s.txDonePending = transmittedFlag;
    s.rxIrqDisarmed = !bEnableInterruptReceive;
    s.rxFlagPending = receiveFlag;
    s.rxReading = is_receiving;
    s.rxParked = rxParkCount() > 0;
    s.dio1High = digitalRead(LORA_DIO1) == HIGH;
    s.txRingBusy = txRingDepth() > 0
        ;
    s.csmaGatePending = iReceiveTimeOutTime == 0 && !bEnableInterruptTransmit;
    s.serialInput = Serial.available() > 0;
    s.phoneConnected = deviceConnected;
    s.wifiOn = WiFi.getMode() != WIFI_OFF;
    s.consoleSeen = s_consoleSeen;
    s.lastConsoleMs = s_lastConsoleMs;
    s.bootHoldDone = s_bootHoldDone;
    s.haveSlept = s_haveSlept;
    s.lastWakeMs = s_lastWakeMs;
    // SPI read last, and only when nothing cheaper already blocks (lowpowerRelayLoopTail re-checks).
    s.packetMidAir = false;
}

void lowpowerRelayLoopTail(void)
{
    const uint32_t now = millis();

    s_bootHoldDone = lpBootHoldDone(s_bootHoldDone, now);

    if (Serial.available() > 0)
    {
        s_consoleSeen = true;
        s_lastConsoleMs = now;
    }

    if (!s_acctInit)
    {
        lpAcctInit(s_acct, now);
        s_acctInit = true;
    }

    if (lpAcctPeriodDue(s_acct, now))
    {
        mlog('I', "sys.low_power what=stat sleeps=%lu slept_ms=%lu dio1=%lu timer=%lu uart=%lu reject=%lu",
             (unsigned long)s_sleeps, (unsigned long)s_sleptMs, (unsigned long)s_wakeDio1,
             (unsigned long)s_wakeTimer, (unsigned long)s_wakeUart, (unsigned long)s_rejects);
        // Close the open segment into the finished period, then restart the counters (the segment carries over).
        lpAcctNote(s_acct, now, s_acct.lastBlocker);
        if (LP_LIGHT_SLEEP_ENABLED)
        {
            // Power hint: what held the light sleep off in the last period. The machine line has every reason, the
            // stored text only what a person can act on (lpFormatShares).
            const uint32_t total = (uint32_t)(now - s_acct.periodStartMs);
            lpFormatSharesEx(s_acct.ms, total, s_keptShares, sizeof(s_keptShares), true);
            char kept[sizeof(s_keptShares) + 16];
            snprintf(kept, sizeof(kept), "%s%sasleep;%u", s_keptShares, s_keptShares[0] ? ";" : "", (unsigned)lpPct(s_acct.sleptMs, total));
            mlog('I', "sys.low_power what=kept text=\"%s\"", kept);
            lpFormatKept(s_acct, total, 0, s_keptText, sizeof(s_keptText));
            s_prev = s_acct;
            s_prevTotalMs = total;
            s_prevEndMs = now;
            s_prevValid = true;
            s_prevSerial++;
        }
        lpAcctReset(s_acct, now);
    }

    if (LP_LIGHT_SLEEP_ENABLED)
    {
        // Stored hint (--lowpower, --info, web Info): a phone or WiFi that holds the sleep off shows at once, else the
        // last finished period with its age (refreshed once a minute). Written only when its inputs change.
        const bool phone = deviceConnected;
        const bool wifi = WiFi.getMode() != WIFI_OFF;
        const uint32_t age = s_prevValid ? (uint32_t)(now - s_prevEndMs) / 60000UL : 0;
        if (!s_hintInit || phone != s_hintPhone || wifi != s_hintWifi || age != s_hintAge || s_prevSerial != s_hintSerial)
        {
            s_hintInit = true;
            s_hintPhone = phone;
            s_hintWifi = wifi;
            s_hintAge = age;
            s_hintSerial = s_prevSerial;
            lpComposeHint(phone, wifi, s_prev, s_prevValid ? s_prevTotalMs : 0, age, s_keptText, sizeof(s_keptText));
            lowpowerSetKeptReason(s_keptText);
        }
    }

    // After a rejected sleep (esp_light_sleep_start() != ESP_OK) wait before the next try, no spin.
    if ((int32_t)(s_rejectHoldUntil - now) > 0)
    {
        lpAcctNote(s_acct, now, LP_B_SLEEP_REFUSED);
        return;
    }

    LpState s;
    lpFillState(s, now);
    if (!lpCanSleep(s))
    {
        lpAcctNote(s_acct, now, lpFirstBlocker(s));
        return;
    }
    s.packetMidAir = lowpowerPacketMidAir();
    if (!lpCanSleep(s))
    {
        lpAcctNote(s_acct, now, lpFirstBlocker(s));
        return;
    }

    LpJobs jobs;
    jobs.posTimerMs = (uint32_t)posinfo_timer;
    jobs.posIntervalS = lpEffectivePosIntervalS(true, (uint32_t)posinfo_interval);
    jobs.heyTimerMs = (uint32_t)heyinfo_timer;
    jobs.heyIntervalMs = (uint32_t)trickle_interval_ms;       // extra_hey_time only delays the HEY
    jobs.rxTimeoutStampMs = (uint32_t)iReceiveTimeOutTime;    // CSMA / RX restart
    jobs.csmaTimeoutMs = (uint32_t)csma_timeout;
    LpDue due[LP_DUE_COUNT];
    const size_t nDue = lpBuildDue(jobs, due);
    const uint32_t budget = lpSleepBudgetMs(now, due, nDue, LP_SLEEP_CAP_MS);
    if (budget == 0)
    {
        lpAcctNote(s_acct, now, LP_B_NEXT_JOB);
        return;
    }
    lpAcctNote(s_acct, now, LP_B_NONE);

    esp32SleepConsoleDrain();

    // DIO1 wake. gpio_wakeup_enable() rewrites the pin's interrupt type to HIGH_LEVEL
    // (gpio_ll_wakeup_enable: hw->pin[n].int_type = intr_type), replacing the RISING edge RadioLib
    // attached through attachInterrupt(). With the ISR still enabled a packet ending before the
    // sleep starts would fire the level ISR without end. So: ISR off, level wake on, sleep, then
    // the edge type back and the ISR on. The wake itself does not need the ISR enabled (IDF
    // examples/system/light_sleep: GPIO wake with no ISR installed).
    const gpio_num_t dio1 = (gpio_num_t)LORA_DIO1;
    gpio_intr_disable(dio1);
    gpio_wakeup_enable(dio1, GPIO_INTR_HIGH_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    esp_sleep_enable_timer_wakeup((uint64_t)budget * 1000ULL);
    uart_set_wakeup_threshold(UART_NUM_0, 3);
    esp_sleep_enable_uart_wakeup(UART_NUM_0);

    const uint32_t t0 = millis();
    const esp_err_t rc = esp_light_sleep_start();
    const uint32_t t1 = millis();

    // Disarm every wake source again: a later --deepsleep (esp32EnterDeepSleep) must find the same
    // state as in a build without the profile (no stray timer wake turning it into a reboot).
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    gpio_wakeup_disable(dio1);
    gpio_set_intr_type(dio1, GPIO_INTR_POSEDGE);   // RadioLib's RISING (Arduino RISING = 0x01 = POSEDGE)
    GPIO.status_w1tc = (1UL << LORA_DIO1);           // drop the status latched under the level type (GPIO 0-31)
    gpio_intr_enable(dio1);

    // A packet that ended during the sleep, or between the disable and the re-enable above, left
    // DIO1 high without a rising edge the ISR could see: raise the flag the ISR would have raised.
    // Same recovery as the RX-timeout path's "Flanken-Recovery" in esp32_main.cpp (loraTxStep).
    if (digitalRead(LORA_DIO1) == HIGH)
        setFlagReceive();

    // No task-WDT feed here: esp32loop() feeds it at the top of every pass (the loop task is subscribed, setup end)
    // and one sleep is at most LP_SLEEP_CAP_MS (the WDT timer is clock-gated in light sleep anyway).

    if (rc != ESP_OK)
    {
        s_rejects++;
        s_rejectHoldUntil = t1 + 1000u;
        lpAcctNote(s_acct, t1, LP_B_SLEEP_REFUSED);
        return;
    }

    s_haveSlept = true;
    s_lastWakeMs = t1;   // the awake window (lpCanSleep) starts here
    s_sleeps++;
    s_sleptMs += (uint32_t)(t1 - t0);
    lpAcctSlept(s_acct, (uint32_t)(t1 - t0));
    lpAcctNote(s_acct, t1, LP_B_NONE);
    switch (esp_sleep_get_wakeup_cause())
    {
        case ESP_SLEEP_WAKEUP_GPIO:  s_wakeDio1++; break;
        case ESP_SLEEP_WAKEUP_TIMER: s_wakeTimer++; break;
        case ESP_SLEEP_WAKEUP_UART:
            s_wakeUart++;
            s_consoleSeen = true;
            s_lastConsoleMs = t1;
            break;
        default: break;
    }
}

#endif // BOARD_HELTEC_V3
