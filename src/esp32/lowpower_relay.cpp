// Light sleep part of --lowpower: ESP32 glue. Decision logic: lowpower_relay.h.
// Compiled into the boards of MC_LP_LIGHT_SLEEP only (lowpower_profile.h); acts while lowpowerActive().
//
// Board differences are values only: the list in lowpower_profile.h, the pins in lowpower_board.h.
//
// Hardware facts this relies on:
// - Console is UART0 behind a USB bridge (ARDUINO_USB_CDC_ON_BOOT unset or 0 in the env), so the
//   serial port survives every light sleep; there is no USB-CDC re-enumeration. Bytes arriving
//   while the chip sleeps are lost (UART clock gated); the UART wake below wakes the node on the
//   first edges and the console hold (LP_CONSOLE_HOLD_MS) then keeps it awake for typing.
// - millis() is esp_timer_get_time() / 1000; esp_timer is corrected from the RTC timer after a
//   light sleep (IDF sleep_modes.c), so millis() keeps counting across the sleep. FreeRTOS tick
//   count is NOT advanced by esp_light_sleep_start() (no tickless idle here): tick-based waits
//   (vTaskDelay, xTaskGetTickCount) see no time pass while asleep.
// - The radio keeps receiving in continuous RX while the host sleeps. Its interrupt pin (SX126x DIO1, SX127x DIO0)
//   carries RX_DONE
//   only (RADIOLIB_IRQ_RX_DEFAULT_MASK), so the first host-visible event of a packet is its end.
// - Radio outputs (chip select, reset, E22 RXEN/TXEN) keep their level: a light sleep leaves a pad as it is unless
//   its sleep selection is on (sdkconfig has neither CONFIG_PM_ENABLE nor CONFIG_ESP_SLEEP_GPIO_RESET_WORKAROUND,
//   which would isolate the pads); gpio_sleep_sel_dis() turns it off for these pins in any case.
// - BLE (NimBLE, ESP32-S3; classic ESP32 see lowpower_relay.h): the controller has no modem sleep in the prebuilt
//   sdkconfig, it advertises only while the chip is awake, host timers (FreeRTOS tick) stand still in a light sleep.
//   Hence the duty cycle: sleep <= LP_SLEEP_CAP_MS, then awake >= LP_AWAKE_WINDOW_MS (lpCanSleep), and no sleep
//   while a phone is connected. Default advertising interval 30-60 ms: no setting needed.

#include "mesh_log.h"
#include "lowpower_relay.h"   // pure header, MC_LP_LIGHT_SLEEP
#include "ble_policy.h"
#if MC_LP_LIGHT_SLEEP


#include <Arduino.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <soc/gpio_reg.h>
#if defined(CONFIG_IDF_TARGET_ESP32)
#include <esp_bt.h>
#endif
#include <atomic>

#include "configuration.h"
#include "lowpower_board.h"         // LP_RADIO_RX_IRQ_PIN, LP_RADIO_HELD_PINS
#include "loop_functions_extern.h"  // tx_is_active, is_receiving, iReceiveTimeOutTime, csma_timeout, timers, b* flags
#include "meshcom_settings.h"
#include "beep.h"                   // beepBusy()
#include "wind_counter.h"           // windActive()
#include "lora_rx_park.h"           // rxParkCount()
#include "txring_functions.h"       // txRingDepth()
#include "esp32_sleep.h"            // esp32SleepConsoleDrain()

// Radio state, all defined in esp32_main.cpp (radio block, lines 1245-1265).
extern std::atomic<bool> receiveFlag;               // radio IRQ fired, packet not read yet
extern std::atomic<bool> bEnableInterruptReceive;   // RX IRQ gate (false during CAD/scan/restart)
extern std::atomic<bool> transmittedFlag;           // TX-done IRQ not yet handled
extern std::atomic<bool> bEnableInterruptTransmit;  // TX started, TX-done IRQ pending
extern volatile bool deviceConnected;               // BLE client connected (BLC-01)
void setFlagReceive(void);                          // the radio ISR RadioLib calls (esp32_main.cpp)

bool lowpowerPacketMidAir(void);                    // a preamble/header is in the air (esp32_main.cpp, wraps loraPacketMidAir)

static bool     s_consoleSeen = false;
static uint32_t s_lastConsoleMs = 0;
static bool     s_bootHoldDone = false;   // one-shot, see lpBootHoldDone()
static bool     s_haveSlept = false;
static uint32_t s_lastWakeMs = 0;         // millis() at the end of the last light sleep
static bool     s_buttonSeen = false;
static uint32_t s_lastButtonMs = 0;

// Counters for PWR-01 measurements, printed every 15 min as one [LPR] line.
static uint32_t s_wakeButton = 0;
static uint32_t s_sleeps = 0, s_sleptMs = 0, s_wakeDio1 = 0, s_wakeTimer = 0, s_wakeUart = 0, s_rejects = 0;
static bool     s_rejectHold = false;      // see lpRejectHold()
static uint32_t s_rejectedAt = 0;
// Power hint (what held the sleep off), static buffers only.
static LpAcct s_acct;
static bool   s_acctInit = false;
static char   s_keptText[240];     // composed hint (live blocker or last finished period)
static char   s_keptShares[160];   // machine line
static LpAcct s_prev;              // last finished period, kept to refresh the "N min ago" text
static uint32_t s_prevTotalMs = 0, s_prevEndMs = 0;
static bool   s_prevValid = false;
static bool   s_hintInit = false, s_hintPhone = false, s_hintBt = false, s_hintWifi = false;
static uint32_t s_hintAge = 0, s_hintSerial = 0, s_prevSerial = 0;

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
    s.rxPinHigh = digitalRead(LP_RADIO_RX_IRQ_PIN) == HIGH;
    s.txRingBusy = txRingDepth() > 0
        ;
    s.csmaGatePending = iReceiveTimeOutTime == 0 && !bEnableInterruptTransmit;
    s.serialInput = Serial.available() > 0;
    s.phoneConnected = deviceConnected;
#if defined(CONFIG_IDF_TARGET_ESP32)
    // the controller itself: a failed NimBLE deinit leaves it running while bleRadioRunning() says stopped
    s.btControllerOn = esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED;
#else
    s.btControllerOn = false;
#endif
    s.wifiOn = WiFi.getMode() != WIFI_OFF;
#if defined(HAS_ETHERNET)
    s.ethernetOn = meshcom_settings.node_netmode == 1;
#else
    s.ethernetOn = false;
#endif
    s.gpsOn = bGPSON && gpsDetected;
#ifdef ENABLE_WIND
    s.windOn = bWINDON && windActive();
#else
    s.windOn = false;
#endif
    s.softSerialOn = bSOFTSERON;
    s.beeping = beepBusy();
    s.bleOff = !bleRadioRunning();
    s.buttonSeen = s_buttonSeen;
    s.lastButtonMs = s_lastButtonMs;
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
    if (!lowpowerActive())
    {
        // switched off: the next "on" starts a fresh accounting period and hint
        s_acctInit = false;
        s_prevValid = false;
        s_hintInit = false;
        return;
    }

    const uint32_t now = millis();

    const bool btnWake = lpButtonWakeArm(bButtonCheck, GPIO_IS_VALID_GPIO(iButtonPin), iButtonPin, LP_RADIO_RX_IRQ_PIN);
    const bool btnDown = btnWake && digitalRead(iButtonPin) == LOW;
    if (btnDown)
    {
        s_buttonSeen = true;
        s_lastButtonMs = now;
    }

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
        mlog('I', "sys.low_power what=stat sleeps=%lu slept_ms=%lu dio1=%lu button=%lu timer=%lu uart=%lu reject=%lu",
             (unsigned long)s_sleeps, (unsigned long)s_sleptMs, (unsigned long)s_wakeDio1, (unsigned long)s_wakeButton,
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
        // Stored hint (--lowpower, --info, web Info): a phone, Bluetooth or WiFi that holds the sleep off shows at once, else the
        // last finished period with its age (refreshed once a minute). Written only when its inputs change.
        const bool phone = deviceConnected;
        // switched off already = it ends by itself after the boot window: nothing to tell
        const bool bt = MC_LP_TWO_PLLS && bleRadioRunning() && meshcom_settings.node_bleon;
        const bool wifi = WiFi.getMode() != WIFI_OFF;
        const uint32_t age = s_prevValid ? (uint32_t)(now - s_prevEndMs) / 60000UL : 0;
        if (!s_hintInit || phone != s_hintPhone || bt != s_hintBt || wifi != s_hintWifi || age != s_hintAge || s_prevSerial != s_hintSerial)
        {
            s_hintInit = true;
            s_hintPhone = phone;
            s_hintBt = bt;
            s_hintWifi = wifi;
            s_hintAge = age;
            s_hintSerial = s_prevSerial;
            lpComposeHint(phone, bt, wifi, s_prev, s_prevValid ? s_prevTotalMs : 0, age, s_keptText, sizeof(s_keptText));
            lowpowerSetKeptReason(s_keptText);
        }
    }
    else
        lowpowerSetKeptReason("Light sleep is off in this build: the CPU stays awake between packets.");

    // After a rejected sleep (esp_light_sleep_start() != ESP_OK) wait before the next try, no spin.
    if (lpRejectHold(s_rejectHold, s_rejectedAt, now))
    {
        lpAcctNote(s_acct, now, LP_B_SLEEP_REFUSED);
        return;
    }

    LpState s;
    lpFillState(s, now);
    s.buttonDown = btnDown;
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
    jobs.posIntervalS = (uint32_t)posinfo_interval;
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

    for (int pin : { LP_RADIO_HELD_PINS })
        gpio_sleep_sel_dis((gpio_num_t)pin);

    // Radio wake. gpio_wakeup_enable() rewrites the pin's interrupt type to HIGH_LEVEL
    // (gpio_ll_wakeup_enable: hw->pin[n].int_type = intr_type), replacing the RISING edge RadioLib
    // attached through attachInterrupt(). With the ISR still enabled a packet ending before the
    // sleep starts would fire the level ISR without end. So: ISR off, level wake on, sleep, then
    // the edge type back and the ISR on. The wake itself does not need the ISR enabled (IDF
    // examples/system/light_sleep: GPIO wake with no ISR installed).
    const gpio_num_t rxPin = (gpio_num_t)LP_RADIO_RX_IRQ_PIN;
    gpio_intr_disable(rxPin);
    gpio_wakeup_enable(rxPin, GPIO_INTR_HIGH_LEVEL);
    // Button, active low. It is polled by OneButton, so its pin has no interrupt handler: only the wake level is set.
    // No pull calls: the T-Beam button (38) is input-only with its own resistor.
    const gpio_num_t btnPin = (gpio_num_t)iButtonPin;
    if (btnWake)
    {
        gpio_intr_disable(btnPin);
        gpio_wakeup_enable(btnPin, GPIO_INTR_LOW_LEVEL);
    }
    esp_sleep_enable_gpio_wakeup();
    esp_sleep_enable_timer_wakeup((uint64_t)budget * 1000ULL);
    uart_set_wakeup_threshold(UART_NUM_0, 3);
    esp_sleep_enable_uart_wakeup(UART_NUM_0);

    const uint32_t t0 = millis();
    const esp_err_t rc = esp_light_sleep_start();
    const uint32_t t1 = millis();
    // read the lines before the radio edge is restored: they tell which pin ended the sleep
    const bool buttonWoke = lpButtonWoke(btnWake, rc == ESP_OK && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO,
                                         btnWake && digitalRead(iButtonPin) == LOW, digitalRead(LP_RADIO_RX_IRQ_PIN) == HIGH);

    // Disarm every wake source again: a later --deepsleep (esp32EnterDeepSleep) must find the same
    // state as in a build without the profile (no stray timer wake turning it into a reboot).
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    gpio_wakeup_disable(rxPin);
    gpio_set_intr_type(rxPin, GPIO_INTR_POSEDGE);   // RadioLib's RISING (Arduino RISING = 0x01 = POSEDGE)
    const LpIntrClear clr = lpIntrClear(LP_RADIO_RX_IRQ_PIN);   // drop the status latched under the level type
    REG_WRITE(clr.high ? GPIO_STATUS1_W1TC_REG : GPIO_STATUS_W1TC_REG, clr.mask);
    if (btnWake)
    {
        gpio_wakeup_disable(btnPin);
        gpio_set_intr_type(btnPin, GPIO_INTR_DISABLE);
        gpio_intr_disable(btnPin);                   // also drops its latched status
    }
    if (buttonWoke)
    {
        s_buttonSeen = true;
        s_lastButtonMs = t1;   // stay awake until the click is decoded
        s_wakeButton++;
    }
    gpio_intr_enable(rxPin);

    // A packet that ended during the sleep, or between the disable and the re-enable above, left
    // the pin high without a rising edge the ISR could see: raise the flag the ISR would have raised.
    // Same recovery as the RX-timeout path's "Flanken-Recovery" in esp32_main.cpp (loraTxStep).
    if (digitalRead(LP_RADIO_RX_IRQ_PIN) == HIGH)
        setFlagReceive();

    // No task-WDT feed here: esp32loop() feeds it at the top of every pass (the loop task is subscribed, setup end)
    // and one sleep is at most LP_SLEEP_CAP_MS (the WDT timer is clock-gated in light sleep anyway).

    if (rc != ESP_OK)
    {
        s_rejects++;
        s_rejectHold = true;
        s_rejectedAt = t1;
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
        case ESP_SLEEP_WAKEUP_GPIO:  if (!buttonWoke) s_wakeDio1++; break;
        case ESP_SLEEP_WAKEUP_TIMER: s_wakeTimer++; break;
        case ESP_SLEEP_WAKEUP_UART:
            s_wakeUart++;
            s_consoleSeen = true;
            s_lastConsoleMs = t1;
            break;
        default: break;
    }
}

#endif // MC_LP_LIGHT_SLEEP
