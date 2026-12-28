// EORA-TX-01: oscillator detection of the SX1268 module on the Ebyte EoRa-S3-400TB (interface src/radio_osc.h).
#include <configuration.h>

#if defined(BOARD_EORA_S3_400TB)

#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>
#include <string.h>

#include "radio_osc.h"
#include "radio_osc_select.h"
#include "radio_object.h"
#include "esp32/esp32_main.h"
#include "lora_setchip.h"
#include "loop_functions_extern.h"   // bLORADEBUG, global_batt
#include "mesh_log.h"
#include "watchdog_feed.h"

extern int sendlng;   // lora_functions.cpp: length of the frame last sent

static const uint32_t ROSC_PAUSE_MS = 50;             // after a reset: a TCXO that was powered discharges
static const uint32_t ROSC_CAL_TIMEOUT_US = 100000;   // BUSY wait of a probe calibration
static const uint32_t ROSC_REPEAT_MS = 60000;         // second print of the report
static const uint8_t ROSC_DETECT_PROBES = ROSC_XTAL_TRIES + 2;

struct OscProbe
{
    uint8_t n;
    uint16_t mv;
    int16_t rc;
    uint16_t err;
    uint32_t cal_us;
    bool ok;
};

// The report of the last detection (plus the last forced probe) and the mode in use. RAM only.
struct OscReport
{
    int16_t init_rc;
    char ver[17];
    uint8_t count;
    OscProbe probe[ROSC_DETECT_PROBES];
    bool has_forced;
    OscProbe forced;
    bool today_call;     // the radio was started with radio.begin(433.175), not in a probed mode
    bool by_auto;
    RadioOscWhy why;
    uint16_t mv;
    int16_t rc;
};

static OscReport s_osc;
static bool s_detected = false;
static bool s_repeated = false;
static uint32_t s_start_ms = 0;

static const char *oscModeWord(uint16_t mv)
{
    return mv == ROSC_MV_XTAL ? "xtal" : "tcxo";
}

static void oscPrintInit(void)
{
    mlog('I', "radio.osc what=init rc=%d", s_osc.init_rc);
    if (s_osc.ver[0] != 0)
        mlog('I', "radio.osc what=chip ver=\"%s\"", s_osc.ver);
}

static void oscPrintProbe(const OscProbe &p)
{
    mlog('I', "radio.osc what=probe n=%d mode=%s mv=%d rc=%d err=%u cal_us=%lu res=%s",
         p.n, oscModeWord(p.mv), p.mv, p.rc, (unsigned)p.err, (unsigned long)p.cal_us, p.ok ? "ok" : "fail");
}

static void oscPrintSelect(void)
{
    const char *by = s_osc.by_auto ? "auto" : "manual";
    if (radioOscWhyIsError(s_osc.why))
        mlog('E', "radio.osc_fail what=select mode=%s mv=%d by=%s why=%s rc=%d",
             oscModeWord(s_osc.mv), s_osc.mv, by, radioOscWhyWord(s_osc.why), s_osc.rc);
    else
        mlog('I', "radio.osc what=select mode=%s mv=%d by=%s why=%s rc=%d",
             oscModeWord(s_osc.mv), s_osc.mv, by, radioOscWhyWord(s_osc.why), s_osc.rc);
}

static void oscLogStepFail(const char *step, int rc)
{
    mlog('E', "radio.osc_fail what=step step=%s rc=%d", step, rc);
}

static void oscReadVersion(void)
{
    uint8_t raw[16] = {0};
    const int16_t rc = radio.readRegister(RADIOLIB_SX126X_REG_VERSION_STRING, raw, sizeof(raw));
    if (rc != RADIOLIB_ERR_NONE)
    {
        oscLogStepFail("version", rc);
        return;
    }
    for (size_t i = 0; i < sizeof(raw) && raw[i] != 0; i++)
        s_osc.ver[i] = (raw[i] >= 0x20 && raw[i] < 0x7F && raw[i] != '"') ? (char)raw[i] : '.';
}

// RadioLib ends the SPI bus when it finds no chip, and its next begin() would open it on the default pins of the
// ESP32-S3 instead of the board's. No effect while the bus is up.
static void oscSpiUp(void)
{
    SPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN);
}

// CALIBRATE all blocks, like SX126x::config() but with a bounded wait on BUSY.
static int16_t oscCalibrate(uint32_t *cal_us)
{
    Module *mod = radio.getMod();
    const uint8_t all = RADIOLIB_SX126X_CALIBRATE_ALL;
    const int16_t rc = mod->SPIwriteStream((uint16_t)RADIOLIB_SX126X_CMD_CALIBRATE, &all, 1, false, false);
    if (rc != RADIOLIB_ERR_NONE)
        return rc;

    const uint32_t t0 = micros();
    delayMicroseconds(10);   // BUSY rises within 1 us of the command
    while (mod->hal->digitalRead(mod->getGpio()))
    {
        if ((uint32_t)(micros() - t0) >= ROSC_CAL_TIMEOUT_US)
        {
            *cal_us = micros() - t0;
            return RADIOLIB_ERR_SPI_CMD_TIMEOUT;
        }
        yield();
    }
    *cal_us = micros() - t0;
    return mod->SPIcheckStream();
}

// One probe of one mode. Always reads the device errors, also after a failed step.
static OscProbe oscProbe(uint16_t mv, uint8_t n)
{
    meshcom_wdt_feed();   // bounded: reset about 1 s, calibration 100 ms

    oscSpiUp();
    OscProbe p = {};
    p.n = n;
    p.mv = mv;
    p.rc = radio.reset();
    delay(ROSC_PAUSE_MS);
    if (p.rc == RADIOLIB_ERR_NONE && mv != ROSC_MV_XTAL)
        p.rc = radio.setTCXO(mv / 1000.0F);
    if (p.rc == RADIOLIB_ERR_NONE)
        p.rc = radio.clearDeviceErrors();
    if (p.rc == RADIOLIB_ERR_NONE)
        p.rc = oscCalibrate(&p.cal_us);
    const int16_t stby = radio.standby();   // the errors read as 0 outside standby
    if (p.rc == RADIOLIB_ERR_NONE)
        p.rc = stby;
    p.err = radio.getDeviceErrors();
    p.ok = radioOscProbeOk(p.rc, p.err);
    return p;
}

static bool oscDetectProbe(uint16_t mv, RadioOscOutcome &out)
{
    OscProbe &p = s_osc.probe[s_osc.count];
    p = oscProbe(mv, s_osc.count + 1);
    s_osc.count++;
    oscPrintProbe(p);
    out.run = true;
    out.ok = p.ok;
    return p.ok;
}

// begin() in one mode. Only for a mode that passed a probe or is today's call: its BUSY wait has no limit.
static int16_t oscBegin(uint16_t mv)
{
    oscSpiUp();
    return radio.begin(433.175F, 125.0F, 9, 7, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 10, 8, mv / 1000.0F, false);
}

// Today's call, and the mode the chip is in after it.
static int16_t oscBeginToday(void)
{
    s_osc.today_call = true;
    oscSpiUp();
    s_osc.rc = radio.begin(433.175);

    bool probed16 = false;
    uint16_t err16 = 0;
    for (uint8_t i = 0; i < s_osc.count; i++)
        if (s_osc.probe[i].mv == ROSC_MV_TCXO)
        {
            probed16 = true;
            err16 = s_osc.probe[i].err;
        }
    s_osc.mv = (s_osc.rc == RADIOLIB_ERR_NONE) ? radioOscTodayMv(probed16, err16) : ROSC_MV_TCXO;
    return s_osc.rc;
}

// begin() of the mode in use; if it fails, today's call. No probing.
static int16_t oscBeginCurrent(void)
{
    if (s_osc.today_call)
        return oscBeginToday();

    s_osc.rc = oscBegin(s_osc.mv);
    if (s_osc.rc == RADIOLIB_ERR_NONE)
        return s_osc.rc;

    oscLogStepFail("begin", s_osc.rc);
    s_osc.why = ROSC_WHY_BEGIN_FAIL;
    oscBeginToday();
    oscPrintSelect();
    return s_osc.rc;
}

static int16_t oscDetect(void)
{
    s_osc = {};
    s_osc.by_auto = true;
    s_osc.mv = ROSC_MV_TCXO;

    // today's call first: it fills the SPI settings the probes need
    oscSpiUp();
    s_osc.init_rc = radio.begin(433.175);
    if (s_osc.init_rc == RADIOLIB_ERR_CHIP_NOT_FOUND)
    {
        // wiring or chip fault, not an oscillator question
        s_osc.today_call = true;
        s_osc.why = ROSC_WHY_NO_CHIP;
        s_osc.rc = s_osc.init_rc;
        oscPrintInit();
        oscPrintSelect();
        return s_osc.rc;
    }
    oscReadVersion();
    oscPrintInit();

    RadioOscProbes in = {};
    for (uint8_t i = 0; radioOscNeedXtalProbe(in); i++)
        oscDetectProbe(ROSC_MV_XTAL, in.xtal[i]);
    oscDetectProbe(ROSC_MV_TCXO, in.tcxo16);   // also after a crystal pass: for the log
    if (radioOscNeedTcxo22(in))
        oscDetectProbe(ROSC_MV_TCXO22, in.tcxo22);

    const RadioOscChoice choice = radioOscSelect(in);
    s_osc.why = choice.why;
    s_osc.mv = choice.mv;
    s_osc.today_call = choice.today_call;

    const int16_t rc = radio.reset();
    if (rc != RADIOLIB_ERR_NONE)
        oscLogStepFail("reset", rc);
    oscBeginCurrent();
    if (s_osc.why == choice.why)   // a begin_fail has printed its own select line
        oscPrintSelect();
    return s_osc.rc;
}

int radioOscBegin(void)
{
    if (s_detected)
        return oscBeginCurrent();

    s_start_ms = millis();
    s_detected = true;
    return oscDetect();
}

RadioOscRes radioOscSet(RadioOscReq req)
{
    uint16_t want = s_osc.mv;
    if (req == ROSC_REQ_XTAL)
        want = ROSC_MV_XTAL;
    else if (req == ROSC_REQ_TCXO)
        want = ROSC_MV_TCXO;
    else if (req == ROSC_REQ_TCXO22)
        want = ROSC_MV_TCXO22;

    if (!loraRxDisarmForScan())
    {
        mlog('I', "radio.osc what=set res=busy mode=%s mv=%d", oscModeWord(want), want);
        return ROSC_SET_BUSY;
    }

    // from here on every path restores the radio
    RadioOscRes res = ROSC_SET_OK;
    if (req == ROSC_REQ_AUTO)
    {
        oscDetect();
        want = s_osc.mv;
        if (s_osc.today_call || s_osc.rc != RADIOLIB_ERR_NONE)
            res = ROSC_SET_FAILED;
    }
    else
    {
        const uint8_t n = s_osc.has_forced ? s_osc.forced.n + 1 : s_osc.count + 1;
        s_osc.forced = oscProbe(want, n);
        s_osc.has_forced = true;
        oscPrintProbe(s_osc.forced);

        int16_t rc = RADIOLIB_ERR_UNKNOWN;
        if (s_osc.forced.ok)
        {
            rc = oscBegin(want);
            if (rc != RADIOLIB_ERR_NONE)
                oscLogStepFail("begin", rc);
        }

        if (rc == RADIOLIB_ERR_NONE)
        {
            s_osc.today_call = false;
            s_osc.by_auto = false;
            s_osc.why = ROSC_WHY_COMMAND;
            s_osc.mv = want;
            s_osc.rc = rc;
            oscPrintSelect();
        }
        else
        {
            res = ROSC_SET_FAILED;
            if (oscBeginCurrent() != RADIOLIB_ERR_NONE)
                oscLogStepFail("restore", s_osc.rc);
        }
    }

    // setchip and the re-arm also log their own details
    bool up = s_osc.rc == RADIOLIB_ERR_NONE;
    const int extras = loraApplyChipExtras();
    if (extras != RADIOLIB_ERR_NONE)
    {
        oscLogStepFail("extras", extras);
        up = false;
    }
    if (!lora_setchip_meshcom())
    {
        oscLogStepFail("setchip", RADIOLIB_ERR_UNKNOWN);
        up = false;
    }
    if (!loraRxRearmAfterScan())   // logs its own failure
        up = false;
    if (!up)
        res = ROSC_SET_DOWN;

    if (res != ROSC_SET_OK)
        mlog('E', "radio.osc_fail what=set mode=%s mv=%d", oscModeWord(want), want);
    return res;
}

void radioOscReport(void)
{
    if (!s_detected)
        return;
    oscPrintInit();
    for (uint8_t i = 0; i < s_osc.count; i++)
        oscPrintProbe(s_osc.probe[i]);
    if (s_osc.has_forced)
        oscPrintProbe(s_osc.forced);
    oscPrintSelect();
}

void radioOscText(char *buf, size_t size)
{
    snprintf(buf, size, "%s %u mV (%s, %s)", oscModeWord(s_osc.mv), (unsigned)s_osc.mv,
             s_osc.by_auto ? "auto" : "manual", radioOscWhyWord(s_osc.why));
    const size_t used = strlen(buf);
    if (s_osc.rc != RADIOLIB_ERR_NONE)
        snprintf(buf + used, size - used, " rc=%d", s_osc.rc);
}

void radioOscService(uint32_t now_ms)
{
    if (!s_detected || s_repeated || (uint32_t)(now_ms - s_start_ms) < ROSC_REPEAT_MS)
        return;
    s_repeated = true;
    radioOscReport();
}

void radioOscTxDone(void)
{
    if (!bLORADEBUG)
        return;

    const uint16_t err = radio.getDeviceErrors();
    const int16_t rc = radio.clearDeviceErrors();
    if (rc != RADIOLIB_ERR_NONE)
        oscLogStepFail("clear_errors", rc);
    mlog('D', "radio.osc_tx mode=%s mv=%d len=%d dbm=%d err=%u temp=%.1f vbat=%.2f",
         oscModeWord(s_osc.mv), s_osc.mv, sendlng, (int)getPower(), (unsigned)err,
         temperatureRead(), global_batt / 1000.0F);
}

#endif // BOARD_EORA_S3_400TB
