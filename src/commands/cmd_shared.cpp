// Helpers that several command families use.
#include "cmd_common.h"
#include "cmd_net.h"

#if defined(ESP32)
// After lora_setchip_meshcom() an ESP32 chip is in standby. Without a restart the node stays deaf until something else restarts the receiver:
// 4 to 14 s after "--txpower", 30 s after "--listen 5" (RXCMD-01, bench 2026-12-19). Not through the RX timeout: when the command cuts off a
// reception, the chip still reports a preamble, the timeout is put off several times and the node missed every frame for 10 s.
void rxRestartNow(void)
{
    if(!serialLoraTxBusy())     // a send: its end (or the TX watchdog) goes back to receive
        loraRxRearmAfterScan();
}
#endif


// JSN-01: shared sender for the BLE "register" builders below (TM/W/IO/I/SE/
// S1/SW/S2/G/SN/AN/SA/CONFFIN). All thirteen call sites used to
// serializeJson(doc, print_buff, measureJson(doc)) -- bounding the write by
// the *document*, not by sizeof(print_buff), so a document longer than the
// 350-byte scratch buffer overflowed it (the same BND-03 pattern
// src/ble_json_frame.h exists to prevent). The result was then clamped to
// MAX_MSG_LEN_PHONE-2 raw bytes, which can cut a multi-byte value mid-string
// and hand the phone JSON it cannot parse
//.
//
// Fix: bleJsonFrameFailSoft() (src/ble_json_frame.h) bounds the ArduinoJson
// write by the frame buffer itself (never overflows), and -- if the
// *document* still does not fit the phone's real budget (BLE_JSON_PAYLOAD_MAX
// -- see configuration_global.h for why that is the effective limit, not
// MAX_MSG_LEN_PHONE-2) -- drops trailing optional fields and re-measures
// instead of truncating serialised bytes.
void sendBleJsonRegister(JsonDocument &doc)
{
    memset(msg_buffer, 0, sizeof(msg_buffer));
    msg_buffer[0] = 0x44;
    uint16_t len = bleJsonFrameFailSoft(doc, msg_buffer, sizeof(msg_buffer), BLE_JSON_PAYLOAD_MAX);
    if (len > 1)
    {
        // EXTUDP register query: the frame goes to the EXTUDP reply (through the
        // secret filter), not to the BLE ring -- a connected phone must not see
        // frames it did not ask for. Phone frames below are unchanged.
        if (extRegSinkActive())
            extRegSinkFrame(msg_buffer + 1, len - 1);
        else
            addBLEComToOutBuffer(msg_buffer, len);
    }
}

#if defined(HAS_APPLINK)
// AppLink password set? (non-empty after the trailing-space strip, same rule as "--applink on")
bool applinkPasswordSet(void)
{
    for(size_t i = 0; i < sizeof(meshcom_settings.node_passwd) && meshcom_settings.node_passwd[i] != 0x00; i++)
    {
        if(meshcom_settings.node_passwd[i] != ' ')
            return true;
    }
    return false;
}
#endif

// GWU: codes of the enabled gateway server rows as "OE/DL/IT/HC/HB".
void gwCodesList(char *out, size_t outlen, char sep)
{
    char codes[8][3];
    int n = gwCodes(codes, 8);
    out[0] = 0;
    for(int i = 0; i < n; i++)
    {
        if(i > 0 && strlen(out) + 1 < outlen)
        {
            size_t l = strlen(out);
            out[l] = sep;
            out[l + 1] = 0;
        }
        strncat(out, codes[i], outlen - strlen(out) - 1);
    }
}

// GWU: own address and effective mode for the status output. nRF52 STATIC-IP node: the address is
// the configured node_ownip and the stored 0 follows it (44er -> Hamnet), exactly as startFIXUDP
// does (gwEffectiveMode). Everything else: the node's current address, mode as stored.
uint8_t gwStatusMode(uint8_t ip[4])
{
    unsigned int a[4] = {0, 0, 0, 0};
    bool staticLegacy = false;
    const char *ipText = meshcom_settings.node_ip;
#if defined(NRF52_SERIES)
    if(ethIsStaticConfigured())
    {
        staticLegacy = true;
        ipText = meshcom_settings.node_ownip;
    }
#endif
    for(int i = 0; i < 4; i++)
        ip[i] = 0;
    if(sscanf(ipText, "%u.%u.%u.%u", &a[0], &a[1], &a[2], &a[3]) == 4)
    {
        for(int i = 0; i < 4; i++)
            ip[i] = (uint8_t)a[i];
    }
    return gwEffectiveMode((uint8_t)meshcom_settings.node_hamnet_only, ip, staticLegacy);
}

// GWU: network actually used for the stored mode and the own address.
const char *gwNetInUse(void)
{
    uint8_t ip[4];
    const uint8_t mode = gwStatusMode(ip);
    return (gwSelectNet(mode, ip) == GW_NET_HAMNET) ? "hamnet" : "inet";
}

// GWU: stored network mode as text (0 unset/legacy, 1 Hamnet, 3 Internet, else auto).
const char *gwModeText(void)
{
    switch(meshcom_settings.node_hamnet_only)
    {
        case 0:
        {
            // static 44er nRF52 node: the legacy rule really selects the Hamnet
            uint8_t ip[4];
            return (gwStatusMode(ip) == 1) ? "Hamnet (not set, legacy: static 44er)" : "Internet (not set, legacy)";
        }
        case 1: return "Hamnet";
        case 3: return "Internet";
        default: return "auto";
    }
}

// pinCanAssign()/pinRepairLoaded() (src/pin_policy.h) still take the 0 = "no default" sentinel; pinBoardDefault() now
// returns -1 for none (0 is a real GPIO). Keep their behaviour: hand them the old value, never -1.
int pinBoardDefaultLegacy(PinFunc f) { const int d = pinBoardDefault(f); return d < 0 ? 0 : d; }

// GPIO-01 Part B: function wins. A pin that gets assigned / enabled for 1-Wire, button, analog or anemometer is
// released from --gpio control first (pinMode INPUT, state dropped). Nothing on nRF52.
void gpioFnWins(PinFunc f)
{
#if defined(ESP32)
    // the stored pin and the one in use now (the button pin is read at boot, they differ until a restart)
    const int p = pinBoardEffective(f);
    if(p >= 0) gpioCtlReleasePin(p);   // -1 = none, 0 is GPIO 0
    const int u = pinBoardInUse(f);
    if(u >= 0 && u != p) gpioCtlReleasePin(u);
#else
    (void)f;
#endif
}

// DEBUG-GATE: on a normal nRF52 build the --debug/--bledebug/--wxdebug output lines are not in the image
// (debug_gate.h). The switch is still stored; say so once instead of staying silent.
void tg_post_dbg_gate()
{
#if DEBUG_GATE_COMPILED_OUT
    printfdeb("[CMD] debug lines are not in this build (INSTRUMENT build has them)\n");
#endif
}

// GPIO-01: every setter that assigns one of the four pins asks the policy. Prints one line and returns true
// when the pin is refused; the caller restores the old value. 0 = board default / off always passes, 99 is the
// documented "no button" sentinel of --button gpio.
bool pinSetterRefuses(PinFunc f, const char *fn, int pin)
{
    if(f == PIN_FN_BUTTON && pin == 99) return false;
    if(pinCanAssign(pinBoardContext(f), f, pin, pinBoardDefaultLegacy(f))) return false;
    printfdeb("%s gpio %i refused: %s\n", fn, pin, pinClassName(pinClassify(pinBoardContext(f), pin)));
    return true;
}

// CMD-REFUSE-01: true while commandAction() runs a command that came over the phone link (BLE or App Link).
// printfdeb() reaches serial and the net console only, so without this a phone never learns why a value was refused.
bool s_cmdFromPhone = false;

// Phone half of a refusal: the text as a "response" frame; trailing newline dropped in place (no second buffer
// on the deep commandAction stack).
void cmdRefusePhone(char *text)
{
    if(!s_cmdFromPhone)
        return;

    size_t n = strlen(text);
    while(n > 0 && (text[n - 1] == '\n' || text[n - 1] == '\r'))
        text[--n] = '\0';
    addBLECommandBack(text);
}

void cmdRefuse(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    printfdeb("%s", buf);
    cmdRefusePhone(buf);
}

// CMD-14: true (refusal sent) for "--<name> off" on a command that has no off: it would run, or switch on.
// Only that argument; "--reboot now" and "--msg on" pass.
bool cmdRefusedOff(const char *msg, const char *name)
{
    const char *arg = msg + 2 + strlen(name);
    if(*arg != ' ')
        return false;

    String sArg = arg;
    sArg.trim();
    if(strcasecmp(sArg.c_str(), "off") != 0)
        return false;

    cmdRefuse("%s off is not a command, nothing done\n", name);
    return true;
}

// CMD-13: only lower-case "none" clears a password or WLAN field. Another spelling is refused, so it neither
// deletes the value nor becomes it. Stored values are not touched.
bool cmdRefusedNoneSpelling(const char *arg, const char *label)
{
    String sArg = arg;
    sArg.trim();
    if(strcasecmp(sArg.c_str(), "none") != 0 || sArg == "none")
        return false;

    cmdRefuse("%s: write none in lower case to clear, not changed\n", label);
    return true;
}

// POSFRAME-BUILDER: the values the budget left out of the frame the node would send now, as keywords ("" = none).
// A fresh dry build refreshes the record first, so it never shows an older frame (a phone position does not write it).
void posValsLeftOutKw(char *out, size_t cap)
{
    char dropped[16];
    buildOwnPositionPayload(true, dropped, sizeof(dropped));
    out[0] = 0;
    if(posValsDroppedLast()[0] != 0)
        posValsToKw(posValsDroppedLast(), out, cap);
}

/**
 * D2-07: one wording for "that argument was not a number", used by every setter.
 *
 * It has to be separate from each rung's range message. Folding the parse
 * failure into the range test looked tidier and lies: a rejected "--txpower abc"
 * then answers "txpower 0 dBm not between -9 and max 22", and 0 IS between -9
 * and 22. The user is told the wrong thing about their input.
 */
void cmdArgNotNumber(const char *label, const char *arg)
{
    cmdRefuse("%s: <%s> is not a number\n", label, arg);
}

// The number behind "--<label> ". False: not a number, the refusal is out and nothing was stored.
static bool cmdNumberChecked(bool ok, const char *label, const char *arg)
{
    if(!ok)
        cmdArgNotNumber(label, arg);
    return ok;
}

static const char *cmdArgBehind(const CmdCtx &ctx, const char *label)
{
    return ctx.msg + 2 + strlen(label) + 1;
}

bool cmdNumber(const CmdCtx &ctx, const char *label, int *out)
{
    const char *arg = cmdArgBehind(ctx, label);
    return cmdNumberChecked(cmdArgInt(arg, out), label, arg);
}

bool cmdNumber(const CmdCtx &ctx, const char *label, float *out)
{
    const char *arg = cmdArgBehind(ctx, label);
    return cmdNumberChecked(cmdArgFloat(arg, out), label, arg);
}

bool cmdNumber(const CmdCtx &ctx, const char *label, double *out)
{
    const char *arg = cmdArgBehind(ctx, label);
    return cmdNumberChecked(cmdArgDbl(arg, out), label, arg);
}

// "0x10" and "010" count as hexadecimal and octal, as "%i" reads them.
bool cmdNumberAutoBase(const CmdCtx &ctx, const char *label, int *out)
{
    const char *arg = cmdArgBehind(ctx, label);
    return cmdNumberChecked(cmdArgIntBase(arg, 0, out), label, arg);
}

// arm the console auto-reboot (rebootAuto deadline, last arm wins) and tell the real delay once per command line.
void armAutoReboot(uint32_t delay_ms, bool announce)
{
    static uint32_t s_announcedAt = 0;   // deadline of the last announced arm
    uint32_t deadline = (uint32_t)rebootAuto;
    const bool print = autoRebootArm(&deadline, &s_announcedAt, (uint32_t)millis(), delay_ms, announce);
    rebootAuto = deadline;
    if(print)
        printfdeb("Auto. Reboot after %u sec.", (unsigned)((delay_ms + 999) / 1000));
}
