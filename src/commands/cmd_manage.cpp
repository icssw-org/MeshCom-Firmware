// Console commands: store node, remote management, firmware update. Table and calling rules: cmd_table.h.
#include "cmd_common.h"

#if defined(ESP32)
// AU-08 (#1187): the one place that reboots into Safeboot. `--ota-update` (operator), the AU
// handover in esp32_main.cpp (auTick) and `--update apply` all end here, so there is exactly
// one copy of the sequence. Safeboot applies a staged update if it finds an FWS2 record,
// otherwise it starts the OTA web page. Declared in esp32/fw_update_net.h. Returns false, without
// restarting, if there is no Safeboot partition or it cannot be made the boot partition.
static const char *s_auSafebootWhy = "";   // OTA-BTN-01: reason of the last refusal

const char *auSafebootRefuseWhy(void) { return s_auSafebootWhy; }

void auSafebootRefuseReset(void) { s_auSafebootWhy = ""; }

bool auRebootToSafeboot(void)
{
    s_auSafebootWhy = "";
    // AU-16: refuse before any display, otadata or NVS write; callers check fwNetBootloaderQio() to
    // tell this from "no safeboot partition". No override.
    if(!fwNetBootloaderQio())
    {
        s_auSafebootWhy = "dio";
        Serial.printf("[ERR];safeboot;bootloader_dio;renew with the web flasher\n");
        return false;
    }
    const esp_partition_t* partition = esp_partition_find_first(esp_partition_type_t::ESP_PARTITION_TYPE_APP, esp_partition_subtype_t::ESP_PARTITION_SUBTYPE_APP_FACTORY, "safeboot");
    if (!partition)
    {
        s_auSafebootWhy = "nopart";
        Serial.printf("[ERR];safeboot;nopart\n");
        return false;
    }

    // AU-08 R1: a boot partition that did not take must not be followed by a restart: the node
    // would reboot into the app again and, with a staged record, hand over again at every boot.
    if (esp_ota_set_boot_partition(partition) != ESP_OK)
    {
        s_auSafebootWhy = "bootset";
        Serial.printf("[ERR];safeboot;bootset\n");
        return false;
    }

    // OTA-EPD-01: the display comes after the boot switch and nothing blocks. On e-paper boards startDisplay() runs a
    // full plus a fast panel refresh (several seconds, busy wait with yield() only); the old order (display, a
    // blocking 2 s wait, then the switch) let the 5 s loop watchdog abort the node before the switch, so it came back in
    // the app. Now even a watchdog reset lands in Safeboot. The e-paper keeps the text without power.
    esp_task_wdt_reset();
    if((bWEBSERVER || bGATEWAY) && meshcom_settings.node_hasIPaddress)
        startDisplay((char*)"OTA using WiFi", meshcom_settings.node_ip, meshcom_settings.node_gw);
    else
        startDisplay((char*)"OTA starting as AP", (char*)"192.168.4.1", (char*)"255.255.255.0");
    esp_task_wdt_reset();

    applinkCloseEx(1001, "ota", 0, NULL, NULL);   // AppLink: bye, the reboot into safeboot is certain now (waits for the bye to leave)
    loopCrumbClear();   // INS-05: deliberate reboot into safeboot
    flushDeferredCounters();
    esp_restart();
    return true;   // not reached
}

// OTA-LOWHEAP-01 / AU-30: restart into the app for the verify boot (NVS "vfy" armed by the caller). Declared in
// esp32/fw_update_net.h. The log line leaves before the restart.
[[noreturn]] void auRestartForVerify(void)
{
    Serial.flush();
    loopCrumbClear();   // INS-05: deliberate restart
    flushDeferredCounters();
    esp_restart();
}
#endif

#if defined(ENABLE_MSGSTORE)
// --storecall entry validator: A-Z0-9, optional "-SSID" (1..99), <= 9 chars
// before the SSID part (MSGSTORE_CALL_MAX - 1, msgstore_api.h). Mutates the
// token in place to its uppercase form on success.
static bool storeCallEntryValid(char *call)
{
    for(char *p = call; *p; p++)
        *p = (char)toupper((unsigned char)*p);

    size_t len = strlen(call);
    if(len == 0 || len > MSGSTORE_CALL_MAX - 1)
        return false;

    char *dash = strchr(call, '-');
    char *base_end = dash ? dash : call + len;

    if(base_end == call)
        return false;

    for(char *p = call; p < base_end; p++)
    {
        if(!isalnum((unsigned char)*p))
            return false;
    }

    if(dash != NULL)
    {
        char *ssid = dash + 1;
        size_t ssid_len = strlen(ssid);
        if(ssid_len == 0 || ssid_len > 2)
            return false;

        for(char *p = ssid; *p; p++)
        {
            if(!isdigit((unsigned char)*p))
                return false;
        }

        int ssidVal = atoi(ssid);
        if(ssidVal < 1 || ssidVal > 99)
            return false;
    }

    return true;
}

// Prints the current mode/slots/time/notice line, bench-parseable (raw
// Serial.printf, like --maxhop's [MAXHOP] line -- printfdeb() strips ';'
// outside CSV mode).
static void storePrintState(void)
{
    Serial.printf("[STORE];mode;%s;slots;%u;time;%u;notice;%s\n",
        msgstoreModeName(msgstoreMode()), (unsigned)msgstoreSlots(), (unsigned)msgstoreHoldHours(),
        msgstoreNotice() ? "on" : "off");
}

// Applies a new store mode, persists it, and -- when arming the store for
// the first time (off -> anything else) -- prints the RAM/24-7 warning and
// the current free heap first, verbatim per the stage 3 brief.
static void storeApplyMode(enum MsgStoreMode newMode)
{
    enum MsgStoreMode prevMode = msgstoreMode();

    msgstoreConfigure(newMode, msgstoreSlots(), msgstoreHoldHours());
    msgstoreSettingsSave();

    if(prevMode == MSGSTORE_OFF && newMode != MSGSTORE_OFF)
    {
        Serial.printf("[STORE];warning;this node must run 24/7 on continuous power; "
                       "stored messages live in RAM only and a reboot discards all of "
                       "them without notice\n");

#if defined(ESP32)
        Serial.printf("[STORE];heap;%u\n", (unsigned)ESP.getFreeHeap());
#else
        extern int dbgHeapTotal(void);   // src/instrument.cpp:19 precedent
        extern int dbgHeapUsed(void);
        Serial.printf("[STORE];heap;%u\n", (unsigned)(dbgHeapTotal() - dbgHeapUsed()));
#endif
    }

    storePrintState();
}
#endif

#if defined(ESP32)
// Install schedule (src/fw_schedule.h): the three settings and the plan. Shown only; nothing installs by itself.
static __attribute__((noinline)) void auSchedPrint(void)
{
    static const char *const dayName[] = {"off", "mon", "tue", "wed", "thu", "fri", "sat", "sun"};
    const int day = (meshcom_settings.node_auday >= 0 && meshcom_settings.node_auday <= 7) ? meshcom_settings.node_auday : 0;
    const int tm = (meshcom_settings.node_autime >= 0 && meshcom_settings.node_autime <= 1439) ? meshcom_settings.node_autime : FWSCHED_TIME_DEFAULT;
    const int dl = (meshcom_settings.node_audelay >= 0 && meshcom_settings.node_audelay <= FWSCHED_DELAY_MAX) ? meshcom_settings.node_audelay : FWSCHED_DELAY_DEFAULT;
    // one Serial.print of a stack buffer: Print::printf mallocs above 64 B, which starves NimBLE on the classic ESP32
    char ln[220];
    snprintf(ln, sizeof(ln), "[AU];sched;delay;%d;day;%s;time;%02d:%02d\n", dl, dayName[day], tm / 60, tm % 60);
    Serial.print(ln);
    FwSchedView v;
    if(fwNetSchedGet(v))
    {
        static const char *const stn[] = {"none", "clock", "waiting", "due"};
        snprintf(ln, sizeof(ln), "[AU];sched;state;%s;install;%s;left;%dd%dh;tag;%s\n", stn[v.out.state], v.when, (int)v.out.daysLeft, (int)v.out.hoursLeft, v.tag);
        Serial.print(ln);
        snprintf(ln, sizeof(ln), "[AU];sched;notice;%s\n", v.text);
        Serial.print(ln);
    }
    else
        Serial.printf("[AU];sched;state;none\n");
}

// verb alone or verb + blanks + value; *val points at the value ("" when absent)
static bool auSchedVerb(const char *arg, const char *verb, const char **val)
{
    const size_t n = strlen(verb);
    if(strncasecmp(arg, verb, n) != 0 || (arg[n] != '\0' && arg[n] != ' '))
        return false;
    const char *p = arg + n;
    while(*p == ' ')
        p++;
    *val = p;
    return true;
}

// "--autoupdate delay|day|time <v>" and "--autoupdate status": the install schedule (src/fw_schedule.h). Persisted;
// nothing installs by itself (D14). True when the argument was one of these (answered, valid or not).
// noinline: its locals stay out of the (already large) commandAction frame.
static __attribute__((noinline)) bool auSchedCommand(const char *arg)
{
    const char *av = nullptr;
    int sv = 0;
    if(auSchedVerb(arg, "delay", &av))
    {
        if(*av == '\0')
        {
            Serial.printf("[ERR];autoupdate;delay needs a value 0-7 (days after the release)\n");
            return true;
        }
        if(!fwSchedParseDelay(av, &sv))
        {
            Serial.printf("[ERR];autoupdate;delay must be 0-7 (days after the release)\n");
            return true;
        }
        meshcom_settings.node_audelay = sv;
    }
    else if(auSchedVerb(arg, "day", &av))
    {
        if(*av == '\0')
        {
            Serial.printf("[ERR];autoupdate;day needs a value: off, mon, tue, wed, thu, fri, sat or sun\n");
            return true;
        }
        if(!fwSchedParseDay(av, &sv))
        {
            Serial.printf("[ERR];autoupdate;day must be off, mon, tue, wed, thu, fri, sat or sun\n");
            return true;
        }
        meshcom_settings.node_auday = sv;
    }
    else if(auSchedVerb(arg, "time", &av))
    {
        if(*av == '\0')
        {
            Serial.printf("[ERR];autoupdate;time needs a value HH:MM (00:00-23:59)\n");
            return true;
        }
        if(!fwSchedParseTime(av, &sv))
        {
            Serial.printf("[ERR];autoupdate;time must be HH:MM (00:00-23:59)\n");
            return true;
        }
        meshcom_settings.node_autime = sv;
    }
    else if(strcasecmp(arg, "status") == 0)
    {
        Serial.printf("[AU];mode;%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify");
        auSchedPrint();
        return true;
    }
    else
        return false;
    save_settings();
    auSchedPrint();
    return true;
}
#endif

#if defined(ESP32)
static CmdEnd cmdOtaUpdate(CmdCtx &ctx)
{
    if(cmdRefusedOff(ctx.msg, "ota-update"))
        return CMD_DONE;

    // OTA-SAFEBOOT-01 (#1300), operator D1 (b): an old Safeboot is reported, the update proceeds
    if(fwManualOtaDecide(fwNetSafebootVersion(), AU_SAFEBOOT_MIN, fwNetSafebootOld()) == FWOTA_WARN_OLD)
    {
        Serial.printf("[AU];ota-update;note;safeboot_too_old;ver;%d;need;%d;nocap;%d;proceeding\n", fwNetSafebootVersion(), AU_SAFEBOOT_MIN, fwNetSafebootOld() ? 1 : 0);
        Serial.printf("[AU];note;flash once with the web flasher to install the new Safeboot\n");
    }
    // AU-30: Safeboot applies any record it finds; one whose dry run is still pending must not reach it unproven
    {
        FwStageRecord _vrec;
        if(fwNetLoadRecord(_vrec) && fwNetVerifyPending(_vrec.tag))
        {
            fwNetClearRecord();
            Serial.printf("[AU];ota-update;dropped_unverified;%s\n", _vrec.tag);
        }
    }
    auRebootToSafeboot();   // returns only without a safeboot partition (or AU-16: DIO bootloader, already reported)

    return CMD_DONE;
}
#endif

#if defined(ENABLE_MSGSTORE)
// Store node (mailbox) settings, stage 3
// + stage 4 sender-visible custody notice.
// T13: persisted through msgstore_settings.cpp's own keys/file, never
// through struct s_meshcom_settings. commandMatches() takes a word and what follows a space for
// the trailing-space (argument) forms, so storecall/storetime/storeslots/
// storenotice must be tested before the bare "store"/"storenotice" below --
// "store" (5 chars) alone would otherwise not reach them, but "storenotice"
// (11 chars) as an exact token would shadow "storenotice " if reordered.
static CmdEnd cmdStorecall(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+12);

    if(casecmp(_owner_c, (char*)"none") == 0)
    {
        msgstoreSetList("");
        msgstoreSettingsSave();
        Serial.printf("[STORE];list;\n");

        return CMD_DONE;
    }

    char normalized[MSGSTORE_LIST_MAX * MSGSTORE_CALL_MAX] = {0};
    int count = 0;
    bool bad = false;

    char *tok = strtok(_owner_c, ",");
    while(tok != NULL)
    {
        while(*tok == ' ')
            tok++;

        size_t tl = strlen(tok);
        while(tl > 0 && tok[tl-1] == ' ')
            tok[--tl] = 0;

        count++;

        if(count > MSGSTORE_LIST_MAX || !storeCallEntryValid(tok))
        {
            bad = true;
            break;
        }

        if(normalized[0] != 0)
            strncat(normalized, ",", sizeof(normalized) - strlen(normalized) - 1);
        strncat(normalized, tok, sizeof(normalized) - strlen(normalized) - 1);

        tok = strtok(NULL, ",");
    }

    if(bad || count == 0)
    {
        Serial.printf("[ERR];storecall;invalid entry or more than %d entries\n", MSGSTORE_LIST_MAX);

        return CMD_DONE;
    }

    msgstoreSetList(normalized);
    msgstoreSettingsSave();
    Serial.printf("[STORE];list;%s\n", msgstoreListCsv());

    return CMD_DONE;
}

static CmdEnd cmdStorecallShow(CmdCtx &ctx)
{
    Serial.printf("[STORE];list;%s\n", msgstoreListCsv());

    return CMD_DONE;
}

static CmdEnd cmdStoretime(CmdCtx &ctx)
{
    char _owner_c[300];
    int iVar = 0;

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+12);
    iVar = 0;
    if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01: 0 is out of range below
        iVar = 0;

    if(iVar < 1 || iVar > MSGSTORE_HOLD_MAX_H)
    {
        Serial.printf("[ERR];storetime;%d not between 1 and %d\n", iVar, MSGSTORE_HOLD_MAX_H);
        {
            char why[64];
            snprintf(why, sizeof(why), "storetime %d not between 1 and %d", iVar, MSGSTORE_HOLD_MAX_H);
            cmdRefusePhone(why);   // CMD-REFUSE-01
        }

        return CMD_DONE;
    }

    msgstoreConfigure(msgstoreMode(), msgstoreSlots(), (uint16_t)iVar);
    msgstoreSettingsSave();
    storePrintState();

    return CMD_DONE;
}

static CmdEnd cmdStoretimeShow(CmdCtx &ctx)
{
    storePrintState();

    return CMD_DONE;
}

static CmdEnd cmdStoreslots(CmdCtx &ctx)
{
    char _owner_c[300];
    int iVar = 0;

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+13);
    iVar = 0;
    if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01: 0 is out of range below
        iVar = 0;

    if(iVar < 1 || iVar > MSGSTORE_SLOTS_MAX)
    {
        Serial.printf("[ERR];storeslots;%d not between 1 and %d\n", iVar, MSGSTORE_SLOTS_MAX);
        {
            char why[64];
            snprintf(why, sizeof(why), "storeslots %d not between 1 and %d", iVar, MSGSTORE_SLOTS_MAX);
            cmdRefusePhone(why);   // CMD-REFUSE-01
        }

        return CMD_DONE;
    }

    // Allowed while entries are held: the core caps its use at the new
    // value.
    msgstoreConfigure(msgstoreMode(), (uint8_t)iVar, msgstoreHoldHours());
    msgstoreSettingsSave();
    storePrintState();

    return CMD_DONE;
}

static CmdEnd cmdStoreslotsShow(CmdCtx &ctx)
{
    storePrintState();

    return CMD_DONE;
}

static CmdEnd cmdStoreOff(CmdCtx &ctx)
{
    storeApplyMode(MSGSTORE_OFF);

    return CMD_DONE;
}

static CmdEnd cmdStoreOwn(CmdCtx &ctx)
{
    storeApplyMode(MSGSTORE_OWN);

    return CMD_DONE;
}

static CmdEnd cmdStoreList(CmdCtx &ctx)
{
    storeApplyMode(MSGSTORE_LIST);

    return CMD_DONE;
}

static CmdEnd cmdStoreHeard(CmdCtx &ctx)
{
    storeApplyMode(MSGSTORE_HEARD);

    return CMD_DONE;
}

static CmdEnd cmdStorenotice(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+14);

    if(casecmp(_owner_c, (char*)"on") == 0)
    {
        msgstoreSetNotice(true);
    }
    else if(casecmp(_owner_c, (char*)"off") == 0)
    {
        msgstoreSetNotice(false);
    }
    else
    {
        Serial.printf("[ERR];storenotice;must be on or off\n");

        return CMD_DONE;
    }

    msgstoreSettingsSave();
    Serial.printf("[STORE];notice;%s\n", msgstoreNotice() ? "on" : "off");

    return CMD_DONE;
}

static CmdEnd cmdStorenoticeShow(CmdCtx &ctx)
{
    Serial.printf("[STORE];notice;%s\n", msgstoreNotice() ? "on" : "off");

    return CMD_DONE;
}

// SNF-D7 (#1188): STOR = announce the mailbox calls to the central server.
// node_stor is an ordinary persisted setting (config_json.h row), default
// off until the server operator approves. commandMatches() is exact-token:
// "stor" never matches "store ..." and no --store* rung matches "stor", so
// the --store family is order-independent. Between the two stor rungs the
// argument form ("stor ") must stay first: the bare token also matches
// "stor on" (a space ends the token).
static CmdEnd cmdStor(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+7);

    if(casecmp(_owner_c, (char*)"on") == 0)
    {
        meshcom_settings.node_stor = 1;
    }
    else if(casecmp(_owner_c, (char*)"off") == 0)
    {
        meshcom_settings.node_stor = 0;
    }
    else
    {
        Serial.printf("[ERR];stor;must be on or off\n");

        return CMD_DONE;
    }

    save_settings();
    Serial.printf("[STOR];%s\n", meshcom_settings.node_stor ? "on" : "off");

    return CMD_DONE;
}

static CmdEnd cmdStorShow(CmdCtx &ctx)
{
    Serial.printf("[STOR];%s\n", meshcom_settings.node_stor ? "on" : "off");

    return CMD_DONE;
}

static CmdEnd cmdMbox(CmdCtx &ctx)
{
    // F3 (fable-dm-stage4-verdict-20260914.md): 200 bytes,
    // msgstoreFormatLine() carries
    // 15 numbers behind 94 bytes of literals, and 128 clamps the trailing
    // sto= field first on a store node that has been up for weeks.
    char line[200];
    msgstoreFormatLine(line, sizeof(line));
    Serial.printf("%s\n", line);

    int slots = msgstoreSlots();
    for(int islot=0; islot<slots; islot++)
    {
        const struct MsgStoreEntry *e = msgstoreEntry(islot);
        if(e == NULL)
            continue;

        unsigned long age_s = (unsigned long)((millis() - e->stored_ms) / 1000);

        // Never the payload text -- slot, dst, src, nnn, state, cycles.attempt, age.
        Serial.printf("[MBOX];%d;%s;%s;%u;%s;%u.%u;age;%lu\n",
            islot, e->dst, e->src, (unsigned)e->nnn, msgstoreStateName(e->state),
            (unsigned)e->cycles, (unsigned)e->attempt, age_s);
    }

    return CMD_DONE;
}
#endif

// Bare "store" is a single, unconditional rung on both build shapes --
// command_ladder_lint.py's exact-duplicate check only recognises
// NRF52_SERIES/ESP32 as mutually exclusive #if guards, not
// ENABLE_MSGSTORE, so two separate "store" rungs (one per #if/#else
// arm, as fork-main has it) would read as dead code. One rung, two
// bodies instead.
static CmdEnd cmdStore(CmdCtx &ctx)
{
#if defined(ENABLE_MSGSTORE)
    storePrintState();
#else
    // Ineligible board (T-Beam and other classic-ESP32 boards): the
    // setters above do not exist here, so a web setparam must not fall
    // into "unknown command" for the bare form either.
    Serial.printf("[STORE];unavailable\n");
#endif

    return CMD_DONE;
}

// RM-06 (#1189): --remotemgmt switches the HMAC-authenticated RM1 remote-management
// protocol (docs/concept-open-issues-20261004.md section 6.2 "Enable").
// node_rm is an ordinary persisted setting (config_json.h row), default off;
// all boards, not behind ENABLE_MSGSTORE. RM1 DMs are only acted on with
// node_rm == 1 AND a non-empty node_passwd, so turning it on without a
// password still stores the flag but warns. "remotemgmt" is not on the RM core's
// allowlist (a positive list), so a remote RM1 command can never reach this rung.
// commandMatches() is exact-token (no other rung matches "remotemgmt"); the
// argument rung ("remotemgmt ") must stay above the bare one, because a
// space ends the token and the bare rung would also match "remotemgmt on".
static CmdEnd cmdRemotemgmt(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+13);

    if(casecmp(_owner_c, (char*)"on") == 0)
    {
        meshcom_settings.node_rm = 1;
    }
    else if(casecmp(_owner_c, (char*)"off") == 0)
    {
        meshcom_settings.node_rm = 0;
    }
    else
    {
        Serial.printf("[ERR];remotemgmt;must be on or off\n");

        return CMD_DONE;
    }

    save_settings();
    Serial.printf("[RM];%s\n", meshcom_settings.node_rm ? "on" : "off");

    if(meshcom_settings.node_rm && (meshcom_settings.node_passwd[0] == 0x00 || meshcom_settings.node_passwd[0] == ' '))
    {
        Serial.printf("[RM];warn;no passwd, RM stays inactive\n");
        // the web password is a separate setting, so name the command; the phone never sees the serial line
        char hint[] = "remote management needs the node password: --passwd (not the web password)";
        cmdRefusePhone(hint);
    }

    return CMD_DONE;
}

static CmdEnd cmdRemotemgmtShow(CmdCtx &ctx)
{
    Serial.printf("[RM];%s\n", meshcom_settings.node_rm ? "on" : "off");

    return CMD_DONE;
}

// BF-01: --rmstrictsecurity switches the RM brute-force protection (node_rmstrict, default off):
// the receiver's per-sender lockout (3 rejects in 90 s lock the sender for 5 min), the receiver
// rate limits and the sender policy (unanswered budget, 10 s spacing, one-shot force). Off, only
// the correctness checks (format, allowlist, tag, replay counter) reject. Known consequence of
// the OFF default: a sender with the flag off does not hold back, so it can push a target with the
// flag ON into its lockout. Console and web only: "rmstrictsecurity" is not on the RM allowlist
// (a positive list), so a remote RM1 command can never reach this rung. The argument rung
// ("rmstrictsecurity ") stays above the bare one, as for --remotemgmt.
static CmdEnd cmdRmstrictsecurity(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+19);

    if(casecmp(_owner_c, (char*)"on") == 0)
    {
        meshcom_settings.node_rmstrict = 1;
    }
    else if(casecmp(_owner_c, (char*)"off") == 0)
    {
        meshcom_settings.node_rmstrict = 0;
    }
    else
    {
        Serial.printf("[ERR];rmstrictsecurity;must be on or off\n");

        return CMD_DONE;
    }

    save_settings();
    Serial.printf("[RM];strict=%s\n", meshcom_settings.node_rmstrict ? "on" : "off");

    return CMD_DONE;
}

static CmdEnd cmdRmstrictsecurityShow(CmdCtx &ctx)
{
    Serial.printf("[RM];strict=%s\n", meshcom_settings.node_rmstrict ? "on" : "off");

    return CMD_DONE;
}

#if defined(ESP32)
// The leading `else` sits INSIDE the ESP32 block: on nRF52 the block is gone
// and the chain continues with the txpower rung's own `else` below.
// AU-03 (#1187): firmware auto update switches. ESP32 only -- the update path
// (Safeboot) does not exist on nRF52. Both are ordinary persisted settings
// (config_json.h rows); the scheduler that acts on them is a later wave. Neither
// is on the RM allowlist (remote_cmd.cpp allowed() is a positive list), so a
// remote RM1 command can never reach these rungs (RM sets the channel with its own
// "upd chan" verb; both end in auSetChannel()). commandMatches() is exact-token:
// "autoupdate" / "updchan" collide with no other rung (ladder has no "update*"
// name). The argument rung ("autoupdate ") must stay above the bare one, because
// a space ends the token and the bare rung would also match "autoupdate notify".
static CmdEnd cmdAutoupdate(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+13);

    // install schedule: delay / day / time / status (auSchedCommand above commandAction)
    if(auSchedCommand(_owner_c))
        return CMD_DONE;

    if(casecmp(_owner_c, (char*)"off") == 0)
    {
        // D1: off no longer exists; notify is the lowest mode. Nothing is changed or saved.
        Serial.printf("[ERR];autoupdate;off removed, use notify\n");

        return CMD_DONE;
    }
    else if(casecmp(_owner_c, (char*)"notify") == 0)
    {
        meshcom_settings.node_autoupd = 1;
    }
    else if(casecmp(_owner_c, (char*)"auto") == 0)
    {
        // Unreachable in every build: the prodLockRefuses() gate in commandAction() answers
        // "--autoupdate auto" first. Kept as defence in depth (AU-12).
        // AU-12: auto may only be switched on while Safeboot can apply a staged update. Refuse
        // BEFORE the setting is touched or saved; off and notify never need Safeboot.
        if(!fwNetSafebootCapable())
        {
            if(!fwNetBootloaderQio())
                Serial.printf("[ERR];autoupdate;bootloader_dio;renew with the web flasher\n");
            else
            {
                Serial.printf("[ERR];autoupdate;safeboot_too_old;ver;%d;need;%d\n", fwNetSafebootVersion(), AU_SAFEBOOT_MIN);
                Serial.printf("[AU];note;flash once with the web flasher to install the new Safeboot\n");
            }

            return CMD_DONE;
        }
        meshcom_settings.node_autoupd = 2;
    }
    else
    {
        Serial.printf("[ERR];autoupdate;must be notify or auto\n");

        return CMD_DONE;
    }

    save_settings();
    Serial.printf("[AU];mode;%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify");
    // WiFi STA is started at boot only (esp32_main.cpp gate); AU on a node without
    // any other network service needs one reboot to bring WiFi up.
    if(meshcom_settings.node_autoupd > 0 && !meshcom_settings.node_hasIPaddress)
        Serial.printf("[AU];note;WiFi not up -- reboot to start it for auto update\n");

    return CMD_DONE;
}

static CmdEnd cmdAutoupdateShow(CmdCtx &ctx)
{
    Serial.printf("[AU];mode;%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify");
    auSchedPrint();

    return CMD_DONE;
}

static CmdEnd cmdUpdchan(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+10);

    uint8_t _uc;

    if(casecmp(_owner_c, (char*)"prod") == 0)
    {
        _uc = 0;
    }
    else if(casecmp(_owner_c, (char*)"dev") == 0)
    {
        _uc = 1;   // a build without MC_AU_DEV_CHANNEL answers RM_AU_NODEV below
    }
    else
    {
        Serial.printf("[ERR];updchan;must be prod or dev\n");

        return CMD_DONE;
    }

    // RM-UPDCHAN: auSetChannel() is the one setter (validates, saves, clears the last check result)
    switch(auSetChannel(_uc))
    {
        case RM_AU_CHAN_OK:
            Serial.printf("[AU];chan;%s\n", meshcom_settings.node_updchan ? "dev" : "prod");
            break;
        case RM_AU_NODEV:
            Serial.printf("[ERR];updchan;no dev channel in this build\n");
            break;
        case RM_AU_BUSY:
            Serial.printf("[ERR];updchan;busy\n");
            break;
        default:   // RM_AU_UNSUPPORTED (FWNET_STUB builds)
            Serial.printf("[ERR];updchan;unsupported\n");
            break;
    }

    return CMD_DONE;
}

static CmdEnd cmdUpdchanShow(CmdCtx &ctx)
{
    Serial.printf("[AU];chan;%s\n", meshcom_settings.node_updchan ? "dev" : "prod");

    return CMD_DONE;
}

// AU-05 (#1187): run the update steps now. "update " (argument form) is an exact
// prefix, so it never matches "updchan" / "autoupdate" and vice versa. Not on the RM
// allowlist. All three answer at once; the network job runs in the background, the
// result is read with --update status.
static CmdEnd cmdUpdate(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+9);

    FwNetStatus _au;
    fwNetGetStatus(_au);
    const bool _auBusy = (_au.state == FWS_BUSY);
    const bool _auNewer = _au.availNewer && _au.availTag[0] != '\0';

#if INSTRUMENT_ENABLED
    // bench only: --update stagelan <http://ip:port/path.autoupdate> <ilen> <tag>. The URL must be
    // plain http to a private IPv4 (fwLanUrlParse); not in a release build.
    if(strncmp(_owner_c, "stagelan ", 9) == 0)
    {
        char _lurl[200], _ltag[24];
        unsigned long _lilen = 0;
        _lurl[0] = '\0';
        _ltag[0] = '\0';
        if(_auBusy)
            Serial.printf("[ERR];update;busy\n");
        else if(sscanf(_owner_c + 9, "%199s %lu %23s", _lurl, &_lilen, _ltag) != 3)
            Serial.printf("[ERR];update;stagelan <http://ip:port/path.autoupdate> <ilen> <tag>\n");
        else if(!fwNetStartLan(_lurl, (uint32_t)_lilen, _ltag))
            Serial.printf("[ERR];update;stagelan not started (url not private http, bad ilen/tag, busy or no WiFi)\n");
        else
            Serial.printf("[AU];stagelan;started;%s\n", _ltag);
    }
    // bench only: --update heapgate <bytes> sets the free-heap threshold of the TLS gate (0 = default), RAM only
    else
    if(strncmp(_owner_c, "heapgate ", 9) == 0)
    {
        const unsigned long _hg = strtoul(_owner_c + 9, NULL, 10);
        fwNetSetHeapGateOverride((uint32_t)_hg);
        Serial.printf("[AU];heapgate;set;%lu\n", _hg);
    }
    // bench only (AU-31): --update drynomem arms a RAM-only one-shot: the next stage's dry run is skipped and fails
    // with nomem, so the deferral to a verify boot runs as for a real memory failure.
    else
    if(casecmp(_owner_c, (char*)"drynomem") == 0)
    {
        fwNetArmDryNomem();
        Serial.printf("[AU];drynomem;armed\n");
    }
    // bench only: --update bleguardcycle <n> runs n forced BLE stack deinit/reinit cycles (guard set and cleared),
    // one per second, from the update tick; prints [AU];bleguard;cycle;<i>;heap;<free>;blk;<largest>;resume;<0|1>
    // plus int/min/ablk/abytes/tasks/tmr_armed counters per cycle, and a baseline line with i=0 at the start.
    // --update bleguardcycle0 <n> is the control run: same tick and counters, no pause and no resume (resume;2).
    // Works on any ESP32 in an INSTRUMENT build (AU-20); otherwise classic ESP32 only.
    else
    if(strncmp(_owner_c, "bleguardcycle ", 14) == 0 || strncmp(_owner_c, "bleguardcycle0 ", 15) == 0)
    {
        const bool _bctl = _owner_c[13] == '0';
        const unsigned long _bn = strtoul(_owner_c + (_bctl ? 15 : 14), NULL, 10);
        #if !(AU_BLE_PAUSE || INSTRUMENT_ENABLED)
        (void)_bn; (void)_bctl;
        Serial.printf("[ERR];update;bleguardcycle: classic ESP32 only\n");
        #else
        extern bool auInstrBleGuardCycleCtl(uint16_t n);
        if(_auBusy)
            Serial.printf("[ERR];update;busy\n");
        else if(_bn < 1 || _bn > 100 || !(_bctl ? auInstrBleGuardCycleCtl((uint16_t)_bn) : auInstrBleGuardCycle((uint16_t)_bn)))
            Serial.printf("[ERR];update;bleguardcycle <1..100> (not while a guard or a cycle run is active)\n");
        else
            Serial.printf("[AU];bleguard;cycle;start;%lu%s\n", _bn, _bctl ? ";ctl" : "");
        #endif
    }
    // bench only: --update checknow makes the automatic check path due now
    else
    if(casecmp(_owner_c, (char*)"checknow") == 0)
    {
        auInstrCheckNow();
        Serial.printf("[AU];checknow;armed\n");
    }
    else
#endif
    // OTA-LOWHEAP-01 / AU-30: forget and unstage also exist in MC_AU_TEST bench builds (tools/mc_build_defines.py),
    // so repeated download runs need no INSTRUMENT image and no reflash between runs. Bench only: MC_AU_TEST is
    // never set in CI or release builds.
#if INSTRUMENT_ENABLED || defined(MC_AU_TEST)
    // bench only: --update forget clears fwstage/last, so the tag can be offered again
    if(casecmp(_owner_c, (char*)"forget") == 0)
        Serial.printf("[AU];forget;%s\n", fwNetForgetLast() ? "ok" : "failed");
    // bench only: --update unstage drops the staged record (NVS) so a download can be measured again
    else
    if(casecmp(_owner_c, (char*)"unstage") == 0)
    {
        fwNetClearRecord();
        Serial.printf("[AU];unstage;ok\n");
    }
    else
#endif
    if(casecmp(_owner_c, (char*)"check") == 0)
    {
        if(_auBusy || !fwNetStart(FWJ_CHECK, (uint8_t)meshcom_settings.node_updchan))
            Serial.printf("[ERR];update;check not started (busy or no WiFi)\n");
        else
            Serial.printf("[AU];check;started;chan;%s\n", meshcom_settings.node_updchan ? "dev" : "prod");
    }
    else if(casecmp(_owner_c, (char*)"install") == 0)
    {
        if(_auBusy)
        {
            Serial.printf("[ERR];update;busy\n");
        }
        else if(!fwNetBootloaderQio())
        {
            // AU-16: the handover is blocked anyway, so do not download (web "Download" lands here too)
            Serial.printf("[ERR];update;bootloader_dio;renew with the web flasher\n");
        }
        else if(_au.staged && _au.availTag[0] != '\0' && strcmp(_au.stagedTag, _au.availTag) == 0)
        {
            // before the availNewer test: staging records the tag as installed, so the
            // next CHECK can report "not newer" (undated running image) and this case would otherwise be unreachable
            Serial.printf("[AU];install;already_staged;%s\n", _au.stagedTag);
        }
        else if(_auNewer && !_au.installable)
        {
            // newer release without a matching .autoupdate asset and digest: nothing to download
            Serial.printf("[AU];install;no_asset;%s\n", _au.availTag);
        }
        else if(_auNewer)
        {
            if(fwNetStart(FWJ_DOWNLOAD, (uint8_t)meshcom_settings.node_updchan))
                Serial.printf("[AU];install;started;%s;handover;%s\n", _au.availTag, "manual");
            else
                Serial.printf("[ERR];update;install not started (busy or no WiFi)\n");
        }
        else
        {
#if AU_BLE_PAUSE
            // OTA-LOWHEAP-01 / AU-30: one user action, one BLE pause. With no phone on BLE the CHECK runs under the
            // guard with the DOWNLOAD chained (auGuardTick starts it only for an installable newer release), so the
            // heap freed by the pause and the AU buffer carry over instead of a second pause and a second click.
            // Loop task (console and the web "updinstall" button both run here), as auBleGuardRequest requires.
            if(!fwNetPhoneHeld() && !auBleGuardActive() && auBleGuardRequest(true))
                Serial.printf("[AU];install;check_first;chain\n");
            else
#endif
            // nothing known to be newer yet: check first, the user retries when it is done
            if(fwNetStart(FWJ_CHECK, (uint8_t)meshcom_settings.node_updchan))
                Serial.printf("[AU];install;check_first;retry_when_done\n");
            else
                Serial.printf("[ERR];update;check not started (busy or no WiFi)\n");
        }
    }
    else if(casecmp(_owner_c, (char*)"apply") == 0)
    {
        // operator action (bench): hand over now, no update window, no idle / phone
        // test; the battery floor still applies (QA-AU-09). Needs a valid staged
        // record; fwNetLoadRecord() drops a stale one.
        FwStageRecord _rec;
        if(_auBusy)
        {
            Serial.printf("[ERR];update;busy\n");
        }
        else if(!fwNetLoadRecord(_rec))
        {
            Serial.printf("[AU];apply;nothing_staged\n");
        }
        else
        {
            // the operator may have updated Safeboot meanwhile: try even with the old-Safeboot flag
            if(!fwNetBootloaderQio())
            {
                // AU-16: the Safeboot handover guard would refuse anyway; stop before the NVS marker
                Serial.printf("[ERR];safeboot;bootloader_dio;renew with the web flasher\n");
                return CMD_DONE;
            }
            if(!fwBattOk(battHardwarePresent(), global_batt))
            {
                // QA-AU-09: the erase + rewrite of ota_0 must not start on a weak battery
                Serial.printf("[AU];apply;refuse;battery\n");
                return CMD_DONE;
            }
            if(fwNetSafebootOld())
                Serial.printf("[AU];apply;note;old_safeboot_flag_set_trying_anyway\n");
            else if(!fwNetSafebootCapable())
                Serial.printf("[AU];apply;note;safeboot_too_old;ver;%d;trying_anyway\n", fwNetSafebootVersion());
            if(fwNetVerifyPending(_rec.tag))
            {
                // AU-30: the dry run was deferred (no memory after the download): run it on a verify boot first,
                // which hands over itself when it passes
                if(!fwNetArmVerifyBoot(_rec.tag))
                    Serial.printf("[ERR];update;nvs\n");
                else
                {
                    Serial.printf("[AU];apply;verify_boot;%s\n", _rec.tag);
                    auRestartForVerify();
                }
            }
            else
            if(!fwNetMarkHandover(_rec.tag))   // before the reboot, as in the auto path
            {
                Serial.printf("[ERR];update;nvs\n");
            }
            else
            {
                Serial.printf("[AU];handover;%s\n", _rec.tag);
                if(!auRebootToSafeboot())
                {
                    fwNetUnmarkHandover();
                    if(fwNetBootloaderQio())   // AU-16: the DIO guard has reported itself
                        Serial.printf("[ERR];update;no safeboot partition\n");
                }
            }
        }
    }
    else if(casecmp(_owner_c, (char*)"status") == 0)
    {
        Serial.printf("[AU];status;mode;%s;chan;%s;avail;%s;newer;%d;staged;%s;busy;%d;err;%s;safeboot;%s;sbver;%d;sbneed;%d;boot;%s;spi0;0x%08x\n",
            meshcom_settings.node_autoupd == 2 ? "auto" : "notify",
            meshcom_settings.node_updchan ? "dev" : "prod",
            _au.availTag[0] ? _au.availTag : "none",
            _au.availNewer ? 1 : 0,
            (_au.staged && _au.stagedTag[0]) ? _au.stagedTag : "none",
            _auBusy ? 1 : 0,
            _au.lastErr[0] ? _au.lastErr : "none",
            fwNetSafebootWhy(),
            fwNetSafebootVersion(), AU_SAFEBOOT_MIN,
            fwNetBootloaderQio() ? "qio" : "dio", (unsigned)fwNetSpi0Ctrl());
    }
    else
    {
        Serial.printf("[ERR];update;must be check, install, status or apply\n");
    }

    return CMD_DONE;
}

static CmdEnd cmdUpdateShow(CmdCtx &ctx)
{
    Serial.printf("[ERR];update;must be check, install, status or apply\n");

    return CMD_DONE;
}
#endif

extern const CmdRow CMD_ROWS_MANAGE[] = {
#if defined(ESP32)
    {"ota-update", cmdOtaUpdate},
#endif
#if defined(ENABLE_MSGSTORE)
    {"storecall ", cmdStorecall},
    {"storecall", cmdStorecallShow},
    {"storetime ", cmdStoretime},
    {"storetime", cmdStoretimeShow},
    {"storeslots ", cmdStoreslots},
    {"storeslots", cmdStoreslotsShow},
    {"store off", cmdStoreOff},
    {"store own", cmdStoreOwn},
    {"store list", cmdStoreList},
    {"store heard", cmdStoreHeard},
    {"storenotice ", cmdStorenotice},
    {"storenotice", cmdStorenoticeShow},
    {"stor ", cmdStor},
    {"stor", cmdStorShow},
    {"mbox", cmdMbox},
#endif
    {"store", cmdStore},
    {"remotemgmt ", cmdRemotemgmt},
    {"remotemgmt", cmdRemotemgmtShow},
    {"rmstrictsecurity ", cmdRmstrictsecurity},
    {"rmstrictsecurity", cmdRmstrictsecurityShow},
#if defined(ESP32)
    {"autoupdate ", cmdAutoupdate},
    {"autoupdate", cmdAutoupdateShow},
    {"updchan ", cmdUpdchan},
    {"updchan", cmdUpdchanShow},
    {"update ", cmdUpdate},
    {"update", cmdUpdateShow},
#endif
    {nullptr, nullptr}
};
