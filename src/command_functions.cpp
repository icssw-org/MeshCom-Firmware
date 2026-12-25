// The console command interpreter: splits a line at " --<letter>", runs the gates, the on/off table and the command table.
// The commands are in src/commands/.
#include "commands/cmd_common.h"

unsigned long rebootAuto = 0;   // millis() deadline of the console auto-reboot, 0 = none

char print_buff[350];

uint8_t msg_buffer[MAX_MSG_LEN_PHONE];

char msg_detail[100];

bool bRxFromPhone = false;

size_t json_len = 0;

// CS-01: maxhop.h is Arduino-free (native test), configuration_global.h is not --
// so the default is written down twice. It must not drift.
static_assert(PRODLOCK_PING_INTERVAL == PING_INTERVAL && PRODLOCK_PING_MAX == PING_MAX &&
              PRODLOCK_MAX_HOP_POS == MAX_HOP_POS_DEFAULT && PRODLOCK_HOP_LIMIT == MAX_HOP_LIMIT,
              "prod_lock.h constants must mirror configuration_global.h");

static_assert(MAXHOP_TEXT_FALLBACK == MAX_HOP_TEXT_DEFAULT,
              "maxhop.h MAXHOP_TEXT_FALLBACK and configuration_global.h MAX_HOP_TEXT_DEFAULT differ");

static_assert(MAXHOP_TEXT_MAX < MAX_HOP_LIMIT,
              "the serial --maxhop range must stay inside the on-air hop limit");

// CMD-REFUSE-01: refusals of a command go back to the phone when it came from there; restored on return
// (a nested call from a button or RM must not clear the flag of the command around it).
struct CmdPhoneScope
{
    bool prev;
    explicit CmdPhoneScope(bool b) : prev(s_cmdFromPhone) { s_cmdFromPhone = b; }
    ~CmdPhoneScope() { s_cmdFromPhone = prev; }
};

// One command out of a line with several. CMD-SPLIT-02: one that does not fit msg_detail is refused, not cut or
// dropped; the message names the command only, its value can be a password.
static void runChained(const char *text, size_t len, bool ble)
{
    while(len >= sizeof(msg_detail) && (text[len-1] == ' ' || text[len-1] == '\t'))
        len--;   // the blanks before the next command do not count
    if(len >= sizeof(msg_detail))
    {
        CmdPhoneScope phone(ble);
        cmdRefuse("%.*s refused: longer than %i characters, send it on its own\n", (int)strcspn(text, " "), text, (int)sizeof(msg_detail) - 1);
        return;
    }

    memset(msg_detail, 0x00, sizeof(msg_detail));
    memcpy(msg_detail, text, len);

    if(bDisplayCont && bDisplayInfo)
    {
        printfdeb("MORE:<%s>\n", msg_detail);
    }

    commandAction(msg_detail, ble);
}

void commandAction(char *msg_text, int iphone, bool rxFromPhone)
{
    bRxFromPhone = rxFromPhone;

    bool ble=false;
    
    if(iphone == 1)
        ble=true;

    // CMD-DASH-01: before the splitter looks for "--". Writes only when a non-ASCII dash is present,
    // so the (char*)"--..." literals some callers pass are never touched.
    commandFoldDashes(msg_text);
    cmdOwnNetNewLine();

    // loop more commands from one string
    // --setcall OE3WAS-10 --setpwd 12345678 --setssid Drei_H288A_24G_yAFG --webserver on --button gpio 12 --button on ......
    if(bDisplayCont && bDisplayInfo)
    {
        printfdeb("");
        printfdeb("START CHECK:");
    }

    size_t start = 0;
    for(size_t pos = 1; msg_text[pos-1] != 0 && msg_text[pos] != 0; pos++)
    {
        if(commandStartsAt(msg_text, pos))
        {
            runChained(msg_text + start, pos - start, ble);
            start = pos;
        }
    }

    // only one command
    if(start > 0)
    {
        runChained(msg_text + start, strlen(msg_text + start), ble);
    }
    else
    {
        if(bDisplayCont && bDisplayInfo)
        {
            printfdeb("ONE:<%s>\n", msg_text);
        }

        commandAction(msg_text, ble);
    }

    bRxFromPhone = false;
}

// Refusals that come before everything else. True: refused, the reply is out.
static bool cmdRefusedByGate(const CmdCtx &ctx)
{
#if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
    // LED-04: the heartbeat must not take a pad OneWire/DHT owns (T-Beam: both GPIO4). Refuse before the row saves.
    if(commandMatches(ctx.msg+2, "board led on") && !boardLedPinUsable())
    {
        printfdeb("\n--board led refused: LED pin is used by OneWire/DHT (see --info, --owgpio)\n");
        return true;
    }
    if(commandMatches(ctx.msg+2, "board led steady") && !boardLedPinUsable())   // WEB-LED-01: same refusal as "on"
    {
        printfdeb("\n--board led refused: LED pin is used by OneWire/DHT (see --info, --owgpio)\n");
        return true;
    }
#endif
#if defined(NRF52_NO_ETH) && !HAS_PHONE_GW
    // No uplink in this build (no gateway over the phone either): refuse before the row saves the flag and announces HG to the
    // neighbours. "--gateway off" stays allowed so a stale flag from older firmware can be cleared.
    if(commandMatches(ctx.msg+2, "gateway on"))
    {
        printfdeb(NRF52_NO_ETH_MSG);
        return true;
    }
#endif
#if defined(ESP32)
    // MCFW-WX1 (review finding 2, option B): the WX call must be set and differ from the node call. Refuse before the row saves.
    if(commandMatches(ctx.msg+2, "aprswx on"))
    {
        const char *awWhy = aprsWxRefuseNow();
        if(awWhy != NULL)
        {
            printfdeb("\n--aprswx refused: %s\n", awWhy);
            return true;
        }
    }
#endif
    // Production lock: locked settings and the never-settable auto update mode are refused here,
    // in the inner function, so console, web, BLE and every chained sub-command pass the gate.
    {
        const char *lockedName = prodLockRefuses(ctx.msg+2, INSTRUMENT_ENABLED != 0);
        if(lockedName != NULL)
        {
            snprintf(print_buff, sizeof(print_buff), "[ERR];locked;%s\n", lockedName);
            Serial.print(print_buff);
            if(ctx.ble)
                addBLECommandBack(print_buff);
            return true;
        }
    }

    return false;
}

// The on/off table. True: the line was a switch, `end` says whether cmdReply() still runs.
static bool cmdRunToggle(CmdCtx &ctx, CmdEnd &end)
{
    ToggleAction tgact = toggleApply(COMMAND_TOGGLES, COMMAND_TOGGLES_N, ctx.msg+2);

    if(!tgact.matched)
        return false;

    if(tgact.echo)
    {
        // The rungs echoed one literal beginning with '\n'; rebuild it from
        // the row name so the table needs no second string.
        char tgecho[48];
        snprintf(tgecho, sizeof(tgecho), "\n%s", tgact.name + 2);

        if(tgact.echo & TG_ECHO_LN)
            printlndeb(tgecho);
        else
            printfdeb("%s", tgecho);
    }

    if(tgact.save)
        save_settings();

    if(ctx.ble)
    {
        switch(tgact.dirty)
        {
            case TG_DIRTY_NODE:   ctx.wantNode = true;   break;
            case TG_DIRTY_SENS:   ctx.wantSens = true;   break;
            case TG_DIRTY_ANALOG: ctx.wantAnalog = true; break;
            case TG_DIRTY_WIFI:   ctx.wantWifi = true;   break;
            default: break;
        }

        if(tgact.ble_echo)
            addBLECommandBack((char*)tgact.name);
    }

    // After the save, exactly as the rungs had it -- see command_toggles.h.
    if(tgact.post_after)
        tgact.post_after();

    if(!tgact.breturn)
    {
        // A node-settings row that must not fall through (see "--via on"):
        // answer the phone here, as the tail's ctx.wantNode branch would.
        if(ctx.ble && tgact.dirty == TG_DIRTY_NODE)
            sendNodeSetting();

        end = CMD_DONE;
        return true;
    }

    ctx.handled = true;
    return true;
}

static const CmdRow *const CMD_FAMILIES[] = {
    CMD_ROWS_SYSTEM, CMD_ROWS_MESH, CMD_ROWS_POSITION, CMD_ROWS_DISPLAY, CMD_ROWS_RADIO, CMD_ROWS_NETWORK, CMD_ROWS_SERVICES,
    CMD_ROWS_APRS, CMD_ROWS_SENSORS, CMD_ROWS_IO, CMD_ROWS_MANAGE, CMD_ROWS_GETSET, CMD_ROWS_BENCH, CMD_ROWS_HELP,
};

static const CmdRow *cmdFind(const char *text)
{
    for(const CmdRow *row : CMD_FAMILIES)
        for(; row->name != nullptr; row++)
            if(commandMatches(text, row->name))
                return row;
    return nullptr;
}

void commandAction(char *umsg_text, bool ble)
{
    CmdPhoneScope cmdPhoneScope(ble);

    char msg_text[300] = {};   // commands without their argument read behind the end of the text
    CmdCtx ctx;
    ctx.msg = msg_text;
    ctx.ble = ble;

    commandFoldDashes(umsg_text);   // CMD-DASH-01: callers that skip the splitter (web GUI, RM, T-Deck)

    String sVar = umsg_text;
    sVar.trim();

    if(DBG_BLE && ble)
    {
        if(sVar.startsWith("--aprsis pass"))
            printfdeb("commandAction [--aprsis pass ***] ble:%i\n", ble);
        else
            printfdeb("commandAction [%s] ble:%i\n", sVar.c_str(), ble);
    }

    if(memcmp(sVar.c_str(), "--", 2) != 0)
    {
        if(ble)
        {
            snprintf(print_buff, sizeof(print_buff), "--wrong command %s\n", sVar.c_str());
            addBLECommandBack(print_buff);
        }

        printfdeb("\nMeshCom %-4.4s%-1.1s Client\n...wrong command %s\n", SOURCE_VERSION, SOURCE_VERSION_SUB, sVar.c_str());

        return;
    }
    else
    {
        snprintf(msg_text, sizeof(msg_text), "%s", sVar.c_str());
    }

    if(cmdRefusedByGate(ctx))
        return;

    // The on/off table comes first: "--setlog on" must win over "--setlog <call>".
    CmdEnd end = CMD_TAIL;
    if(!cmdRunToggle(ctx, end))
    {
        const CmdRow *row = cmdFind(msg_text + 2);
        if(row != nullptr)
            end = row->run(ctx);
    }

    if(end == CMD_TAIL)
        cmdReply(ctx);
}
