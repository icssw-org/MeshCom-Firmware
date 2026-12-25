#include "cmd_common.h"
#include <mesh_log.h>
#include "cmd_table.h"
#include "app_registers.h"
#include "ble_json_frame.h"
#include "esp32/pa_control.h"   // paHasRxBypass()

// "--getset <topic>": settings for the phone app, asked one topic at a time. The phone gets one or
// two JSON packets, a console the same text.
static void sendRegister(const CmdCtx &ctx, JsonDocument &doc)
{
    // a packet over the limit loses keys at its end, and the app then takes them for "not on this board"
    const size_t len = measureJson(doc);
    if(len > BLE_JSON_PAYLOAD_MAX)
        mlog('W', "app.drop why=reg_cut len=%u", (unsigned)len);

    // ctx.ble alone also means "typed on a console while a phone is connected"
    if(ctx.ble && bRxFromPhone)
        return sendBleJsonRegister(doc);

    char line[BLE_JSON_PAYLOAD_MAX + 60];
    serializeJson(doc, line, sizeof(line));
    printfdeb("%s\n", line);
}

// One function per topic: fills the packet, part 0 or 1. True: there is a second one.
typedef bool (*TopicFill)(JsonDocument &doc, int part);

static bool getSys(JsonDocument &doc, int)
{
    appRegSys(doc, paHasRxBypass());
    return false;
}

static bool getTel(JsonDocument &doc, int part)
{
    if(part)
        appRegTel2(doc);
    else
        appRegTel1(doc);
    return true;
}

#if defined(ENABLE_MSGSTORE)
static bool getStore(JsonDocument &doc, int part)
{
    if(part)
    {
        doc["TYP"] = "STL";
        doc["CALLS"] = msgstoreListCsv();
        return true;
    }
    doc["TYP"] = "ST";
    doc["MODE"] = msgstoreModeName(msgstoreMode());
    doc["HOLD"] = msgstoreHoldHours();
    doc["SLOTS"] = msgstoreSlots();
    doc["USED"] = msgstoreUsed();
    doc["NOTE"] = msgstoreNotice();
    return true;
}
#endif

#if defined(ESP32)
static bool getUpd(JsonDocument &doc, int)
{
    appRegUpd(doc);
    return false;
}

static bool getAprsWx(JsonDocument &doc, int part)
{
    if(part)
    {
        char fields[sizeof(meshcom_settings.node_aprswxfld)];
        aprsWxFieldsToString(aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld), fields, sizeof(fields));
        appRegAprsWx2(doc, fields);
    }
    else
        appRegAprsWx1(doc);
    return true;
}
#endif

#if defined(APP_REG_BEEP)
static bool getBeep(JsonDocument &doc, int)
{
    appRegBeep(doc);
    return false;
}
#endif

static bool getPosFrame(JsonDocument &doc, int)
{
    char vals[POS_VALS_KW_MAX];
    posValsToKw(posValsInUse(meshcom_settings.node_posvals) ? meshcom_settings.node_posvals : "", vals, sizeof(vals));
    appRegPosFrame(doc, vals);
    return false;
}

static bool getBlock(JsonDocument &doc, int)
{
    char calls[BLOCKLIST_CSV_MAX];
    blockListGet(calls, sizeof(calls));
    doc["TYP"] = "BC";
    doc["CALLS"] = calls;
    return false;
}

static bool getIoNames(JsonDocument &doc, int part)
{
    doc["TYP"] = part ? "INB" : "INA";
    appRegIoNames(doc, meshcom_settings.node_mcp17t + part * 8, BLE_JSON_PAYLOAD_MAX);
    return true;
}

#if defined(APP_REG_DISP)
static bool getDisp(JsonDocument &doc, int)
{
    appRegDisp(doc);
    return false;
}
#endif

static const struct { const char *name; TopicFill fill; } TOPICS[] = {
    {"sys", getSys},
    {"tel", getTel},
#if defined(ENABLE_MSGSTORE)
    {"store", getStore},
#endif
#if defined(ESP32)
    {"upd", getUpd},
    {"aprswx", getAprsWx},
#endif
#if defined(APP_REG_BEEP)
    {"beep", getBeep},
#endif
    {"posframe", getPosFrame},
    {"block", getBlock},
    {"ionames", getIoNames},
#if defined(APP_REG_DISP)
    {"disp", getDisp},
#endif
};

static CmdEnd cmdGetset(CmdCtx &ctx)
{
    const char *arg = ctx.msg + 2 + 6;
    while(*arg == ' ')
        arg++;
    for(const auto &t : TOPICS)
    {
        if(strcmp(arg, t.name) == 0)
        {
            JsonDocument doc;
            for(int part = 0; part < 2; part++)
            {
                doc.clear();
                const bool more = t.fill(doc, part);
                sendRegister(ctx, doc);
                if(!more)
                    break;
            }
            return CMD_DONE;
        }
    }
    cmdRefuse("getset: no topic <%.20s> on this board\n", arg);
    return CMD_DONE;
}

extern const CmdRow CMD_ROWS_GETSET[] = {
    {"getset", cmdGetset},
    {nullptr, nullptr}
};
