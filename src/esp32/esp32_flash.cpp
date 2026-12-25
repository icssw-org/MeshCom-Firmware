#include <Arduino.h>
#include <mesh_log.h>
#if defined(MC_SAFEBOOT)
// Safeboot links no mesh_log.cpp (its atomic flag does not link there): the same words as plain lines
static void safebootLog(char, const char *fmt, ...)
{
    char line[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    Serial.println(line);
}
#define mlog safebootLog
#endif

#include "esp32_flash.h"
#if !defined(MC_SAFEBOOT)
// TM-32: der Sanitize-Pfad braucht Varianten-Konstanten (configuration.h via
// lora_setchip.h), die der minimale Safeboot-Build nicht hat -- und kein Radio,
// dessen Parameter zu plausibilisieren waeren.
#include <settings_sanitize.h>
#include <msgid_counter.h>
#include <lora_setchip.h>
#include <prod_lock.h>   // prodLockNormalise(): production-locked settings, dependency-free
#include <daylight.h>    // TD-23: BL_DAY_DEFAULT / BL_NIGHT_DEFAULT for the backlight sanitize
#include <instrument.h>  // INSTRUMENT_ENABLED
#include <fw_schedule.h>  // fwSchedSanitize(): install schedule settings after a load (pure, header-only)
#if !defined(NATIVE_BUILD)
#include "pin_board.h"   // GPIO-01: pinRepairLoaded() with the board context (after the variant includes via lora_setchip.h)
#endif
#else
#include <maxhop.h>   // MAXHOP_TEXT_FALLBACK, dependency-frei (siehe unten)
#endif

#include <settings_schema.h>
#include <alt_qnh.h>   // altMigrateLegacyZero(), ALT_UNSET (ALT-QNH wave 6)
#include <settings_store.h>
#include <counters_store.h>
#include <rm_nodes_store.h>
#include <nvs_diag.h>
#if !defined(MC_SAFEBOOT)
#include <blocked_calls.h>
#endif

#include <cstring>
#include <new>

void save_settings(void);
void save_node_alt(void);

#include <Preferences.h>

#include "printfdeb_functions.h"

Preferences preferences;

s_meshcom_settings meshcom_settings;

// ---------------------------------------------------------------------------
// D1-04 W3 Task 2: fail-closed guard against the class of defect this same
// wave found and fixed (sanitize_loaded_settings() calling save_settings()
// from inside init_flash()'s own open load handle -- see
// test/test_esp32_flash_lifecycle for the full writeup and the mutation that
// reproduces it). 245 save_settings() call sites exist in src/; any future
// one reached while init_flash() still holds its read handle open repeats
// the defect silently. This flag is the one thing standing between that and
// a loud, cheap refusal: false on every call except the one window it
// actually needs to be true, so the normal (non-init_flash) path pays one
// bool read.
static bool g_flash_load_in_progress = false;

#if defined(NATIVE_BUILD) || defined(UNIT_TEST)
// Test-only hook: lets a native test drive save_settings()'s refusal path
// directly (flag on, call it, flag off) without reproducing the historical
// call-ordering bug inside init_flash() itself, which would mean editing the
// real control flow just to exercise the guard. Compiled out of every real
// firmware build.
extern "C" void mc_test_set_flash_load_in_progress(bool v) { g_flash_load_in_progress = v; }
#endif

// ---------------------------------------------------------------------------
// D1-04 W3 Task 1: the ESP32 NVS backend for settings_schema.
//
// One dispatch per settings_store::FieldType, straight into/out of
// Preferences' own typed get/put calls, keyed by FieldDescriptor::offset into
// `meshcom_settings`. This replaces the old hand-written list of 134
// preferences.get*()/132 preferences.put*() calls: adding a field to
// CFG_FIELD_LIST/SETTINGS_PERSIST_ONLY_LIST (settings_schema.h) is now the
// only edit needed to persist it on ESP32 too.
//
// CFG_CHR -> FieldType::U8 (settings_schema.cpp's own mapping) is dispatched
// via preferences.getChar()/putChar() here, not getUChar()/putUChar(): every
// U8 row in this table today is one of the four CFG_CHR fields (node_symid,
// node_symcd, node_lat_c, node_lon_c), and the ORIGINAL hand-written code
// already used getChar()/putChar() for exactly these -- matching that API
// keeps the NVS value TYPE (not just the key spelling) byte-identical to
// what every already-provisioned node has on flash today (Preferences' NVS
// types are read back strictly by the type they were written with).
//
// node_gpsbaud/node_cleanflash (the two FieldType::U32 rows) were previously
// written with putULong()/read with getUInt() -- an existing asymmetry in
// the hand-written code that round-trips fine because `unsigned long` and
// `uint32_t` are the same 4-byte width on this architecture, so both API
// names produce the identical NVS type tag (PT_U32). Dispatched here via
// getUInt()/putUInt() uniformly: same on-flash type, one call pair instead
// of two spellings for the same thing.
// ---------------------------------------------------------------------------
namespace
{

void loadFieldFromPreferences(const settings_store::FieldDescriptor &d, void *base)
{
    void *field = (uint8_t *)base + d.offset;
    switch (d.type)
    {
    case settings_store::FieldType::STRING:
    {
        char *buf = (char *)field;
        // "Missing key -> keep the field's current value" (settings_store.h's
        // own decode() contract, replicated here): the current buffer
        // content -- already NUL-terminated within `d.size` by construction
        // -- is passed as Preferences' own default, so an absent key leaves
        // the field exactly as it was, and a present key overwrites it,
        // bounded to the buffer.
        String cur(buf);
        String v = preferences.getString(d.key, cur);
        snprintf(buf, d.size, "%s", v.c_str());
        break;
    }
    case settings_store::FieldType::I8:
    case settings_store::FieldType::U8:
    {
        int8_t *p = (int8_t *)field;
        *p = preferences.getChar(d.key, *p);
        break;
    }
    case settings_store::FieldType::I32:
    {
        int32_t *p = (int32_t *)field;
        *p = preferences.getInt(d.key, *p);
        break;
    }
    case settings_store::FieldType::U32:
    {
        uint32_t *p = (uint32_t *)field;
        *p = preferences.getUInt(d.key, *p);
        break;
    }
    case settings_store::FieldType::FLOAT:
    {
        float *p = (float *)field;
        *p = preferences.getFloat(d.key, *p);
        break;
    }
    case settings_store::FieldType::DOUBLE:
    {
        double *p = (double *)field;
        *p = preferences.getDouble(d.key, *p);
        break;
    }
    case settings_store::FieldType::BOOL:
    {
        bool *p = (bool *)field;
        *p = preferences.getBool(d.key, *p);
        break;
    }
    }
}

// Returns false when the put wrote nothing although it had a value to write (LIVE-04).
bool saveFieldToPreferences(const settings_store::FieldDescriptor &d, void *base)
{
    void *field = (uint8_t *)base + d.offset;
    switch (d.type)
    {
    case settings_store::FieldType::STRING:
    {
        String v = (char *)field;
        return preferences.putString(d.key, v) > 0 || v.length() == 0;
    }
    case settings_store::FieldType::I8:
    case settings_store::FieldType::U8:
        return preferences.putChar(d.key, *(int8_t *)field) > 0;
    case settings_store::FieldType::I32:
        return preferences.putInt(d.key, *(int32_t *)field) > 0;
    case settings_store::FieldType::U32:
        return preferences.putUInt(d.key, *(uint32_t *)field) > 0;
    case settings_store::FieldType::FLOAT:
        return preferences.putFloat(d.key, *(float *)field) > 0;
    case settings_store::FieldType::DOUBLE:
        return preferences.putDouble(d.key, *(double *)field) > 0;
    case settings_store::FieldType::BOOL:
        return preferences.putBool(d.key, *(bool *)field) > 0;
    }
    return true;
}

// Keys the LOAD walk skips -- both for reasons that only apply to loading;
// SAVE (see save_settings() below) has no exclusions at all and writes every
// row in settings_schema::fields() generically.
//
//   - "max_hop_text": its load-time default is a build-variant literal
//     (MC_SAFEBOOT vs not, see the two-line block below) -- both variants are
//     asserted numerically equal (command_functions.cpp's
//     static_assert(MAXHOP_TEXT_FALLBACK == MAX_HOP_TEXT_DEFAULT, ...)), but
//     kept as its own hand-written call rather than folded into the walk's
//     generic "missing key -> keep the field's current value" default, to
//     avoid this file depending on maxhop.h being reachable from both
//     branches of the #if at the top of this file.
//
// "node_msgid" USED to be a second entry here (it advanced via
// msgIdAfterLoad() right after the walk, so the walk itself had to skip it
// or re-reading it a second time from NVS would undo the advance). It is no
// longer a settings_schema row at all (D1-04 W3 step 4, operator decision
// 2026-09-13): the walk never sees it, and its own load/advance/write-back
// lives in counters_store.h's countersLoad(), called from init_flash()
// separately -- see that call site's comment.
bool isLoadSpecialCased(const char *key)
{
    return strcmp(key, "max_hop_text") == 0;
}

} // namespace

// Get LoRa parameter
// TM-32: Plausibilitaet der geladenen Radio-Parameter (Marker und Groesse
// prueft N-12, den Inhalt bisher niemand). Korrekturen werden geloggt.
#if !defined(MC_SAFEBOOT)
static void sanitize_log(const char *field, const char *oldv, const char *newv)
{
    mlog('W', "flash.fix why=string field=%s old=%s new=%s", field, oldv, newv);
}

// Returns true when this call actually changed something in
// `meshcom_settings` (a radio param or max_hop_text out of range and reset).
// init_flash() (below) uses this to decide whether it needs to call
// save_settings() at all -- see that call site's comment. D1-04 W3 step 4:
// this function used to also advance and report on the message-id
// high-water mark (msgid_counter.h); that responsibility, write-back
// included, now lives entirely in counters_store.h's countersLoad(), called
// separately by init_flash() -- a correction here and the counter's own
// advance are unrelated events and no longer need to share one return path.
bool sanitize_loaded_settings(void)
{
    RadioLimits lim = { TX_POWER_MIN, TX_POWER_MAX, 400.0f, 960.0f, 0, 0, max_country };
    RadioParams p = { meshcom_settings.node_power, meshcom_settings.node_freq, meshcom_settings.node_bw,
                      meshcom_settings.node_sf, meshcom_settings.node_cr, meshcom_settings.node_country };
    int fixed = sanitize_radio_params(p, lim, sanitize_log);
    if(fixed > 0)
    {
        meshcom_settings.node_power = p.power;
        meshcom_settings.node_freq = p.freq;
        meshcom_settings.node_bw = p.bw;
        meshcom_settings.node_sf = p.sf;
        meshcom_settings.node_cr = p.cr;
        meshcom_settings.node_country = p.country;
    }

    // CS-01: derselbe Plausibilitaetspfad fuer das persistente Hop-Limit
    if(sanitize_max_hop_text(meshcom_settings.max_hop_text, sanitize_log))
        fixed++;

    // SENS-05: the schema range 11..22 lets e.g. 15 through; --info/--persiststat must show 11 or 22 only
    if(sanitize_dht_type(meshcom_settings.node_dht_type, sanitize_log))
        fixed++;

    // TEMP-SWAP-01: NVS getInt does not clamp; only 0/1 are meaningful
    if(sanitize_temp_swap(meshcom_settings.node_temp_swap, sanitize_log))
        fixed++;

    // #1353: node_wifi_power is dBm 2..20; the old default 60 (0.25 dBm units) becomes 15
    if(sanitize_wifi_power(meshcom_settings.node_wifi_power, sanitize_log))
        fixed++;

    // Ping target must be a plain callsign (no group, special target, own call)
    if(sanitize_ping_target(meshcom_settings.node_pingcall, sizeof(meshcom_settings.node_pingcall), meshcom_settings.node_call, sanitize_log))
        fixed++;

    // Install schedule (src/fw_schedule.h): a corrupt delay / weekday / time goes back to its default. The printed
    // value and the computed one must agree; ESP32 has no decode() clamp like nRF52.
    fixed += fwSchedSanitize(meshcom_settings.node_audelay, meshcom_settings.node_auday, meshcom_settings.node_autime);

    // Production lock (docs/production-locked-settings.md): fixed values for the locked settings,
    // range repair for postime/ptime/ping*, node_autoupd 2 (auto) -> 1, mailbox announcement off.
    // Idempotent; INSTRUMENT builds keep the tuning values. Runs before the runtime flags are derived.
    {
        ProdLockClamps clamps;
        const int locked = prodLockNormalise(meshcom_settings, INSTRUMENT_ENABLED != 0, true, &clamps);
        prodLockLogClamps(clamps, [](const char *k, double o, double n) {
            char was[24], is[24];   // mlog() has no %g
            snprintf(was, sizeof(was), "%g", o);
            snprintf(is, sizeof(is), "%g", n);
            mlog('W', "flash.fix why=clamp field=%s old=%s new=%s", k, was, is);
        });
        if(locked > 0)
        {
            mlog('W', "flash.fix why=locked n=%d", locked);
            fixed += locked;
        }
    }

    // Akku-Maximalspannung muss ueber der Board-Leerspannung liegen (2S TBEAM_1W: nach
    // Wipe 4.2 V < 6.5 V -> BAT-01 meldet "kein Akku", Anzeige bleibt auf USB)
    #if defined(BAT_MIN_VOLTAGE) && defined(BAT_MAX_VOLTAGE)
    if(sanitize_max_voltage(meshcom_settings.node_maxv, BAT_MIN_VOLTAGE, BAT_MAX_VOLTAGE, sanitize_log))
        fixed++;
    #endif

    // TBEAM1W-UVLO-01: 0 or 1; anything else is a corrupt value -> the board default
    if(meshcom_settings.node_lowbattsleep != 0 && meshcom_settings.node_lowbattsleep != 1)
    {
        #if defined(BAT_UVLO_DEFAULT_ON)
        meshcom_settings.node_lowbattsleep = BAT_UVLO_DEFAULT_ON;
        #else
        meshcom_settings.node_lowbattsleep = 0;
        #endif
        fixed++;
    }

    // TD-23: backlight levels 1..16 (0 = panel off is never a stored level)
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
    if(sanitize_backlight_level(meshcom_settings.node_bl_day, BL_DAY_DEFAULT, "node_bl_day", sanitize_log))
        fixed++;
    if(sanitize_backlight_level(meshcom_settings.node_bl_night, BL_NIGHT_DEFAULT, "node_bl_night", sanitize_log))
        fixed++;
    // TD-THEME-01: 0 auto, 1 dark, 2 light; anything else is a corrupt value -> auto
    if(meshcom_settings.node_tdeck_theme > 2)
    {
        meshcom_settings.node_tdeck_theme = 0;
        fixed++;
    }
    // 0 S, 1 M, 2 L chat font; anything else is a corrupt value -> S
    if(meshcom_settings.node_tdeck_chatfont > 2)
    {
        meshcom_settings.node_tdeck_chatfont = 0;
        fixed++;
    }
    // Display mode: forced-night flag is 0 or 1
    if(meshcom_settings.node_bl_fnight > 1)
    {
        meshcom_settings.node_bl_fnight = 0;
        fixed++;
    }
    #endif

    #if !defined(NATIVE_BUILD)   // the repair rule is host-tested in test_pin_policy; the board context needs the variant macros
    // GPIO-01: a stored pin the policy forbids (flash, console, USB, radio, ...) goes back to 0 = board default,
    // like the nRF52 sanitizer. Strapping, claimed, unreviewed and input-only pins stay: working setups keep working.
    {
        struct PinRepair { const char *name; int *field; PinFunc fn; };
        PinRepair reps[] = {
            { "node_owgpio", &meshcom_settings.node_owgpio, PIN_FN_ONEWIRE },
            { "node_button_pin", &meshcom_settings.node_button_pin, PIN_FN_BUTTON },
            { "node_analog_pin", &meshcom_settings.node_analog_pin, PIN_FN_ANALOG },
            { "node_wind_pin", &meshcom_settings.node_wind_pin, PIN_FN_WIND },
            { "node_beep_pin", &meshcom_settings.node_beep_pin, PIN_FN_BUZZER },
            { "node_beep_led", &meshcom_settings.node_beep_led, PIN_FN_BEEPLED },
        };
        for(const PinRepair &r : reps)
        {
            const int was = *r.field;
            if(r.fn == PIN_FN_ANALOG && was >= 99) continue;   // 99 = unset
            if(r.fn == PIN_FN_BUTTON && was == 99) continue;   // 99 = no button
            // pinRepairLoaded() keeps the 0 = no default sentinel; pinBoardDefault() returns -1 for none (never store it)
            const int bd = pinBoardDefault(r.fn);
            const int now = pinRepairLoaded(pinBoardContext(r.fn), was, bd < 0 ? 0 : bd);
            if(now != was)
            {
                *r.field = now;
                mlog('W', "flash.fix field=gpio name=%s gpio=%d", r.name, was);
                fixed++;
            }
        }
    }
    #endif

    if(fixed > 0)
        mlog('W', "flash.fix why=range n=%d", fixed);

    // D1: "off" no longer exists; a stored 0 becomes notify (idempotent, no marker needed). A stored 2
    // (auto) was already mapped to 1 by prodLockNormalise() above: auto is never settable or importable.
    if(meshcom_settings.node_autoupd == 0)
    {
        meshcom_settings.node_autoupd = 1;
        mlog('I', "flash.fix field=autoupd old=0 new=1");
        return true;
    }

    return fixed > 0;
}

// ---------------------------------------------------------------------------
// D1-04 W3 step 4: counters_store.h's ESP32 backend. Contract is that
// header's own top comment -- read it first. Storage is a SEPARATE
// Preferences namespace ("Counters") through a SEPARATE static Preferences
// instance, deliberately never the global `preferences` object init_flash()/
// save_settings() use for "Credentials": sharing one handle across two
// unrelated call paths is exactly what bce95db5 got bitten by (a nested
// begin()/end() pair silently closing the handle a caller further up the
// stack was still using -- see g_flash_load_in_progress's comment above).
// Keeping the counter on its own handle makes that class of bug structurally
// unreachable here, not just guarded against.
static Preferences counters_preferences;

void countersLoad(void)
{
    if (!counters_preferences.begin("Counters", false))
        mlog('E', "flash.fail what=counters why=open");
    if (counters_preferences.isKey("node_msgid"))
    {
        meshcom_settings.node_msgid = counters_preferences.getInt("node_msgid", meshcom_settings.node_msgid);
    }
    else
    {
        // Upgrade path: nothing in "Counters" yet -- fall back to the legacy
        // location this value lived in before this cutover. Opened
        // read-only, on its own short-lived Preferences instance, and NOT
        // deleted afterwards: a downgrade back to a pre-cutover firmware
        // must still find it in "Credentials".
        counters_preferences.end();
        Preferences legacy;
        legacy.begin("Credentials", true);
        meshcom_settings.node_msgid = legacy.getInt("node_msgid", meshcom_settings.node_msgid);
        legacy.end();
        counters_preferences.begin("Counters", false);
    }

    // Message-id high-water mark (msgid_counter.h). The counter is no longer
    // persisted on every originated frame -- it reaches flash once per
    // kMsgIdPersistStep frames -- so the stored value can be up to one step
    // behind what the node actually used before it went down. Stepping past
    // that whole block here, and writing the result back BEFORE returning,
    // is what keeps an id from being handed out twice after an unclean
    // shutdown -- see msgid_counter.h's own top comment for why the
    // write-back is not optional.
    meshcom_settings.node_msgid = msgIdAfterLoad(meshcom_settings.node_msgid);
    // msgid_counter.h: the advanced block MUST reach flash before the first frame goes out. NVS can
    // be full or the namespace can fail to open; neither is silent any more (advisor finding 6).
    if (counters_preferences.putInt("node_msgid", meshcom_settings.node_msgid) == 0)
        mlog('E', "flash.fail what=counters why=write");
    counters_preferences.end();
}

bool countersSave(void)
{
    if (!counters_preferences.begin("Counters", false))
        return false;
    bool ok = counters_preferences.putInt("node_msgid", meshcom_settings.node_msgid) > 0;
    counters_preferences.end();
    return ok;
}

// RM-05 (#1189): remote-management high-water mark, key "rm_hwm" in the same "Counters" namespace
// (never cleared by clear_flash(), see below). Own short-lived handle: begin()/end() inside each
// call, so it cannot close the counters_preferences handle another path may hold open.
uint32_t rmHwmLoad(void)
{
    Preferences p;
    if (!p.begin("Counters", true))
        return 0;
    uint32_t v = p.getUInt("rm_hwm", 0);
    p.end();
    return v;
}

bool rmHwmSave(uint32_t hwm)
{
    Preferences p;
    if (!p.begin("Counters", false))
        return false;
    bool ok = p.putUInt("rm_hwm", hwm) > 0;
    p.end();
    return ok;
}

// RM-09: last counter this node SENT in an outgoing RM1 command (rmSendCommand), key "rm_snd".
uint32_t rmSndLoad(void)
{
    Preferences p;
    if (!p.begin("Counters", true))
        return 0;
    uint32_t v = p.getUInt("rm_snd", 0);
    p.end();
    return v;
}

bool rmSndSave(uint32_t ctr)
{
    Preferences p;
    if (!p.begin("Counters", false))
        return false;
    bool ok = p.putUInt("rm_snd", ctr) > 0;
    p.end();
    return ok;
}
#if !defined(NATIVE_BUILD)
#include <nvs.h> // nvs_get_stats(), RM-NVS-01

// RM GUI (contract C1, rm_nodes_store.h): the three known-node slots, ONE blob in its own namespace
// "RmNodes", key "nodes". Own short-lived handle per call (begin()/end() inside), like rmHwm above.
// The record carries magic, version, length and CRC, so a missing, short, long or damaged blob
// reads as "no saved nodes". The sequence (compare, write, read back) is rmNodesBlobSave() in the
// header; this class only supplies the two storage primitives.
//
// Native test builds (NATIVE_BUILD) compile the fail-closed fallback below instead: the fake
// Preferences in test/test_esp32_*/stubs has no getBytes()/putBytes()/getBytesLength(). The logic
// itself is covered by test/test_rm_nodes_store through the same templates.
namespace
{
struct RmNodesNvs
{
    size_t read(int, uint8_t *buf, size_t cap)
    {
        Preferences p;
        if (!p.begin("RmNodes", true))
            return 0;
        size_t len = p.getBytesLength("nodes");
        size_t got = 0;
        if (len > 0)
        {
            if (len > cap)
                len = cap; // anything longer than a record is invalid anyway
            got = p.getBytes("nodes", buf, len);
        }
        p.end();
        return got;
    }

    bool write(int, const uint8_t *buf, size_t len)
    {
        Preferences p;
        if (!p.begin("RmNodes", false))
        {
            mlog('E', "flash.fail what=rmnodes why=open");
            return false;
        }
        size_t wrote = p.putBytes("nodes", buf, len);
        p.end();
        if (wrote != len)
            mlog('E', "flash.fail what=rmnodes why=short wanted=%u written=%u", (unsigned)len, (unsigned)wrote);
        return wrote == len;
    }
};
} // namespace

bool rmNodesLoad(RmNodes &n)
{
    RmNodesNvs s;
    return rmNodesBlobLoad(s, n);
}

bool rmNodesSave(const RmNodes &n)
{
    RmNodesNvs s;
    return rmNodesBlobSave(s, n);
}

// RM-NVS-01: default NVS partition usage (nvs_get_stats), for --info and the RM "store" failure log.
bool nvsDiagRead(NvsDiagStats &out)
{
    nvs_stats_t st;
    if (nvs_get_stats(NULL, &st) != ESP_OK)
        return false;
    out.used = (uint32_t)st.used_entries;
    out.free = (uint32_t)st.free_entries;
    out.total = (uint32_t)st.total_entries;
    out.ns = (uint32_t)st.namespace_count;
    return true;
}
#else
bool rmNodesLoad(RmNodes &n)
{
    rmNodesScrub(n);
    return false;
}

bool rmNodesSave(const RmNodes &) { return false; }

bool nvsDiagRead(NvsDiagStats &) { return false; }
#endif // !NATIVE_BUILD
#endif // !MC_SAFEBOOT

// Forget the known nodes. Outside the MC_SAFEBOOT guard on purpose: clear_flash() calls it in
// every build that has clear_flash(). Only begin()/clear()/end(), which the native fakes model.
void rmNodesWipe(void)
{
    Preferences p;
    if (!p.begin("RmNodes", false))
        return;
    p.clear();
    p.end();
}

void init_flash(void)
{

    preferences.begin("Credentials", false);
    g_flash_load_in_progress = true;

    // -------------------------------------------------------------------
    // Pre-load defaults.
    //
    // settings_store::FieldDescriptor carries no "default value" field, only
    // a clamp range (settings_store.h) -- so the walk below treats a missing
    // NVS key the same way settings_store::decode() documents for the nRF52
    // keyed store: the field is left exactly as it already is in
    // `meshcom_settings` when the walk reaches it, and only overwritten when
    // the key is actually present. For most of the ~130 persisted fields
    // that is already correct with NO extra code: s_meshcom_settings' own
    // field initialiser (esp32_flash.h) already matches the literal 2nd-arg
    // default the old hand-written preferences.getX(key, literal) call used
    // for that field.
    //
    // The fields below do NOT match -- historically because every one of the
    // 132 old load call sites carried its OWN literal instead of relying on
    // the struct's default, and the two silently drifted apart over time
    // (e.g. node_maxv: struct default 4.24, old load default 4.200;
    // node_owgpio: struct default 36, old load default 0). Seeded here, once,
    // so a truly first-ever boot (empty NVS) lands on the exact value it did
    // before this refactor -- do NOT "fix" these to match the struct's own
    // compiled default in esp32_flash.h instead: that header value was never
    // what a device actually booted with, only what the walk's generic
    // fallback rule would use if left unseeded.
    meshcom_settings.node_call[0] = '\0';
    meshcom_settings.node_short[0] = '\0';
    meshcom_settings.node_lat_c = 'N';
    meshcom_settings.node_lon_c = 'E';
    snprintf(meshcom_settings.node_ossid, sizeof(meshcom_settings.node_ossid), "none");
    snprintf(meshcom_settings.node_opwd, sizeof(meshcom_settings.node_opwd), "none");
    snprintf(meshcom_settings.node_extern, sizeof(meshcom_settings.node_extern), "none");
    meshcom_settings.node_maxv = 4.200f;
    // -20 == CFG_POWER_NOT_SET (config_json.h): "no TX power stored yet",
    // deliberately outside TX_POWER_MIN..MAX on several boards so
    // sanitize_loaded_settings() (below) can tell "never configured" apart
    // from a legitimately stored value.
    meshcom_settings.node_power = -20;
    meshcom_settings.node_owgpio = 0;
    meshcom_settings.node_utcoff = 1.0f;
    meshcom_settings.node_preamplebits = 8;   // RF-EU-RETIRE-01: 8, not 32 (DEFAULT_PREAMPLE_LENGTH; the header is not in every native env)
    snprintf(meshcom_settings.node_ssid, sizeof(meshcom_settings.node_ssid), "none");
    snprintf(meshcom_settings.node_pwd, sizeof(meshcom_settings.node_pwd), "none");
    snprintf(meshcom_settings.node_parm, sizeof(meshcom_settings.node_parm), "none");
    snprintf(meshcom_settings.node_unit, sizeof(meshcom_settings.node_unit), "none");
    snprintf(meshcom_settings.node_format, sizeof(meshcom_settings.node_format), "none");
    snprintf(meshcom_settings.node_eqns, sizeof(meshcom_settings.node_eqns), "none");
    snprintf(meshcom_settings.node_values, sizeof(meshcom_settings.node_values), "none");
    snprintf(meshcom_settings.node_lora_call, sizeof(meshcom_settings.node_lora_call), "none");
    snprintf(meshcom_settings.node_gwsrv, sizeof(meshcom_settings.node_gwsrv), "OE");
    // Network mode (node_honly = node_hamnet_only): the factory default is 2 = auto (own 44.x
    // address -> Hamnet, else Internet), but ONLY for a node with no stored settings at all
    // (fresh flash, or after clear_flash()). An installed node that lacks the key (older firmware,
    // never saved) has node_call stored and keeps the struct value 0 = unset/legacy, so an OTA
    // never changes its behaviour. Not a struct initialiser on purpose: the initialiser also
    // applies to every node that loads without the key. docs/gw-servers-unification.md section 4.
    if (!preferences.isKey("node_honly") && !preferences.isKey("node_call"))
        meshcom_settings.node_hamnet_only = 2;
    meshcom_settings.node_fversion = 0;
    // TBEAM1W-UVLO-01: low-battery deep sleep. Off in shared code, on where the variant sets BAT_UVLO_DEFAULT_ON
    // (T-Beam 1W). A node that stored the key keeps its own choice (the walk below only overwrites found keys).
    #if defined(BAT_UVLO_DEFAULT_ON)
    meshcom_settings.node_lowbattsleep = BAT_UVLO_DEFAULT_ON;
    #else
    meshcom_settings.node_lowbattsleep = 0;
    #endif
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
    meshcom_settings.node_kbl_sync = false;
    #endif

    // Explicit, non-generic load -- see isLoadSpecialCased()'s comment for
    // why this key is not part of the walk below.
    #if defined(MC_SAFEBOOT)
    meshcom_settings.max_hop_text = preferences.getInt("max_hop_text", MAXHOP_TEXT_FALLBACK);
    #else
    meshcom_settings.max_hop_text = preferences.getInt("max_hop_text", MAX_HOP_TEXT_DEFAULT);
    #endif

    // The walk: every remaining row of settings_schema::fields() -- CFG_FIELD_LIST
    // + CFG_FIELD_LIST_PLATFORM's ESP32 branch + SETTINGS_PERSIST_ONLY_LIST[_PLATFORM]
    // -- loaded generically, T-Deck-only rows included (the schema only
    // contains those on a T-Deck build; see settings_schema.h).
    for (size_t i = 0; i < settings_schema::fieldCount(); i++)
    {
        const settings_store::FieldDescriptor &d = settings_schema::fields()[i];
        if (isLoadSpecialCased(d.key))
            continue;
        loadFieldFromPreferences(d, &meshcom_settings);
    }

    // ALT-QNH wave 6: a stored 0 meant "unset" before this firmware; it becomes ALT_UNSET exactly once. The marker
    // is the NVS key "alt_mig" (Credentials namespace, outside settings_schema, so no schema row and no layout
    // change). Only READ here; the writes happen after this handle is closed: node_alt through the conditional
    // save_settings() below, the marker last (a crash in between just repeats the migration for a value that is
    // already -1). A missing marker also covers a factory-fresh NVS (struct default 0 -> -1). Runs before
    // anything reads node_alt.
    #if !defined(MC_SAFEBOOT)
    const bool alt_mig_pending = !preferences.getBool("alt_mig", false);
    bool alt_changed = false;
    if (alt_mig_pending)
    {
        const int migrated = altMigrateLegacyZero(meshcom_settings.node_alt, false);
        alt_changed = (migrated != meshcom_settings.node_alt);
        meshcom_settings.node_alt = migrated;
    }
    #endif

    // TM-32 (upstream #661/#57): Radio-Parameter auf Plausibilitaet pruefen,
    // bevor sie in radio.setOutputPower() & Co. landen. Sentinels bleiben.
    // Called at exactly this point (radio params and max_hop_text already
    // loaded; nothing else has been reached yet by anything OUTSIDE this
    // function) -- same relative position this call has held since TM-32
    // landed it. `settings_corrected` records whether it actually changed
    // anything, for the conditional save_settings() call below.
    #if !defined(MC_SAFEBOOT)
    bool settings_corrected = sanitize_loaded_settings();
    #endif

    g_flash_load_in_progress = false;
    preferences.end();

    // save_settings() runs here -- after the walk above has finished and
    // after this function's own preferences.end(), never from inside
    // sanitize_loaded_settings() itself, where an earlier commit this same
    // day (bce95db5, "W3: node_msgid reaches flash once per 100 frames") had
    // put an equivalent call. Found while wiring this walk, not by that
    // commit's own testing: calling save_settings() before every field had
    // been loaded persists a HALF-loaded struct, so every field not yet
    // reached at that point gets clobbered in NVS with whatever
    // s_meshcom_settings' compiled default (or this function's own pre-load
    // seed above) happened to still hold. Worse, save_settings() opens its
    // OWN preferences.begin()/end() pair (Preferences::begin() is a
    // documented no-op re-entering an already-open handle, harmless) -- but
    // its preferences.end() is UNCONDITIONAL once the handle is open
    // (Preferences.cpp), so it closes the handle THIS function is still
    // using. Every following preferences.getX() call in this function (there
    // would have been ~70 of them, everything from node_track_freq onward in
    // the old hand-written order) would then see Preferences::_started ==
    // false and silently return its own literal default argument, NEVER
    // reading NVS again for the rest of this boot -- indistinguishable, from
    // the node's point of view, from every one of those settings resetting
    // to factory default on every single reboot. Neither half of this (the
    // clobber, or the closed-handle short-circuit) is specific to the schema
    // walk above; both apply identically to the original hand-written call
    // list. This is a separate, independent defect from the one docs/...
    // already describes as "the boot-2 settings loss was newlib-nano's
    // printf, not a schema gap" -- flagged for its own follow-up, not fixed
    // further than moving this one call site back out of the load path.
    //
    // Unlike the original one-write-per-boot shape, this call is now
    // CONDITIONAL on sanitize_loaded_settings() having actually corrected
    // something: with node_msgid no longer a settings_schema row (D1-04 W3
    // step 4), nothing else in this struct changes on an ordinary boot, so
    // an unconditional write here would just re-persist byte-identical data
    // every single time. The message-id write-back guarantee that used to
    // ride along with this call (bce95db5) is now countersLoad()'s own job,
    // called separately below, through its own Preferences handle -- see
    // that function's comment for why it is safe to call only after this
    // preferences.end() and does not need save_settings() at all.
    #if !defined(MC_SAFEBOOT)
    if (settings_corrected || alt_changed)
        save_settings();

    if (alt_mig_pending)
    {
        preferences.begin("Credentials", false);
        preferences.putBool("alt_mig", true);
        preferences.end();
    }

    countersLoad();
    #endif
}

void clear_flash(void)
{
    // DECISION (W3c, advisor finding 4): only "Credentials" is cleared. The "Counters" namespace
    // (node_msgid, counters_store.h) survives a settings reset on purpose -- a reset is not a reason
    // to replay message ids into every neighbour's dedup ring.
    preferences.begin("Credentials", false);


    preferences.freeEntries();

    preferences.clear();

    mlog('W', "flash.clear n=%u", (unsigned)preferences.freeEntries());
    preferences.end();

    // RM GUI: the saved known nodes are credentials (derived RM keys), not counters, so a factory
    // reset and a FLASH_STRUCT_VERSION bump (esp32_main.cpp) forget them together with node_passwd.
    rmNodesWipe();
}

#if !defined(MC_SAFEBOOT)
static void clearNamespace(const char *name)
{
    Preferences p;
    if (!p.begin(name, false))
        return;
    p.clear();
    p.end();
}

// The boot-time settings clear. operatorClean (--cleanflash) is the factory state: the separate stores
// go first and the settings, which hold the request flag, last: a power cut before that repeats the wipe.
// The "Counters" store stays in every case. Without the flag (settings layout change, first boot) only
// the settings are cleared and the RAM values survive.
void flashClearOnBoot(bool operatorClean)
{
    if (operatorClean)
    {
        clearNamespace("nimble_bond"); // BLE bonds; runs before NimBLE reads them
        clearNamespace("tdmap");       // T-Deck stored map view
        clearNamespace("nvs.net80211"); // WiFi credentials the IDF kept for older firmware
        blockListClear();
        rmNodesWipe();
    }
    clear_flash();
    if (operatorClean)
    {
        // in place: no second settings struct on the setup stack
        new (&meshcom_settings) s_meshcom_settings();
        init_flash();
    }
    // TZ-01 (D2): only a fresh or cleared ESP32 node gets the CET/CEST rule. Not in init_flash(): its
    // defaults run on every boot, so an updated node without the NVS key "node_tz" would get it too.
    // After init_flash(); the caller's save_settings() writes it.
    snprintf(meshcom_settings.node_tz, sizeof(meshcom_settings.node_tz), "%s", "CET-1CEST,M3.5.0,M10.5.0/3");
}
#endif

void save_settings(void)
{
    if (g_flash_load_in_progress)
    {
        // D1-04 W3 Task 2 guard: refuse rather than corrupt. See the
        // g_flash_load_in_progress comment above init_flash() for what this
        // is standing in for.
        mlog('E', "flash.fail what=settings why=busy");
        return;
    }

    if (!preferences.begin("Credentials", false))
    {
        // LIVE-04 (D3): always-on, one line per failed save; callers ignore the void
        mlog('E', "flash.fail what=settings why=nvs_open");
        return;
    }

    unsigned write_failures = 0;
    for (size_t i = 0; i < settings_schema::fieldCount(); i++)
    {
        if (!saveFieldToPreferences(settings_schema::fields()[i], &meshcom_settings))
            write_failures++;
    }
    if (write_failures)
        mlog('E', "flash.fail what=settings why=nvs_write n=%u", write_failures);

    //printfdeb("[INIT]...FLASH #entries %i after write\n", (int)preferences.freeEntries());
    preferences.end();

    //Test only Serial.println("flash save...");
}

// ALT-QNH wave 6: persists only the altitude key (the GPS altitude store, altStoreDue(), gps_functions.cpp).
void save_node_alt(void)
{
    if (g_flash_load_in_progress)
    {
        mlog('E', "flash.fail what=node_alt why=busy");
        return;
    }

    preferences.begin("Credentials", false);
    preferences.putInt("node_alt", meshcom_settings.node_alt);
    preferences.end();
}

// Saves only the position (node_lat/lon and the hemisphere letters). The altitude is NOT written here: node_alt
// is the stored altitude (typed or altStoreDue()), never the live GPS value (ALT-QNH wave 6).
void save_position(void)
{
    if (g_flash_load_in_progress)
    {
        // same D1-04 W3 guard as save_settings(): begin() on the open load
        // handle would fail and end() would close it mid-walk
        mlog('E', "flash.fail what=position why=busy");
        return;
    }

    preferences.begin("Credentials", false);

    preferences.putDouble("node_lat", meshcom_settings.node_lat);
    preferences.putDouble("node_lon", meshcom_settings.node_lon);

    preferences.putChar("node_lat_c", meshcom_settings.node_lat_c);
    preferences.putChar("node_lon_c", meshcom_settings.node_lon_c);

    preferences.end();
}
