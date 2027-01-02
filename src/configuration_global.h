// Kein Include-Guard bis 2026-09-16: jede Uebersetzungseinheit, die diesen
// Header zweimal sah, brach mit "redefinition of 'isNodeUnconfigured'" ab.
// Sichtbar wurde das nur in env:esp32-external-radio, weil dort zwei Pfade
// ihn einziehen; die uebrigen Envs kamen mit genau einem Include davon.
#pragma once

// CONFIG_IDF_TARGET_* below come from sdkconfig. Without this include the header picks the
// classic-ESP32 branch on an S3 whenever it is reached before <Arduino.h>.
// Native test envs define ESP32 too but have no sdkconfig.h.
#if defined(ESP32) && __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

#define SOURCE_VERSION "4.42"
#define SOURCE_VERSION_SUB "a"
#define SOURCE_VERSION_WEB_SUB "a"

// BOOT-01: product title on every boot screen, TFT splash and the web logo.
// Was a hard-coded "MeshCom 4.41" in nine places and drifted from the 4.41
// firmware. MESHCOM_VERSION_SHORT must stay the prefix of SOURCE_VERSION
// (checked below), so bumping SOURCE_VERSION to 4.50 without it fails the build.
#define MESHCOM_VERSION_SHORT "4.42"
#define MESHCOM_TITLE "MeshCom " MESHCOM_VERSION_SHORT
#ifdef __cplusplus
constexpr bool meshcomVersionPrefixOk(const char *s, const char *p)
{
    return *p == '\0' ? true : (*s == *p && meshcomVersionPrefixOk(s + 1, p + 1));
}
static_assert(meshcomVersionPrefixOk(SOURCE_VERSION, MESHCOM_VERSION_SHORT),
              "BOOT-01: MESHCOM_VERSION_SHORT must be the prefix of SOURCE_VERSION");
#endif

// Werkseinstellung des Rufzeichens und der zugehoerige "Node ist noch nicht
// konfiguriert"-Test. Beides stand bisher als Literal an fuenf Stellen in drei
// Images (esp32_main, nrf52_main, safeboot) und wurde dort unterschiedlich
// geprueft -- safeboot testete vier Formen, die Mains drei, und der Default wurde
// an einer weiteren Stelle erneut als Literal hingeschrieben. Aendert sich die
// Werkseinstellung, muss das genau einmal hier passieren. ALT-34.
#define DEFAULT_CALL "XX0XXX-00"
#define DEFAULT_CALL_PREFIX "XX0XXX"

// node_sset, den ein T-Beam (MODUL_FW_TBEAM) beim ersten Start mit
// Werkseinstellungen (node_sset == 0x0004) erhaelt: bDisplayVolt 0x0001,
// bPosDisplay 0x0004, bButtonCheck 0x0010, bGPSON 0x0040. TRK-03: von V4.21
// bis 4.40a.10.23 stand hier 0x0035 -- 0x0020 ist bDisplayTrack, nicht bGPSON;
// ein frisch geflashter T-Beam startete mit Track an und GPS aus. bDisplayVolt
// war 2023 vermutlich ebenso unbeabsichtigt, bleibt aber, damit sich fuer
// T-Beams ausser Track/GPS nichts aendert.
#define TBEAM_FIRST_BOOT_SSET 0x0055

// true, wenn das Rufzeichen noch die Werkseinstellung ist (oder leer/"none").
// Der 6-Zeichen-Praefixtest deckt "XX0XXX-00" mit ab -- die vier Formen, die
// safeboot einzeln geprueft hat, sind damit vollstaendig abgedeckt.
#ifdef __cplusplus
inline bool isNodeUnconfigured(const char *call)
{
    if (call == nullptr || call[0] == 0x00)
        return true;
    if (__builtin_memcmp(call, DEFAULT_CALL_PREFIX, 6) == 0)
        return true;
    if (__builtin_memcmp(call, "none", 4) == 0)
        return true;
    return false;
}

// RX-01/TX-01 (BACKLOG 3.8k): same "factory default" test as
// isNodeUnconfigured() above, applied to a FRAME's source callsign instead
// of this node's own. Prefix-only compare (first 6 bytes), so it matches
// regardless of any "-SSID" suffix -- "XX0XXX-00", "XX0XXX-1" etc. all
// match, same as isNodeUnconfigured() does for meshcom_settings.node_call.
//
// Not a straight call-through to isNodeUnconfigured(): that helper's
// memcmp() reads a fixed 6 (or 4) bytes unconditionally, which is safe for
// meshcom_settings.node_call (a fixed 10-byte buffer, its only caller) but
// not for an arbitrary decoded frame's source call
// (aprsmsg.msg_source_call.c_str()), which is not guaranteed to be that
// long. strlen()-bound the compares first so a short/corrupt source call
// cannot read past its own terminator.
inline bool isUnconfiguredCall(const char *call)
{
    if (call == nullptr || call[0] == 0x00)
        return true;
    unsigned long clen = __builtin_strlen(call);
    if (clen >= 6 && __builtin_memcmp(call, DEFAULT_CALL_PREFIX, 6) == 0)
        return true;
    if (clen == 4 && __builtin_memcmp(call, "none", 4) == 0)
        return true;
    return false;
}

// DHCP-Option 12 (Host Name) aus dem Rufzeichen. Der arduino-esp32-Core setzt
// sonst selbst einen Namen aus CONFIG_IDF_TARGET und den letzten drei MAC-Bytes
// ("esp32-DBE6E4"), der im Lease-Verzeichnis nichts aussagt.
//
// Quelle ist bewusst node_call und nicht cBLEName: beide mDNS-Responder benennen
// den Knoten bereits danach (web_functions.cpp MDNS.begin, safeboot/main.cpp
// startMDNS), der Knoten hat damit EINEN Namen statt zweier. Die SSID ist im
// Rufzeichen enthalten ("DK5EN-93"), also im Netz so eindeutig wie dieses selbst.
//
// Rueckgabe false => setHostname() gar nicht erst rufen, der Core-Default bleibt
// stehen. Ein halbgares "XX0XXX-0" geht damit nie ins Netz hinaus.
//
// isUnconfiguredCall() statt isNodeUnconfigured(): dessen memcmp() liest feste
// 6 bzw. 4 Byte und ist nur fuer meshcom_settings.node_call sicher, nicht fuer
// eine beliebige Zeichenkette. Siehe die Begruendung am Helfer selbst.
inline bool makeDhcpHostname(char *out, unsigned long n, const char *call)
{
    if (out == nullptr || n < 2 || isUnconfiguredCall(call))
        return false;

    unsigned long o = 0;
    for (unsigned long i = 0; call[i] != 0 && o < n - 1; i++)
    {
        char c = call[i];
        bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') ||
                  (c >= 'a' && c <= 'z') || c == '-';
        out[o++] = ok ? c : '-';   // checkRegexCall() filtert vorher, das hier ist die Rueckfallebene
    }

    while (o > 0 && out[o - 1] == '-')   // RFC 1123: ein Label endet alphanumerisch
        o--;

    out[o] = 0;
    return o > 0;
}
#endif

// ---------------------------------------------------------------------------
// Settings-Persistenz: Build-Kennung und Layout-Generation sind ZWEI Dinge
//
// FLASH_VERSION ist die Build-/Release-Kennung. Sie wird pro Release
// hochgezogen, wird in --info angezeigt und ist rein informativ.
//
// FLASH_STRUCT_VERSION benennt die Generation des Settings-Layouts, also den
// Aufbau von struct s_meshcom_settings. Sie wird NUR hochgezogen, wenn sich
// dieses Layout tatsaechlich aendert -- Feld hinzugefuegt, entfernt, Typ oder
// Reihenfolge geaendert.
//
// Nur FLASH_STRUCT_VERSION entscheidet ueber clear_flash(). Vorher wurde
// FLASH_VERSION verglichen: damit hat JEDES Release mit neuem Datum die
// Konfiguration jedes aktualisierenden Knotens geloescht -- Rufzeichen, WLAN,
// Sensoren --, auch wenn sich am Layout nichts geaendert hatte. Genau das ist
// beim Sprung 20260724 -> 20260821 passiert: dieser Commit hat esp32_flash.h
// nicht angefasst, die Einstellungen aller Knoten aber trotzdem verworfen.
//
// FLASH_VERSION 20260928 ist der Release-Stempel von v4.35t.09.28-neo
// (PN-Wiederholung mit XOR-msg_id, --dmretry entfernt) und von
// v4.35u.09.28-neo (Versionsbuchstabe u wie upstream 4.35u; die beiden
// unterscheidet nur der Buchstabe im Versionsfeld; davor 20260927 fuer
// v4.35t.09.27-neo, 20260912 fuer v4.35t.09.12.2 und die neo-Builds bis
// v4.35t.09.26-neo) --
// rein informativ, loest kein clear_flash() aus.
//
// FLASH_STRUCT_VERSION bleibt 20260724: letzte echte Layout-Aenderung war
// 6e7c012a (2026-07-24), node_pingmax, node_pingcount und node_pingduration
// kamen hinzu. Alles seither (auch die neuen Features wie max_hop_text) nutzt
// auf ESP32 eigene NVS-Keys bzw. freie Bits bestehender Felder und aendert
// das Struct-Layout nicht.
#define FLASH_VERSION 20260929
#define FLASH_STRUCT_VERSION 20260724

// Bestandsschutz. Diese Staende tragen dasselbe Layout wie
// FLASH_STRUCT_VERSION, haben aber wegen der alten Semantik noch ihr
// Build-Datum in node_fversion stehen. Sie duerfen nicht zurueckgesetzt
// werden, nur weil sich die Bedeutung des Feldes geaendert hat.
//
// Die Liste waechst NICHT weiter: ab dieser Version speichert der Knoten
// FLASH_STRUCT_VERSION in node_fversion, nicht mehr das Datum.
#define FLASH_STRUCT_LEGACY_COUNT 1
static const int FLASH_STRUCT_LEGACY[FLASH_STRUCT_LEGACY_COUNT] = { 20260821 };

/// @return true, wenn der gespeicherte Wert dasselbe Settings-Layout meint
///         wie dieser Build -- dann darf NICHT geloescht werden.
static inline bool flashLayoutCompatible(int stored)
{
    if (stored == FLASH_STRUCT_VERSION)
        return true;

    for (int i = 0; i < FLASH_STRUCT_LEGACY_COUNT; i++)
    {
        if (stored == FLASH_STRUCT_LEGACY[i])
            return true;
    }

    return false;
}

//Hardware Types
#define TLORA_V2 1
#define TLORA_V1 2
#define TLORA_V2_1_1p6 3
#define TBEAM 4
#define TBEAM_1268 5
#define TBEAM_0p7 6
#define T_ECHO 7
#define T_DECK 8
#define RAK4631 9
#define HELTEC_V2_1 10
#define HELTEC_V1 11
#define TBEAM_AXP2101 12
#define EBYTE_E22 39
#define T5_EPAPER 40
#define HELTEC_TRACKER 41
#define HELTEC_STICK_V3 42
#define HELTEC_V3 43
#define HELTEC_E290 44
#define TBEAM_1262 45
#define T_DECK_PLUS 46
#define TBEAM_SUPREME 47
#define ESP32_S3_EBYTE_E22 48
#define TLORA_PAGER 49
#define T_DECK_PRO 50
#define TBEAM_1W 51
#define HELTEC_V4 52
#define T_ETH_ELITE_1262 53
#define HELTEC_T114 54
#define T3_S3_V13 55
#define T_CONNECT_PRO 56
#define HELTEC_WIRELESS_PAPER 57
#define HELTEC_E213 58
#define ESP32_LORAPRS_E22 59
#define ESP32_LORAPRS_RA01 60
#define T_WATCH_S3 61
#define FAKETEC_V4_HW 62        // FakeTec v4 (nRF52840 + HT-RA62), PR #1351
#define EBYTE_EORA_S3_HW 63     // Ebyte EoRa-S3-400TB (ESP32-S3 + SX1268), issue #1387
#define KFR_LR2012_V1_HW 64     // KFR-LR2012-V1 (Semtech LR2012 board, in development)
#define DJ0CHE_SOFTNODE_HW 65   // DJ0CHE-SoftNode (MeshCom as a program, no board)
#define DK5EN_SOFTNODE_HW 66    // DK5EN-SoftNode (MeshCom as a program, no board)

// Boards mit dem 2.13"-E-Ink-Panel (E0213A367/SSD1680) UND dem gemeinsamen WP-Display-Pfad:
// Wireless Paper + Vision Master E213. Beide nutzen identisches Layout, fette 9pt-Schrift,
// wpApplyLayout/wpRefreshClock, Browse usw. -> der Display-Code prueft WP_DISP statt nur
// BOARD_WIRELESS_PAPER. (Battery/Pins/USB bleiben board-spezifisch ueber BOARD_E213/-config.)
#if defined(BOARD_WIRELESS_PAPER) || defined(BOARD_E213)
#define WP_DISP
#endif

// GRD-01 -- EINE Stelle beantwortet "treibt dieses Board ein U8g2-OLED?".
//
// Dieselbe Aussage stand bis 2026-09-16 in SECHS handgeschriebenen Fassungen in
// drei Dateien: dreimal wortgleich in loop_functions.cpp (:364, :821, :1346),
// je einmal kuerzer in esp32_functions.cpp und nrf52_functions.cpp (dort fehlen
// die Boards, die es auf der jeweiligen Plattform ohnehin nicht geben kann --
// gleichbedeutend, aber anders geschrieben), und einmal als andersfoermige
// #if/#elif-Kaskade in sendPosition(), deren #else-Zweig u8g2 benutzt.
//
// Diese Kaskade war die, die auseinandergelaufen ist: BOARD_T5_EPAPER stand
// nicht darin, und der allererste Build dieser Umgebung starb mit
// "'u8g2' was not declared in this scope". Gemerkt hat es niemand, weil
// env:t5_epaper mangels configuration.h noch nie uebersetzt hatte.
//
// Wer ein Board ohne OLED hinzufuegt, aendert ab jetzt DIESE Zeile und sonst
// keine. Muster wie WP_DISP daneben.
#if !defined(BOARD_E290) && !defined(WP_DISP) && !defined(BOARD_E213) && \
    !defined(BOARD_TRACKER) && !defined(BOARD_HELTEC_T114) && \
    !defined(BOARD_T_ECHO) && !defined(BOARD_T_DECK) && \
    !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_T5_EPAPER) && \
    !defined(BOARD_T_DECK_PRO) && !defined(BOARD_T_CONNECT_PRO)
#define MC_HAS_U8G2 1
#else
#define MC_HAS_U8G2 0
#endif

// Send-state page after an own text (tx_status_page.h): the u8g2 OLED boards. A variant may set it to 0.
#ifndef HAS_TX_STATUS_PAGE
#define HAS_TX_STATUS_PAGE MC_HAS_U8G2
#endif

// RF-EU-RETIRE-01 (2026-12-02): 8 symbols everywhere, like EU8. The 32-symbol
// preamble of the retired EU profile does not come back; this also covers MAN
// and the default row of countryProfile().
#define DEFAULT_PREAMPLE_LENGTH 8

// R3-11/D2-09 -- EIN Schalter fuer die Feld-Diagnose.
//
// Vorher gab es zwei voneinander unabhaengige Knoepfe, und das war doppelte
// POLITIK, nicht doppelter Code:
//
//   MC_CAPTURE          default 1, per -D MC_CAPTURE=0 nur auf E22_XML aus
//   INSTRUMENT_ENABLED  default 0, von KEINER einzigen Umgebung auf 1 gesetzt
//
// Die beiden sehen austauschbar aus, sind es aber nicht. INSTRUMENT_ENABLED
// baut eine MESS-Firmware fuer die Bench (src/instrument.h) und ist ueberall
// aus; MC_CAPTURE schaltet Diagnose, die im Feld gebraucht wird, und ist
// ueberall an. Sie zusammenzulegen, indem man MC_CAPTURE hinter
// INSTRUMENT_ENABLED haengt, haette --txcapture und die vier --spec*-Kommandos
// aus JEDEM ausgelieferten Image entfernt -- genau INS-01 und INS-04 noch
// einmal, diesmal mit Absicht. Betreiberentscheidung 2026-09-16: ein Schalter,
// Vorgabe AN.
//
// MC_DIAG deckt jetzt beides ab, was vorher an zwei Namen hing: den
// TX/RX-Mitschnittring (vormals MC_CAPTURE) und die vier
// Spektrum-Parameterkommandos. INSTRUMENT_ENABLED bleibt, was es ist -- die
// getrennte Opt-in-Messfirmware, kein Feld-Diagnoseschalter.
//
// Wer das abschaltet, verliert: --txcapture on/off, --specstart, --specend,
// --specstep, --specsamples. Nach jeder Aenderung an diesem Makro gehoert ein
// String-Scan der gebauten Images dazu (siehe BACKLOG INS-01).
#ifndef MC_DIAG
#define MC_DIAG 1
#endif

// Meshcom Params
#define LONGNAME_MAXLEN 20 // maximum length of the longname
#define TX_ENABLE 1        // switch to en/disable LoRa TX
#define MAX_CAD_WAIT 10    // maximum retries on channel free detection when we want to TX lora
#define MAX_CALL_LEN 20     // max length of Callsign

// UDP
#define UDP_PORT 1990                      // Set the server port.
#define LOCAL_PORT UDP_PORT                // Set the local port we are listening to.
#define EXTERN_PORT 1799                   // Set the external server port.
#define EXTERN_RAW_PORT 1798
#define KISS_TCP_PORT 8001                 // KISS-over-TCP interface (ESP32, opt-out -D DISABLE_KISS_TCP)
                                          // node_sset4: 0x0010 enable, 0x0020 allow-TX, 0x0040 RxMeta, 0x0080 require-auth
#define UDP_TX_BUF_SIZE 255                // BUffer size of outgoing buffer
#define UDP_CONF_BUFF_SIZE UDP_TX_BUF_SIZE // Buffer to hold incoming config messages
//#define SEE_ALL_PACKETS 0                  // switch to filter multiple receives of same packets from neighbours rebroadcasted
#define UDP_MSG_INDICATOR_LEN 4            // the first n bytes to recognize which incoming message we have (GATE, CONF)
#define HEARTBEAT_INTERVAL 30              // HB interval in seconds
#define POSINFO_INTERVAL 30 * 60           // POSINFO interval in minutes default 30 minutes
#define HEYINFO_INTERVAL 15 * 60           // HEYINFO interval in minutes default 15 minutes
#define TELEMETRY_INTERVAL 30 * 60         // TELEMETRY interval in minutes default 30 minutes
#define PING_INTERVAL 60                   // PING interval in seconds default 60 seconds
#define PING_MAX 5                         // Maximum number of PING attempts
#define GPS_REFRESH_INTERVAL 3             // GPS Refresh in seconds
#define TEMPHUM_INTERVAL 3000              // TEMPHUM interval in milliseconds
#define DRUCK_INTERVAL 3000                // DRUCK interval in milliseconds
#define ALIVEBLINK_INTERVAL 3000           // ALIVEBLINK interval in milliseconds
#define ALIVERESET_INTERVAL 2 * 10 * 30    // 1/2 Stunde
#define BLEBLINK_INTERVAL 3000             // BLEBLINK interval in milliseconds

// Auf diesen Boards muss der I2C-Bus vor einem Sensorzugriff neu aufgesetzt
// werden (Wire.end() + Wire.begin()), sonst haengt der Bus. Die Bedingung stand
// bisher an neun Stellen in vier Sensordateien einzeln -- und war bereits
// auseinandergelaufen: bmx280.cpp fragte an zwei Stellen nur BOARD_TBEAM_V3 ab
// und liess BOARD_E22_S3 aus. Einmal zentral definiert, damit das nicht wieder
// driften kann. DRY-25.
#if defined(BOARD_TBEAM_V3) || defined(BOARD_E22_S3)
#define MC_I2C_NEEDS_BUS_RESET 1
#else
#define MC_I2C_NEEDS_BUS_RESET 0
#endif

// Eine Speicherklasse pro Zweig. Jeder Zweig MUSS alle sechs Konstanten und seine NBR_FAMILY_*-Marke setzen --
// wer eine vergisst, bekommt keinen stillen Fehlwert, sondern einen Compile-Fehler,
// weil die Konstanten Array-Groessen sind. ALT-33.
#if defined(ENABLE_XML) || defined(ENABLE_SBUFFER)
// ENABLE_XML und ENABLE_SBUFFER hatten bis 2026-08-18 zwei byte-identische Zweige
// nebeneinander; zusammengelegt, damit sie nicht auseinanderlaufen koennen.
#define MAX_RING 20                        // max count of messages in ringbuffer
#define MAX_DEDUP_RING 60                  // dedup ring for received msg_ids (separate from TX ring)
#define MAX_LOG 20                         // max count of messages in ringbuffer
#define RING_BYTES_PHONE 2048              // Byte-Ring BLE-Daten zum Telefon (war 20 x 260 Schlitze)
#define RING_BYTES_PHONECOM 3072           // Byte-Ring BLE-Kommandos: muss den GANZEN Config-Burst fassen
#define RING_BYTES_UDP 2048                // Byte-Ring UDP-Ausgang (war 20 x 256)
#define UDP_HOLD_BYTES 1024                // text-message hold for a server outage (src/udp_hold.h), heap on the first gateway pass (udpHoldEnsure), about 10 frames
#define NBR_FAMILY_CLASSIC                 // MeshCom-5-Topologie: E22_XML zaehlt zur klassischen Familie (64 Zeilen), docs/meshcom5-topologie 4.2
#elif defined(CONFIG_IDF_TARGET_ESP32S3) || defined(BOARD_RAK4630)
// ESP32-S3 (320 KB SRAM) and nRF52840 (256 KB RAM) — full buffer sizes
// Store node role (docs/dm-stage3-wave-plan-20260914.md): only boards with
// the full buffer set host a mailbox. Classic ESP32 (~6.6 kB headroom) is
// sender/receiver only; nothing of msgstore is compiled there.
#define ENABLE_MSGSTORE 1
#define MAX_RING 20                        // max count of messages in ringbuffer
#define MAX_DEDUP_RING 100                 // dedup ring for received msg_ids (was 60, wraparounds observed)
#define MAX_LOG 10                         // max count of messages in LOG-ringbuffer (ram_opti)
#define RING_BYTES_PHONE 3072              // Byte-Ring BLE-Daten zum Telefon (war 20 x 260 Schlitze)
#define RING_BYTES_PHONECOM 3072           // Byte-Ring BLE-Kommandos: muss den GANZEN Config-Burst fassen
#define RING_BYTES_UDP 3072                // Byte-Ring UDP-Ausgang (war 20 x 256)
#define UDP_HOLD_BYTES 6144                // text-message hold for a server outage (src/udp_hold.h), heap on the first gateway pass (udpHoldEnsure)
#define NBR_FAMILY_LARGE                   // MeshCom-5-Topologie: 128 Zeilen, 128-Bit-Masken, docs/meshcom5-topologie 4.2
#elif defined(ENABLE_TBEAM)                // very smal version only for developer tests
#define MAX_RING 10                        // max count of messages in ringbuffer
#define MAX_DEDUP_RING 10                  // dedup ring for received msg_ids (was 60)
#define MAX_LOG 10                         // max count of messages in LOG-ringbuffer
#define RING_BYTES_PHONE 1024              // Byte-Ring BLE-Daten zum Telefon (war 10 x 260 Schlitze)
#define RING_BYTES_PHONECOM 3072           // Byte-Ring BLE-Kommandos: muss den GANZEN Config-Burst fassen
#define RING_BYTES_UDP 1024                // Byte-Ring UDP-Ausgang (war 10 x 256)
#define UDP_HOLD_BYTES 0                   // developer build: no RAM for the outage hold
#define NBR_FAMILY_DEV                     // MeshCom-5-Topologie: Entwickler-Variante, 32 Zeilen
#else
// ESP32 original (~160 KB DRAM) — reduced buffer sizes due to RAM constraints
// MEM-01 (2026-08-30): 30/25 -> 20/20, same as every other board. MAX_RING
// feeds five static rings (ringBuffer, both BLE*toPhoneBuff, retry/prio) --
// at 30 the classic-ESP32 dram0_0_seg had 0.5 kB (T-Beam) / 1.7 kB (E22)
// headroom left and the next static buffer failed the link. TM-31 measured
// that even a 20-slot ring saturates long before the radio drains it, so the
// extra 10 slots only ever bought ~4 minutes of deeper backlog. BP-01's 80 %
// threshold follows MAX_RING automatically.
#define MAX_RING 20                        // max count of messages in ringbuffer (was 30, MEM-01)
#define MAX_DEDUP_RING 70                  // dedup ring for received msg_ids (was 60)
#define MAX_LOG 20                         // max count of messages in LOG-ringbuffer
// RAM-Rueckgewinn (2026-09-20): die drei Ausgangsringe sind Byte-Ringe
// (src/byte_fifo.h). Ein Frame ist im Dauerlauf im Mittel 77 Byte lang, die
// 260-Byte-Schlitze waren zu 70 % Reserve. 2048 Byte fassen rund 25 typische
// Frames, also mehr als die 20 Schlitze vorher, bei 60 % weniger RAM.
#define RING_BYTES_PHONE 2048              // Byte-Ring BLE-Daten zum Telefon (war 20 x 260 = 5200)
#define RING_BYTES_PHONECOM 3072           // Byte-Ring BLE-Kommandos: muss den GANZEN Config-Burst fassen
#define RING_BYTES_UDP 2048                // Byte-Ring UDP-Ausgang (war 20 x 256 = 5120)
#define UDP_HOLD_BYTES 1024                // text-message hold for a server outage (src/udp_hold.h), heap on the first gateway pass (udpHoldEnsure), about 10 frames
#define NBR_FAMILY_CLASSIC                 // MeshCom-5-Topologie: 64 Zeilen, 64-Bit-Masken, docs/meshcom5-topologie 4.2
#endif

#if defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO)
#undef UDP_HOLD_BYTES
#define UDP_HOLD_BYTES 0                   // no network interface; the gateway over the phone runs without an outage hold
#endif
#ifndef UDP_HOLD_BYTES
#define UDP_HOLD_BYTES 0                   // 0 = outage hold compiled out (no RAM)
#endif

#define MAX_ZEROS 6                        // maximum number of zeros in a row in a received udp message
#define MAX_ERR_UDP_TX 10                  // maximum of errors on sending KEEP messages via UDP (derived from Udp.endPacket())
#define DHCP_REFRESH 1                     // Refreshtime of DHCP Address in minutes
#define MAX_HB_RX_TIME 65                  // time we wait for an HB from server in seconds
#define HB_WARN_TIME 35                    // seconds before logging server-not-responding warning

#define MAX_HOP_TEXT_DEFAULT 4             // max hop set on text-message
#define MAX_HOP_POS_DEFAULT 2              // max hop set on pos-message
#define MAX_HOP_LIMIT 7                    // obere Schranke fuer {SET} und ACK-Plausibilitaet
                                           // (Byte 5 einer ACK fuehrt max_hop in 7 Bit; im Feld
                                           //  beobachtet: gueltige ACKs 0..4, Textpakete bis 5)

// Obergrenze fuer die HEY-Link-Kette ('@'-Nutzlast). appendHeySignalReport()
// haengt je Relais eine Gruppe "<ncnt>,<rssi>,<snr>;" an -- unguenstigst
// "80,-128,-128;", also HEY_REPORT_GROUP_MAX Zeichen. Bei regulaerem Betrieb
// begrenzt MAX_HOP_LIMIT die Zahl der Gruppen; ein fehlerhaft oder boeswillig
// ueberlanges '@'-Paket von der Luftschnittstelle ist dadurch nicht begrenzt.
// Der Wert deckt die laengste regulaere Kette ab ("R<ncnt>;" + MAX_HOP_LIMIT
// Gruppen), damit die Schranke nie einen gueltigen Pfad kuerzt.
#define HEY_REPORT_GROUP_MAX 14
#define HEY_PATH_PAYLOAD_MAX (8 + MAX_HOP_LIMIT * HEY_REPORT_GROUP_MAX)

#define RECEIVE_TIMEOUT 4500               // [SX126x] 4.5sec
#define RADIOLIB_SX126X_CAD 0x07           // 0x00...length off    0x07...32-bit detect
#define RADIOLIB_SX126X_DETMIN  10         // default 10
#define RADIOLIB_SX126X_DETPEAK 25         // default 25

// CSMA/CA - Slot-basierter Backoff mit Hardware-CAD
#define CSMA_BASE_0         4500    // Basis-Timeout Versuch 0 (ms)
#define CSMA_BASE_1         3000    // Basis-Timeout Versuch 1 (ms)
#define CSMA_BASE_2         2000    // Basis-Timeout Versuch 2 (ms)
#define CSMA_SLOT_SIZE      35      // Slot-Groesse (ms): 28ms CAD + 2ms TX-Switch + 5ms Safety
#define CSMA_SLOTS_0        10      // Zufalls-Slots bei Versuch 0 (max 350ms Jitter)
#define CSMA_SLOTS_1_2      5       // Zufalls-Slots bei Versuch 1-2 (max 175ms Jitter)
#define CSMA_MAX_ATTEMPTS   3       // Ab hier: Rapid-fire CAD bis Kanal frei
#define CSMA_RAPID_RX_MS    100     // Preamble-Check Fenster im Rapid-fire Modus (ms)

// Alters-Boden (Brief G): Kopf-Frame so lange in der Queue -> kuerzere Haltezeit nach Fremdframe.
// Nur Prio 1-3, nie nach eigenem TX. CSMA_AGE_STAGE2_MS 0 = Stufe 2 nie.
#define CSMA_AGE_STAGE1_MS      20000UL
#define CSMA_AGE_STAGE2_MS      60000UL
// ACK-AGE-01 (2026-11-14): weitergeleitete/eigene ACK-Frames (txRingFrameIsAck) erreichen
// Stufe 1 frueher. Ohne das wartete ein Relay-ACK 6-25 s (SOAK-1108), weil jede Fremd-Frame
// die 3-s-Wartezeit neu startet. Nur ACKs, nicht persoenliche DMs (ebenfalls Prio 1).
#ifndef CSMA_AGE_STAGE1_ACK_MS
#define CSMA_AGE_STAGE1_ACK_MS  6000UL
#endif
#define CSMA_AGE_ACK_WINDOW_MS  2850    // Empfaenger des Vorframes halten 3.0 s; davor enden
#define CSMA_AGE_GUARD_MS       175
#define CSMA_AGE_SHORT_MIN_MS   500
#define CSMA_AGE_SHORT_MAX_MS   1500
#define CSMA_AGE_SLOTS          5       // Jitter 0..5 Slots (0-175 ms)

// EXTERNAL_RADIO only: bounded channel-access (bridge CHANNEL_BUSY) attempts per
// message, counted SEPARATELY from the MeshCom delivery retransmission budget
// (MAX_RETRANSMIT). A bridge CHANNEL_BUSY = channel access denied, not a consumed
// delivery retry. Larger than MAX_RETRANSMIT so transient channel congestion does
// not prematurely drop a message, but still bounded (no unlimited busy retries).
#define EXT_BUSY_MAX_ATTEMPTS 8

// TX-IRQ Watchdog: Maximale Zeit (ms) fuer einen LoRa-TX-Vorgang bevor Zwangs-Recovery
// SF11 BW250 CR6 255 Bytes, Preamble 32: ToA ~2,7s -> 15s gibt ausreichend Sicherheitsabstand
#define TX_WATCHDOG_MS      15000

// OnRxDone processing time monitoring
#define ONRXDONE_WARN_MS    50      // Warnung wenn OnRxDone laenger als X ms dauert

// LoRa Message Types
#define MSG_TYPE_ACK          0x41
#define MSG_TYPE_TEXT         0x3A
#define MSG_TYPE_POSITION     0x21
#define MSG_TYPE_HEY          0x40

// Ring Buffer Slot Status (ringBuffer[slot][1])
#define RING_STATUS_READY     0x00   // Ready to send
#define RING_STATUS_SENT      0x01   // Sent, waiting for ACK/timer (0x01..0x14 = aging counter)
#define RING_STATUS_DONE      0xFF   // Final, no retransmission
// 0x80: slot owned by an in-flight external-radio TX awaiting an async bridge
// TX_RESULT (EXTERNAL_RADIO only). Deliberately outside READY(0x00), the SENT
// aging window (0x01..0x14) and DONE(0xFF) so normal selection skips it and
// retransmission maintenance must skip it explicitly. Used only when the optional
// EXTERNAL_RADIO backend is compiled in; otherwise no slot ever carries it.
#define RING_STATUS_EXT_PENDING 0x80
// 0x81: TXP W1b (slot pool). doTX() has picked the slot and the frame is being
// handed to the radio; the slot keeps its length (so an enqueue cannot take it)
// but is invisible to selection, the retry ladder and the ACK scans. doTX()
// ends it via txRingFinishTx(): one-shot -> free, own text -> SENT (parked),
// rollback -> the status it had before. Outside READY, SENT (0x01..0x14),
// EXT_PENDING and DONE.
#define RING_STATUS_INFLIGHT    0x81

// Message Priority Classes (lower = higher priority)
#define MSG_PRIO_CRITICAL   1   // ACK (0x41) + persoenliche DM
#define MSG_PRIO_HIGH       2   // Gruppen-Nachrichten + Broadcast "*"
#define MSG_PRIO_NORMAL     3   // Mesh-Relay (weitergeleitete Pakete)
#define MSG_PRIO_LOW        4   // Position (0x21)
#define MSG_PRIO_BACKGROUND 5   // HEY (0x40)
// KISS-RATE-01 W2: frames injected over KISS ("kiss_msg"/"kiss_pos"), below HEY; ACKs stay prio 1.
#ifndef MSG_PRIO_KISS
#define MSG_PRIO_KISS       6
#endif

// BP-03 (DJ8MEH-RCA 2026-08-31, Teil 2): max age (ms) a BACKGROUND (HEY,
// prio 5) ring entry may sit unsent before txRingAgeBackground()
// (txring_functions.cpp) drops it. Tradeoff accepted: a node's OWN HEY
// beacon ages out the same way, and at trickle intervals up to 1800 s the
// next copy may follow minutes later -- but a neighbourhood report that
// cannot be transmitted for 3 minutes is worthless on air, and the
// DJ8MEH blocker that motivated this sat unsent for 10 minutes.
#define RING_BG_MAX_AGE_MS 180000UL   // 3 min

// TXP W1a (docs/campaign-tx-pool.md, D4): Lebensdauer je Prioritaet fuer
// abschliessende (RING_STATUS_DONE) Eintraege, geprueft von txRingAgeBackground()
// ueber txRingTtlMs() (txring_ttl.h). Eigene, wiederholbare Texte (READY/SENT)
// altern nie, dort regelt die Retry-Leiter; prio 2 (Gruppe/Broadcast) hat keine
// TTL. Mit -D ueberschreibbar (INSTRUMENT-Tuning); 0 schaltet die Klasse ab.
#ifndef RING_TTL_ACK_MS
#define RING_TTL_ACK_MS   90000UL    // prio 1, nur ACK-Frames (0x41, :ackNNN), DONE: 1.5 min
#endif
#ifndef RING_TTL_RELAY_MS
#define RING_TTL_RELAY_MS 300000UL   // prio 3 (Relay): 5 min
#endif
#ifndef RING_TTL_POS_MS
#define RING_TTL_POS_MS   120000UL   // prio 4 (Position): 2 min
#endif
#ifndef RING_TTL_KISS_MS
#define RING_TTL_KISS_MS  180000UL   // prio 6 (KISS), every status: 3 min
#endif

// Priority-dependent CSMA base timeouts (ms)
#define CSMA_PRIO_BASE_1    3000   // ACK/DM
#define CSMA_PRIO_BASE_2    3000   // Gruppen/Broadcast
#define CSMA_PRIO_BASE_3    4500   // Relay
#define CSMA_PRIO_BASE_4    5500   // Position
#define CSMA_PRIO_BASE_5    5500   // HEY

// Priority-dependent CSMA slot ranges
#define CSMA_PRIO_SLOTS_1   10   // max 350ms Jitter
#define CSMA_PRIO_SLOTS_2   10   // max 350ms Jitter
#define CSMA_PRIO_SLOTS_3   10   // max 350ms Jitter
#define CSMA_PRIO_SLOTS_4   10   // max 350ms Jitter
#define CSMA_PRIO_SLOTS_5   10   // max 350ms Jitter

// Trickle-HEY (RFC 6206 adaptiert)
#define TRICKLE_IMIN_S        30      // Schnellstes HEY-Intervall (30s nach Topologieaenderung)
#define TRICKLE_IMAX_S        (30*60) // Langsamstes HEY-Intervall (30min, halbe Netzlast; vorher 15min)
#define TRICKLE_K             2       // Redundanzschwelle: eigenen HEY unterdruecken wenn >=k konsistente gehoert

// MeshCom-5-Topologie (docs/meshcom5-topologie/, docs/meshcom5-campaign.md): alle
// Groessen je Familie an EINER Stelle, jede einzeln per -D ueberschreibbar. Wer im
// Feld RAM zurueckholen muss, dreht hier; nbr_matrix.h prueft die Abhaengigkeiten
// (Maskenbreite >= Zeilen, Zeilenindex passt in ein Byte) per static_assert.
//   NBR_MAX_ROWS      Zeilen inkl. eigener Zeile 0            (8 B Rufzeichen + 12 B Kern + 2 Masken)
//   NBR_MAX_EDGES     Kantenpool, 6 B je Kante                 (Konzept: 4 Kanten je Zeile)
//   NBR_EXT_SLOTS     Direkt-Erweiterung, 13 B je Slot         (ab Stufe 2)
//   NBR_HZ_ENTRIES    Horizont, 20 B (klassisch) / 28 B        (ab Stufe 2)
//   NBR_SHARE_PCT     Deckung ab diesem Anteil am Zaehler des staerksten direkten Hoerers; 0 = Ein-Treffer-Regel (alt)
//   NBR_CNT_HALVE_MIN Kantenzaehler alle n Minuten halbieren; 0 = nie
//   NBR_SNR_AVG_N     gleitendes SNR-Mittel der Kante (x, ich) ueber n Rahmen; 1 = letzter Wert (alt)
//   NBR_NCNT_AIR_MAX  Deckel fuer NCNT auf der Luft (R<n>, /N, HEY-Gruppe, HN), zweistellig
#if defined(NBR_FAMILY_LARGE)
#ifndef NBR_MAX_ROWS
#define NBR_MAX_ROWS 128
#endif
#ifndef NBR_MAX_EDGES
#define NBR_MAX_EDGES 512
#endif
#ifndef NBR_EXT_SLOTS
#define NBR_EXT_SLOTS 64
#endif
#ifndef NBR_HZ_ENTRIES
#define NBR_HZ_ENTRIES 112
#endif
#elif defined(NBR_FAMILY_DEV)
#ifndef NBR_MAX_ROWS
#define NBR_MAX_ROWS 32
#endif
#ifndef NBR_MAX_EDGES
#define NBR_MAX_EDGES 128
#endif
#ifndef NBR_EXT_SLOTS
#define NBR_EXT_SLOTS 16
#endif
#ifndef NBR_HZ_ENTRIES
#define NBR_HZ_ENTRIES 16
#endif
#else   // NBR_FAMILY_CLASSIC
#ifndef NBR_MAX_ROWS
#define NBR_MAX_ROWS 64
#endif
#ifndef NBR_MAX_EDGES
#define NBR_MAX_EDGES 256
#endif
#ifndef NBR_EXT_SLOTS
#define NBR_EXT_SLOTS 48
#endif
#ifndef NBR_HZ_ENTRIES
#define NBR_HZ_ENTRIES 48
#endif
#endif
#ifndef NBR_SHARE_PCT
#define NBR_SHARE_PCT 10
#endif
#ifndef NBR_CNT_HALVE_MIN
#define NBR_CNT_HALVE_MIN 90
#endif
#ifndef NBR_SNR_AVG_N
#define NBR_SNR_AVG_N 8
#endif
#ifndef NBR_NCNT_AIR_MAX
#define NBR_NCNT_AIR_MAX 99
#endif

// HN-Nachbarschaftsmeldung (HEY-Rahmen an "HN", max_hop 0, fest auf auto): fester
// Takt, NICHT dem Trickle unterworfen (kein Schnellstart nach Topologieaenderung,
// keine Unterdrueckung) -- die Liste ist je Knoten einmalig, nie redundant.
// Seit 2026-12-17 vom HEY-Intervall ENTKOPPELT: HN bleibt bei 15 min, auch wenn
// TRICKLE_IMAX_S auf 30 min steht. HN muss kuerzer als HEY bleiben; ein vollstaendiger
// Bericht gilt NBR_REPORT_VALID_MIN = 45 min = 3 Intervalle (auch auf aelterer
// Firmware; MeshCom 5: docs/architecture/12-mc5-protokoll.md 4.10).
#define NBR_REPORT_INTERVAL_S (15*60)          // 15 min
#define NBR_REPORT_FIRST_S    (5*60)           // erste Meldung 5 min nach dem Start
// HN-RELAY-01 (Betreiberentscheid 2026-12-17): jeder Knoten sendet HN, auch Mesh-Relay und
// Gateway. 0 = alte BL-01-Regel (nur ohne Mesh-Relay und ohne Gateway), Rollback-Schalter.
#ifndef NBR_REPORT_FROM_RELAYS
#define NBR_REPORT_FROM_RELAYS 1
#endif
// Mehr meldende Knoten (Relays, Gateways) -> breiterer Versatz: 0..120 s je Meldung, auch
// auf die erste Meldung (sonst senden nach Stromausfall/OTA-Welle alle bei genau 5 min).
#define NBR_REPORT_JITTER_S   120

// Nachbarschaftsmatrix Stufe 2: Relay-Entscheidung je Frame (docs/nbr-wichtigkeit-konzept.md,
// Abschnitt 5). Fall A = mindestens ein direkter Nachbar bekommt den Frame nur von mir:
// vorn, gekappter Re-Arm, nie Abbruch. Fall B = alles, was ich erreiche, erreicht auch ein
// anderer, der den Frame hat: Nachrang, Abbruch gegen eine gehoerte fremde Wiederholung.
// Wirksam nur mit --nbrrelay on; --nbrrelay count rechnet und zaehlt ohne Wirkung.
#define NBR_RELAY_CASE_A_BASE_MS     3500   // Fall A: Basis vor Relay/POS/HEY (4500/5500), hinter ACK/DM (3000)
#define NBR_RELAY_CASE_A_SLOTS       3      // Fall A: Jitter-Slots 0..2
#define NBR_RELAY_CASE_A_MAX_WAIT_MS 8000   // Fall A: ab so viel Wartezeit seit Einreihen nur noch Kurzsuche je Re-Arm
#define NBR_RELAY_CASE_A_SHORT_MS    150    // Fall A: Kurzsuche = Schutzabstand nach Empfangsende, dann CAD
#define NBR_RELAY_CASE_B_EXTRA_MS    20000  // Fall B (POS/HEY): Nachrang als EINMALIGE Sperre ab Einreihen (nicht je Re-Arm), laesst die Flut der Nachbarn vor mir laufen
#define NBR_RELAY_CASE_B_MAX_WAIT_MS 60000  // Fall B: ab so viel Wartezeit seit Einreihen nur noch Kurzsuche wie Fall A (82 % der Abbrueche fallen in die ersten 60 s, Feldlauf 23.09.)
#define NBR_RELAY_CASE_B_SLOT_START  7      // Fall B: Jitter-Slots 7..9

// Priority statistics interval
#define PRIO_STAT_INTERVAL_S  300   // 5 Minuten
#define PRIO_HWM_INTERVAL_S   1800  // 30 Minuten

// SOFTSERIEL
#define SOFTSER_REFRESH_INTERVAL 5         // SOFTSER Refresh alle 5 Minuten
#define SOFTSER_APP_ID 1                   // SOFTSER ID...0 -> no active APP,  1 -> Pegelmesser

// NTP
#define NTP_UPDATE_TIME 240     // NTP update interval in Minutes
#define TIME_OFFSET 60          // utc timeoffset in minutes

// BLE Settings
#define MAX_MSG_LEN_PHONE 300

// Nutzbare JSON-Nutzlast eines BLE-Rahmens zum Telefon, in Zeichen.
//
// NICHT MAX_MSG_LEN_PHONE-2: das ist die Pruefung, die in den Registerbauern
// sichtbar ist, aber nie greift. Wirksam ist die Klemmung in
// addBLEComToOutBuffer() bei 245 Byte, abzueglich 1 Byte Typkennung (0x44).
// addBLEOutBuffer() laesst im 'D'-Zweig zwar 255 zu, dort rechnet
// sendToPhone() die Schreiblaenge aber in einem uint8_t aus: ab 253 Zeichen
// JSON laeuft blelen+2 auf ESP32/ESP8266 ueber und der Rahmen geht ohne
// Meldung verloren. 244 ist damit die Zahl, die auf beiden Pfaden traegt.
#define BLE_JSON_PAYLOAD_MAX 244
#define PAIRING_PIN "000000"    // Pairing PIN for BLE Connection

#define BLE_TEST 0

#define SYNC_WORD_SX127x 0x2b  // MeshCom Sync Word!! (one-byte form, all boards; nRF52 converts it, see lora_syncword.h)
#define SYNC_WORD_LORA_APRS 0x12  // LoRa APRS sync word (TRACK mode on the APRS frequency)


// common for all Boards:

// OLED
#define SSD1306_ADDRESS 0x3C

// --- Persistenter Display-Dreh-Offset (Terminalkommando --rotate 0/90/180/270) --------------
// g_dispRotOffset (Grad) wird board-uebergreifend ADDITIV auf die Werks-Basisrotation
// aufaddiert: setRotation((basis + g_dispRotOffset) % 360). 0 = Werksausrichtung. Persistiert
// als meshcom_settings.node_disp_rot (NVS "node_disrot"), beim Boot in initDisplay() gespiegelt.
// Definition in esp32_functions.cpp. Nur Wireless Paper + Vision Master E213 (WP_DISP).
#if defined(WP_DISP)
extern int g_dispRotOffset;
#endif

// Console TX ring for UART-console ESP32 boards (R2-F). Without it HardwareSerial
// uses a 0 B TX buffer and every print blocks at 115200 baud (87 us/B), which
// stretched OnRxDone to tens of ms. 0 disables; override per env with
// -DCONSOLE_UART_TXBUF=n. Native-USB / CDC_ON_BOOT boards are not covered.
#if defined(ESP32) && !ARDUINO_USB_CDC_ON_BOOT
 #ifndef CONSOLE_UART_TXBUF
  // 2048 B on every UART console board (bench 2026-10-13: with all debug streams on a
  // frame prints up to ~1.2 kB; 1024 B still blocked on T-Beam, 2048 B did not;
  // the ring costs ~2.4 kB of the ~65 kB free heap there)
  #define CONSOLE_UART_TXBUF 2048
 #endif
#else
 #undef CONSOLE_UART_TXBUF
 #define CONSOLE_UART_TXBUF 0
#endif
#if defined(ESP32)
#include <stdint.h>
extern uint32_t console_txbuf_bytes;   // applied size, 0 = core default
extern int      console_txbuf_ok;      // 1 = setTxBufferSize accepted the size
// Call before the real UART begin(); once only. Defined in esp32_main.cpp.
class HardwareSerial;
void console_txbuf_apply(HardwareSerial &port);
#endif
