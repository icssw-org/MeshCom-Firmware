// Console commands: --help. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "../phone_gw_core.h"   // HAS_PHONE_GW

// --help text: a tab stands for the padding up to the description column (help_text.h)
static void printhelp(const char *text)
{
    helpExpand(text, [](const char *chunk) { printdeb(chunk); });
}

#if defined(MC_AU_DEV_CHANNEL)
// --help text of --updchan: the dev channel exists only in fork builds (fw_update.h)
#define AU_UPDCHAN_HELP "prod/dev       update source: prod icssw-org, dev DK5EN"
#endif

#if !defined(MC_AU_DEV_CHANNEL)
#define AU_UPDCHAN_HELP "prod           update source: icssw-org releases"
#endif

static CmdEnd cmdHelp(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        //snprintf(print_buff, sizeof(print_buff), "--MeshCom %-4.4s%-1.1s commands\n--info show info\n--reboot  Node reboot\n--pos show lat/lon/alt/time info\n--sendpos send pos now\n--sendtrack send LORAAprs now\n", SOURCE_VERSION, SOURCE_VERSION_SUB);
        //addBLECommandBack(print_buff);
    }
//        else
    {
        // Every line below sits under the same preprocessor guard as its
        // handler in commandAction() -- copied verbatim, not re-derived --
        // so --help never advertises a command this image does not build
        // (INS-01/INS-04/DOC-02). tools/help_parity_lint.py checks that.
        printfdeb("MeshCom %-4.4s%-1.1s commands   (a/b = pick one, <x> = value)\n", SOURCE_VERSION, SOURCE_VERSION_SUB);
        delay(100);

        printhelp("\n== Show ==\n--info\tnode info\n--id\tboard identity (env, hwid, build tag)\n--pos\tlat/lon/alt/time\n--weather\ttemp/hum/press (alias --wx)\n--lora\tLoRa settings\n--mheard\theard stations, 12 h (alias --mh)\n--path\troutes per sender (alias --hey)\n--neighbours\tneighbour matrix (alias --nbr)\n--msgid\tmessage-id counter\n--io\tIO config\n--showI2C\tscan I2C bus\n--seset\tshow sensor settings\n--wifiset\tshow WiFi settings\n--nodeset\tshow node settings\n--analogset\tshow analog settings\n--tel\tshow telemetry settings\n--aprsset\tshow APRS settings\n--regex <call>\ttest callsign against the validator\n");
        #ifndef DISABLE_NET_CONSOLE
        printhelp("--netconsole\tnet console status\n");
        #endif
        printhelp("--lowpower on/off\tESP32: CPU at 80 MHz (not T-Deck; older ESP32 boards after a reboot), light sleep where the board can (needs WiFi and GPS off, older ESP32 boards also Bluetooth). Saved; --lowpower shows state\n");
        printhelp("--ble on/off\tBluetooth (saved; off: still runs 5 min after every restart)\n--ble off confirm\talso when no other way in is left\n");
        #if defined(ESP32)
        printhelp("--wifi off confirm\talso when no other way in is left\n");
        printhelp("--wifi on/off\tWiFi radio (saved; off: no web page, back on over Bluetooth or serial)\n--wifistat\tWiFi link/counters\n--udpstat\tMeshCom UDP RX/TX counters\n");
        #endif
        #if defined(NRF52_SERIES)
        printhelp("--ethstat\tEthernet link/counters\n--dumpsettings\tdump settings store (secrets masked)\n");
        #endif
        delay(100);

        printhelp("\n== Node ==\n--setcall <call>\tcallsign (OE0XXX-1)\n--setname <name>/none\toperator first name (alias --operatorname)\n--setctry 0-99\tcountry -> LoRa preset\n--setgrc 9;..9;\tgroups\n--utcoff -12..14\tUTC offset h (clears --settz)\n--settz <rule>|none    POSIX TZ rule, e.g. CET-1CEST,M3.5.0,M10.5.0/3\n--settime yyyy.mm.dd hh:mm:ss  set clock (UTC)\n");
        #if defined(ENABLE_RTC)
        printhelp("--setrtc d.m.yyyy h:m:s  set RTC chip\n");
        #endif
        printhelp("--btcode 999999\tBLE pairing code\n--bleshort\tBLE advertising short, reboots\n--blelong\tBLE advertising long, reboots\n--all\tdisplay: all frames\n--msg\tdisplay: messages only\n--save\twrite settings to flash\n--reboot\treboot\n--deepsleep\tenter deep sleep\n--cleanflash\twipe settings flash (recovery)\n");
        #if defined(NRF52_SERIES)
        printhelp("--dfu\treboot into UF2 bootloader\n");
        #endif
        #ifdef ESP32
        printhelp("--ota-update\treboot into safeboot OTA\n");
        #endif
        #if defined(ESP32)
        printhelp("--autoupdate notify      firmware update mode (ESP32)\n--autoupdate status      mode and planned install\n--autoupdate delay 0-7   planned install: days after the release (default 3)\n--autoupdate day off|mon..sun  planned install on a weekday (replaces the delay)\n--autoupdate time HH:MM  planned install time (default 03:00); shown only, nothing installs by itself\n--updchan " AU_UPDCHAN_HELP "\n");
        printhelp("--update check/install/status/apply  firmware update now (ESP32)\n");
        #endif
        printhelp("--conffin\tsend config-finished to app\n--getset <topic>\tsettings as JSON: sys tel store upd beep posframe aprswx block ionames disp\n");
        delay(100);

        printhelp("\n== LoRa / mesh ==\n--txpower 99\tTX power dBm\n--txfreq 999.999\tTX frequency MHz\n--txbw 999\tbandwidth kHz\n--txsf 6-12\tspreading factor\n--txcr 5-8\tcoding rate 4/x\n");
        // --maxhop: printfdeb needed here for the %i/%i substitution.
        printfdeb("--maxhop %d-%-13dtext hop limit (no value: show)\n", MAXHOP_TEXT_MIN, MAXHOP_TEXT_MAX);
        // "--store" alone (no value: show) is the one rung that compiles
        // on every board (command_ladder_lint.py does not know
        // ENABLE_MSGSTORE is mutually exclusive with anything, so the
        // handler is one unconditional rung with a guarded body -- see
        // commandAction()); its own mention must stay unguarded too, or
        // help_parity_lint.py's guard-parity check (D) fires on the
        // boards where the modal --store lines below do not compile.
        printhelp("--store\tmailbox status (no value: show)\n");
        #if defined(ENABLE_MSGSTORE)
        printhelp("--store off/own/list/heard store-node mode\n--storecall <list>/none store-node call list (list mode)\n--storetime 1-168\tstore-node hold hours (no value: show)\n--storeslots 1-50\tstore-node mailbox slots (no value: show)\n--storenotice on/off\tsender-visible custody notice\n--mbox\tstore-node mailbox contents\n");
        #endif
        printhelp("--mesh on/off\trelay foreign frames\n");
        printhelp("--blockcall <list>/none  blocked calls, dropped and not relayed (CALL = all SSIDs)\n");
        printhelp("--remotemgmt on/off\tremote management via LoRa (RM1, needs --passwd)\n");
        printhelp("--rmstrictsecurity on/off  RM brute-force protection (default off): per-sender lockout,\n"
                 "                          receiver rate limits and sender spacing/budget. Off = no punishment.\n"
                 "                          Caution: an off sender can push an on target into its lockout.\n"
                 "                          Hammering it also drops that sender's counter mark (one extra sync).\n");
        #ifndef BOARD_RAK4630
        #if defined(RELAY_SWITCH)
        printhelp("--relay on/off\tboard relay output (GPIO)\n");
        #endif
        #endif
        printhelp("--shortpath on/off\tshort path\n--via on/off/<call>\tvia callsign\n");
        #if defined(SX126X_V3) || defined(SX1262_E290) || defined(SX1262X) || defined(SX126X) || \
            defined(SX1262_V3) || defined(USING_SX1262) || defined(BOARD_RAK4630)
        printhelp("--setboostedgain on/off boosted RX gain\n");
        #endif
        printhelp("--rxamp on/off\treceive amplifier (Heltec V4.3)\n");
        printhelp("--sendpos\tsend position now\n--sendtrack\tsend track/APRS beacon now\n--sendhey\tsend HEY beacon now\n--sendtele\tsend telemetry now\n--posshot\tone-shot position now\n--postime 300..86400\tposition interval s (0 = default)\n--posvalues <list>\tposition frame values in send order: press,hum,temp,onewire,baroalt,qnh,gasres,co2,vbus,vcurrent,uvindex,digital; none = mandatory parts only, off = classic frame\n");
        delay(100);

        printhelp("\n== Neighbour matrix ==\n--nbrreset\tclear matrix\n--nbrcheck\tconsistency check\n--nbrrelay off/count/on relay decision: off / log only / active\n--nbrsym on/off\tassume symmetric links\n");
        delay(100);

        printhelp("\n== APRS ==\n--symid <c>\tsymbol table\n--symcd <c>\tsymbol code\n--aprscomment <t>/none\tcomment (alias --atxt), up to 39 bytes stored, first 25 bytes go on air\n--aprsmc <call>\tAPRS destination call (default APRSMC)\n--track on/off\tSmartBeaconing\n");
        #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
        printhelp("--gps on/off\tGPS chip\n");
        #ifndef BOARD_T_DECK_PRO
        printhelp("--gps reset\tGPS factory reset\n");
        #endif
        printhelp("--gps autosymbol/fixsymbol  symbol source\n");
        #endif
        printhelp("--setlat 44.12345\tlatitude\n--setlon 016.12345\tlongitude\n--setalt 999\taltitude m (with GPS: seeds the filter)\n--setublox on/off\tGPS is a u-blox, no detection\n--setl76k on/off\tGPS is an L76K, no detection\n");
        delay(100);

        printhelp("\n== Network ==\n");
        #ifndef BOARD_RAK4630
        printhelp("--setssid <ssid>/none\tWLAN SSID\n--setpwd <pwd>/none\tWLAN password\n--wifiap on/off\tWLAN access point\n");
        #endif
        printhelp("--mtu 1280-1500\tMTU, default 1280 (alias --ethmtu)\n");
        printhelp("--wifitxpower 2-20\tWiFi TX power dBm\n--setownip a.b.c.d\tstatic IP\n--setowngw a.b.c.d\tgateway\n--setownms a.b.c.d\tnetmask\n--setowndns a.b.c.d\tDNS server\n--setownntp a.b.c.d\tNTP server\n");
        #ifndef BOARD_RAK4630
        #if defined(HAS_ETHERNET)
        printhelp("--netmode wifi/eth\tnetwork interface\n");
        #endif
        #endif
        printhelp("--gateway on/off/pos/nopos  MeshCom gateway\n");
        {
            char _gwl[24];
            gwCodesList(_gwl, sizeof(_gwl), '/');
            printfdeb("--gateway srv %s  gateway server, reboots\n", _gwl);
            #if INSTRUMENT_ENABLED
            printhelp("--gateway lab <host[:port]>  lab server (instrumentation), reboots; --gateway srv OE restores\n");
            #endif
        }
        printhelp("--setudpcall <call>\tUDP callsign\n--setnet auto/inet/hamnet  gateway network (auto: Hamnet if own IP is 44.x)\n--setnet\tshow network mode\n--sethamnet on/off\tdeprecated alias of --setnet hamnet/inet\n--setinet on/off\tdeprecated alias of --setnet inet/hamnet\n--extudp on/off\texternal UDP\n--extudpip a.b.c.d/none external UDP peer\n");
        #if !defined(NRF52_SERIES)   // no resolver there
        printhelp("--extudpip <name>\texternal UDP peer by DNS name\n");
        #endif
        printhelp("--nopmother on/off\tforeign DMs reach no output (ext UDP, KISS)\n--posprec exact|0.01|0.1|1|10  own position rounded to this step (arc minutes)\n--webserver on/off\tweb server\n--webpwd <pwd>/none\tweb password\n--webtimer 0\treset web session timer\n");
        #ifndef DISABLE_NET_CONSOLE
        printhelp("--netconsole on/off\tconsole on TCP 2323\n");
        #endif
        printhelp("--passwd <pwd>/none\tnode password: net console, remote management, AppLink, KISS auth\n");
        #if HAS_PHONE_GW
        printhelp("--gwphone on/off\tgateway over the phone (needs --btcode)\n");
        #endif
        #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
        printhelp("--kiss on/off\tKISS/TCP port 8001\n--kiss tx on/off\tKISS may transmit\n--kiss meta on/off\tKISS metadata frames\n--kiss auth on/off\tKISS authentication\n");
        #endif
        printhelp("--applink on/off       AppLink (app over LAN, port 8002)\n--applink              AppLink status\n");
        #if defined(ESP32) || defined(NRF52_SERIES)
        printhelp("--udplog on/off\tone [UDP] line per datagram\n");
        #endif
        delay(100);

        printhelp("\n== Sensors / battery ==\n");
        #if defined(ENABLE_BMX280)
        printhelp("--bmp on\tuse BMP280\n--bme on\tuse BME280\n--680 on\tuse BME680\n--811 on\tuse CCS811\n");
        #endif
        #if defined(ENABLE_BMP390)
        printhelp("--390 on\tuse BMP390\n");
        #endif
        printhelp("--bmx off\tBMx280/390/680 off\n--bmp off\tBMx280/390 off\n--bme off\tBMx280/390 off\n--680 off\tBME680 off\n--390 off\tBMP390 off\n--811 off\tCCS811 off\n");
        #if defined (ENABLE_BMX280)
        printhelp("--setpress\tlatch QNH at current altitude\n");
        #endif
        #if defined(ENABLE_AHT20)
        printhelp("--aht20 on/off\tAHT20\n");
        #endif
        #if defined(ENABLE_SHT21)
        printhelp("--sht21 on/off\tSHT21\n");
        #endif
        // WX-01: --windpin/--windcal exist on every board (boards without the sensor code answer
        // "not supported"); the on/off switches only where the COMMAND_TOGGLES rows are built
        #if defined(ENABLE_LTR390)
        printhelp("--uv on/off\tUV sensor\n");
        #endif
        #if defined(ENABLE_WIND)
        printhelp("--wind on/off\tanemometer\n");
        #endif
        printhelp("--windpin 99\tanemometer GPIO (ESP32)\n--windcal 2.4\tkm/h per Hz (ESP32)\n");
        #if defined(ESP32)
        printhelp("--aprswx on/off\tAPRS-IS weather over Wi-Fi (--aprswx = status)\n--aprswxint 10\tminutes between reports (5..1440)\n--aprswxcall X\tWX call-SSID, required, not the node call (- = clear)\n--aprswxfields LIST\treport values: wind,gust,t:main|t:second,hum,b:qnh|b:station (no argument = show)\n--aprsis server H|port P|pass N   APRS-IS server/port/passcode\n--sendaprswx\tsend one report now\n");
        #endif
        printhelp("--gpiocontrol on/off\tfree GPIO control master (ESP32)\n--gpio list            free GPIOs and levels\n--gpio 13 on/off/in/release  drive, read, free a pin\n");
        printhelp("--tempswap on/off\tmain sensor as outdoor /O=\n");
        #if defined(LPS33)
        printhelp("--lps33 on/off\tLPS33\n");
        #endif
        #ifdef OneWire_GPIO
        printhelp("--onewire on/off\t1-Wire DSxxxx\n--onewire gpio 99\t1-Wire pin\n--dht 11|22\t1-Wire DHT type\n");
        #endif
        #if defined (ENABLE_INA226)
        printhelp("--ina226 tx on/off\tINA226 values in the position frame\n");
        printhelp("--ina226 on/off\tINA226\n--shunt 9.999\tINA226 shunt ohms\n--imax 9.9\tINA226 max current A\n--isamp 9\tINA226 sample count\n");
        #endif
        #if defined(ANALOG_PIN)
        printhelp("--analog gpio 99\tanalog pin\n--analog factor 9.9\tanalog factor\n--analog alpha 9.9\tanalog filter alpha\n--analog slope 9.999\tanalog slope 0-9.999\n--analog offset 999\tanalog offset mV\n--analog atten 0-3\tADC attenuation\n--analog filter on/off\tanalog filter\n--analog check on/off\tanalog check\n");
        #endif
        printhelp("--batt factor 9.9\tbattery ADC factor\n--maxv 9.99\t100% battery voltage\n--lowbattsleep on/off\tdeep sleep on low battery (T-Beam 1W)\n--volt on/off\tshow battery voltage\n--proz on/off\tshow battery percent\n--tempoff in/out 9.9\ttemperature offset\n--button on/off\tuser button check\n");
        #ifndef BOARD_T_DECK_PRO
        printhelp("--button gpio 99\tuser button pin\n");
        #endif
        printhelp("--setio a0-b7 in/out\tMCP IO pin mode\n--setio clear\tclear MCP IO config\n--setout a0-b7 on/off\tMCP output\n");
        delay(100);

        printhelp("\n== Telemetry ==\n--parm tm1,..,tm5\tvalue names (unused: blank)\n--unit tm1,..,tm5\tunits (unused: blank)\n--format 1,1,1,1,1\tdecimals (unused: 0)\n--eqns 0,1,0,...\tequations, 15 values\n--values press,hum,temp,onewire,co2  value sources\n--ptime 5..120\ttelemetry interval min\n--posparmkeep on/off   with --parm set: position frame keeps battery, altitude, neighbours\n--uvtag on/off         UV index /S= in the position frame (LTR390; default off)\n");
        delay(100);

        printhelp("\n== Display ==\n--display on/off\tdisplay\n--nomsgall on/off\thide '*' messages\n--contrast 1-255\tOLED contrast\n--msgwake on/off\tmessage wakes an off display\n");
        #if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
        printhelp("--beep on/off          beeper: tone for a message, DM = callsign in Morse\n--beep alarm on/off    repeat the alarm for a DM or the emergency group\n--beep time 10..3600  alarm timeout s\n--beep emgrp <n>       emergency group (0 = none)\n--beep test|clear      test alarm / end the alarm\n--beeptest <Hz> [ms]  test tone\n");
        printhelp("--beep dm on/off       off: no DM tone and no DM alarm\n--beep group on/off    off: no group tone; the emergency alarm only follows --beep alarm\n--beep melody dm|group|alarm 0..3  0 = built-in tone; with the alarm on a DM uses \"alarm\"\n--beep test <0..3>     hear one melody\n");
        #if defined(BOARD_T_DECK_PRO)
        printhelp("                       T-Deck Pro: no button click ends an alarm, only clear or the timeout\n");
        #endif
        #if defined(ESP32)
        printhelp("--beep pin <gpio>      beeper pin (0 = none)\n--beep led <gpio>      beep LED pin (0 = none)\n--beep pol high|low   output polarity\n");
        #endif
        #endif
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        printhelp("--beep                 T-Deck: the message sound is switched with \"mute\", see below\n");
        #endif
        printhelp("--relaynoise on/off    relay hold grows with the own receiver noise\n");
        #if defined(HAS_TFT_114)
        printhelp("--theme auto|dark|light  display theme (auto = light)\n");
        #endif
        #if defined(WP_DISP) || defined(BOARD_E290) || defined(ROTATE_OLED)
        printhelp("--rotate 0/90/180/270\tdisplay rotation\n");
        #endif
        #if defined BOARD_T5_EPAPER
        printhelp("--t5 on/off\te-paper power\n");
        #endif
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
        printhelp("--mute on/off\tno sound for a message (T-Deck Pro: no vibration)\n");
        #endif
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        printhelp("--persistflash on/off\tpositions to flash\n--persistsd on/off\tpositions to SD\n--immediatesave on/off\tsave at once\n");
        #endif
        printhelp("--persiststat\tNVS-only values\n");
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        printhelp("--keylock on/off\tSYM+K lock\n");
        printhelp("--bl\tbacklight state\n--bl auto on/off\tday/night switch\n--bl mode auto|day|night  display mode\n--bl day|night 1-16\tsaved level\n--theme auto|dark|light  display theme\n--chatfont s|m|l\tchat text 12/14/16 px\n");
        #endif
        #if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
        printhelp("--board led off|on|steady  board LED: off, flash (on) or steady\n");
        #endif
        #if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
        printhelp("--charge led on/off\tcharge indicator LED\n");
        #endif
        delay(100);

        printhelp("\n== Debug ==\n--debug on/off\tdebug output\n--debug csv/man\toutput format\n--debug en/de\toutput language\n--bledebug on/off\tBLE debug\n--loradebug on/off\tLoRa debug\n--txcapture on/off\tTX capture\n--nbrdebug on/off\tneighbour debug\n--viadebug on/off\tvia debug\n--wxdebug on/off\tweather debug\n--gpsdebug on/off\tGPS debug (also 2/0)\n--gpsfilter on/off\tGPS position filter (not saved)\n--ackinfo on/off\tshow who ACKed (not saved)\n--applinkdebug on/off\tAppLink login/session log (not saved)\n--setinfo on/off\tLoRa info lines on serial\n--setcont on/off\tverbose serial output\n--setretx on/off\tretransmit info on serial\n--setlog on/off/<call>\tlog one callsign\n");
        #if DEBUG_GATE_COMPILED_OUT
        printhelp("\t(debug, bledebug, wxdebug: lines not in this build, loradebug is)\n");
        #endif
        #if defined(ENABLE_SOFTSER)
        printhelp("--softser on/off\tsoft serial\n--softser send\tsoft serial send\n--softser app/app0\tsoft serial app\n--softser baud 9600\tsoft serial baud\n--softser rxpin 99\tsoft serial RX pin\n--softser txpin 99\tsoft serial TX pin\n--softser fixpegel 9.9\tfixed level\n--softser fixpegel2 9.9 fixed level 2\n--softser fixtemp 9.9\tfixed temperature\n--softserdebug on/off\tsoft serial debug\n--softserread on/off\tshow soft serial RX\n");
        #endif
        printhelp("--pingcall <call>\tping target\n--pingtime 99\tping interval s (fixed in release builds)\n--pingmax 99/max\tping count limit (fixed in release builds)\n--ping start/stop\tstart/stop pinging\n--spectrum\tspectral scan\n");
        #if defined(BOARD_EORA_S3_400TB)
        printhelp("--radioosc xtal/tcxo/tcxo22/auto\tradio oscillator until restart (no value: report)\n");
        #endif
        #ifdef HEAP_TEST
        printhelp("--spiffs reset\tformat SPIFFS\n");
        #endif
        #if MC_DIAG
        printhelp("--specstart 999.9\tscan start MHz (fixed in release builds)\n--specend 999.9\tscan end MHz (fixed in release builds)\n--specstep 9.9\tscan step MHz (fixed in release builds)\n--specsamples 500-2048\tscan samples (fixed in release builds)\n");
        #endif
        delay(100);

        // INS-01/INS-04: these bench/instrument commands live only inside
        // the INSTRUMENT_ENABLED block in commandAction() and do not exist
        // in a normal board build, so --help must not advertise them there.
        #if INSTRUMENT_ENABLED
        printhelp("\n== Bench (instrument build) ==\n--injectmsg <grp|call> <text>  queue a text as if received via LoRa\n--inject sens <name>=<value>|off  feed a sensor value (RAM only; alone: list, off: clear all)\n--injectraw <hex>  feed a raw frame through the real RX path (decodeAPRS/dedup/relay)\n--loratx <n> <ms>  queue n test TX frames (max 20) at ms intervals (min 100)\n--injecttempnan on|off\tfeed a NaN temperature into the position frame\n");
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        printhelp("--redrawlog on/off/refr/obj, --uistat, --tab list/<n>, --drawer on/off, --playtone start/msg/<file>, --tft on/off/state, --screencrc\n--spitrace on/off, --touch tap <x> <y> [ms] / down <x> <y> / up\n");
        #endif
        printhelp("--ntpsync  request an immediate NTP refresh now\n--battprobe [n]  raw battery divider ADC capture, n cycles 1-10 (~7.5 s each)\n\n");
        #if defined(ESP32)   // the marks exist only on ESP32 (src/instrument_heapmark.h)
        printhelp("--heapmarks  replay the [HMARK] internal-heap marks of the boot steps and tasks, then a fresh mark (AU-33)\n");
        #endif
        printhelp("--udphold [status|outage on|off]  server outage hold ring, outage = behave as if the server were dead\n");
        #if MC_HAS_U8G2
        printhelp("--oledtext [-10] [-t<s>] <text>  show UTF-8 test text on the OLED (fold + fonts as messages; -10 = 10x20; held 60 s or -t<s>), no TX\n");
        #endif
        printhelp("--clockstat, --timesrc all|cet|none, --oledshot, --tdshot  CLK-01 display-clock instrumentation (RAM only; --tdshot T-Deck only)\n");
        printhelp("(bench/instrument commands -- this is an INSTRUMENT_ENABLED=1 measurement build, see src/instrument.h -- not listed individually here)\n");
        delay(100);
        #endif
    }

    return CMD_DONE;
}

extern const CmdRow CMD_ROWS_HELP[] = {
    {"help", cmdHelp},
    {nullptr, nullptr}
};
