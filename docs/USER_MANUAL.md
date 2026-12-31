# MeshCom Firmware – User Manual

As of: 31 Dec 2026 · Firmware 4.41a · [Deutsche Fassung](BENUTZERHANDBUCH.md)

MeshCom carries short text messages, positions and measured values over LoRa radio modules in the 70 cm amateur radio band, without a mobile network and, if you wish, without the Internet. This manual applies to firmware 4.41a (development branch `dev`, as of 28 Dec 2026). It is written for radio amateurs who set up and operate a node.

In-depth chapters on each topic are available in German only: [handbuch/README.md](handbuch/README.md).

## 1. Overview

Every node identifies itself with an amateur radio callsign, receives messages and relays messages from others. This forms a network that builds itself.

- **Node:** a LoRa module running the MeshCom firmware. You operate it from the app, the web interface, the USB console or on the device itself.
- **Gateway:** a node connected to the MeshCom server over HAMNET or the Internet. It links radio islands that cannot hear each other.
- **Server:** distributes messages between the gateways.

### Requirements

- An amateur radio licence and your own callsign. The rules of the amateur radio service apply: non-commercial, experimental.
- A supported module in its 433 MHz version, with a matching antenna
- A USB data cable and a computer with Chrome, Edge or Opera
- Optionally a smartphone with the MeshCom app
- Licence class, unattended operation and permitted power are rules of each country. Ask the national authority or your amateur radio club.

> ⚠️ Connect the antenna first, then switch on. Transmitting without an antenna can destroy the power amplifier.

### What MeshCom does not do

- MeshCom, MeshCore and Meshtastic do not understand each other. A board runs only one of these firmwares at a time.
- It transfers neither files nor voice.
- The firmware has no bridge to HF or to a BBS (bulletin board system). Your own programs can connect over [KISS](#other-network-services).

### Supported hardware

| Family | Modules | Firmware file |
| --- | --- | --- |
| Heltec | WiFi LoRa 32 V2, V3, V4; Wireless Stick V3; Wireless Tracker | `.bin` |
| Heltec nRF52 | T114 | `.uf2`, `.zip` |
| Heltec e-paper | Vision Master E290, E213; Wireless Paper | `.bin` |
| LilyGo T-Beam | T-Beam (SX1278, SX1262, SX1268), Supreme, 1W | `.bin` |
| LilyGo T-Deck | T-Deck, T-Deck Plus, T-Deck Pro | `.bin` |
| LilyGo, others | LoRa32 V2.1, T3 S3 V1.3, T-Connect Pro, T-ETH-Elite | `.bin` |
| LilyGo nRF52 | T-Echo | `.uf2`, `.zip` |
| RAK WisBlock | RAK4631 | `.uf2`, `.zip` |
| Self-built | ESP32 or ESP32-S3 with Ebyte E22, Ebyte EoRa-S3-400TB, ESP32 LoRa-APRS, Faketec V4 | `.bin`; Faketec `.uf2`, `.zip` |

On the **E290**, the marking on the flat cable decides: `15-22243` needs `vision-master-e290.bin`, `FPC-7519revb` needs `vision-master-e290-otp.bin`. The files `E22_1262-DevKitC.bin` and `E22_1262_S3-DevKitC-1-N16R8.bin` are for 868 MHz.

### Which file fits my board?

Go by what is printed on the board or on the radio chip; the file name names the board. On the T-Beam the radio chip decides (SX1276/SX1278, SX1262 or SX1268).

| Board | File |
| --- | --- |
| Heltec WiFi LoRa 32 V2 / V3 / V4 | `heltec_wifi_lora_32_V2.bin` / `..._V3.bin` / `..._V4.bin` |
| Heltec Wireless Stick V3 / Wireless Tracker / Wireless Paper | `heltec_wireless_stick.bin` / `heltec_wireless_tracker.bin` / `wireless-paper.bin` |
| Heltec Vision Master E213 / E290 | `vision-master-e213.bin` / E290: see above |
| Heltec T114 | `heltec_t114` (`.uf2`, `.zip`) |
| T-Beam with SX1276 or SX1278 | `ttgo_tbeam.bin` |
| T-Beam with SX1262 / SX1268 | `ttgo_tbeam_SX1262.bin` / `ttgo_tbeam_SX1268.bin` |
| T-Beam Supreme / T-Beam 1W | `ttgo_tbeam_supreme.bin` / `T-Beam-1W.bin` |
| LoRa32 V2.1, also T3 V1.6.1 ("T-LoRa" in the web flasher) | `ttgo-lora32-v21.bin` |
| T3 S3 V1.3 (SX1262) | `T3_S3_V13.bin` |
| T-Deck / T-Deck Plus / T-Deck Pro | `t_deck.bin` / `t_deck_plus.bin` / `t_deck_pro.bin` |
| T-Connect Pro / T-ETH-Elite | `t_connect_pro.bin` / `T-ETH-ELITE_1262.bin` |
| T-Echo / RAK4631 / Faketec V4 | `t_echo` / `wiscore_rak4631` / `faketec_v4` (`.uf2`, `.zip`) |
| ESP32 DevKitC with E22: 433 / 868 MHz | `E22-DevKitC.bin` / `E22_1262-DevKitC.bin` |
| ESP32 DevKitC with E22 (433 MHz) and serial XML interface, without net console | `E22_XML-DevKitC.bin` |
| ESP32-S3 DevKitC with E22: SX1268 (433 MHz) / SX1262 (868 MHz) | `E22_1268_S3-DevKitC-1-N16R8.bin` / `E22_1262_S3-DevKitC-1-N16R8.bin` |
| Ebyte EoRa-S3-400TB | `EoRa-S3-400TB.bin` |
| ESP32 LoRa-APRS with E22 / RA-01 | `esp32-loraprs-e22.bin` / `esp32-loraprs-ra01.bin` |

On a running node, `--id` names board and build. A board that is missing here has no file of its own and does not run with the file of another; you can ask for it in an [issue on GitHub](https://github.com/icssw-org/MeshCom-Firmware/issues).

## 2. Installation

The easiest way is the web flasher in the browser. The command line and OTA updates are alternatives.

> ⚠️ 365 days after its build date a node stops transmitting and receiving. An update resets the period.

### ESP32: web flasher

1. Connect the antenna, then connect the module to the computer with a USB data cable.
2. Open [esptool.oevsv.at](https://esptool.oevsv.at/) in Chrome, Edge or Opera.
3. Select the exact board and confirm the serial port.
4. Flash and wait for the restart.

### RAK4631, T114, T-Echo, Faketec: UF2 file

1. Download the `.uf2` file for the board from the [GitHub releases](https://github.com/icssw-org/MeshCom-Firmware/releases).
2. Start the bootloader: if MeshCom is already running, the command `--dfu` is enough on all four boards. Otherwise double-click the button on the RAK4631 module.
3. Copy the file to the USB drive that appears. The module then restarts.

The [RAK WisBlock instructions](https://icssw.org/en/rak-wisblock-anleitung/) describe how to update the bootloader and erase the flash on the RAK.

### ESP32: command line

You need `esptool` (`pip install esptool`). For an update, the firmware file of your board from the GitHub releases at address `0xC0000` is enough, for example `heltec_wifi_lora_32_V3.bin`. This requires that the node has been installed with the web flasher once and already has the current memory layout with Safeboot. The settings are kept.

```
esptool.py -p <PORT> write_flash 0xC0000 heltec_wifi_lora_32_V3.bin
```

A full installation writes all five files:

| File | ESP32 | ESP32-S3 |
| --- | --- | --- |
| Bootloader | `0x1000`: `bootloader.bin` | `0x0000`: `bootloader-s3.bin` |
| Partition table | `0x8000`: `partitions.bin` | `0x8000`: `partitions.bin` |
| `otadata.bin` | `0xE000` | `0xE000` |
| Safeboot | `0x10000`: `safeboot.bin` | `0x10000`: `safeboot-s3.bin` |
| Firmware of the board | `0xC0000` | `0xC0000` |

Exceptions on the ESP32-S3:

- T-Deck, T-Deck Plus, T-Deck Pro, T-Connect Pro, T-ETH-Elite: `bootloader-s3-16.bin` and `partitions-16MB.bin`
- T3 S3 V1.3, EoRa-S3-400TB: `bootloader-s3-4.bin`

### Update over the network (ESP32)

1. Enter `--ota-update`, or press the OTA button in the web interface or the app. The node starts the update firmware (Safeboot).
2. Open the update page: `http://<CALLSIGN>.local` or the IP address of the node. If no WiFi is configured, with `--wifiap on`, or if the WiFi cannot be reached within 25 seconds, the node opens an access point without a password. It is named after the callsign, or `MeshCom-OTA` if no callsign is set; the page is then at `http://192.168.4.1`. No user name or password is asked for.
3. Upload the firmware file for the board.

Without an upload, the node returns to the previous firmware after about 3 minutes; then enter `--ota-update` again. If an upload breaks off partway, the node stays in the update firmware and you can try again.

The update page works over WiFi only. The T-ETH-Elite and T-Connect Pro cannot be reached over Ethernet during this time.

### Update from the release channel (ESP32)

With Internet access, the node can query the official releases itself. It reports new versions but does not install them on its own.

| Command | Effect |
| --- | --- |
| `--update check` | look for a new version |
| `--update install` | download the new version |
| `--update status` | show progress and result |
| `--update apply` | apply the downloaded version |

If the node reports `safeboot_too_old` or `bootloader_dio`, it must be flashed once with the web flasher.

If it reports `No connection to GitHub [tls -9984]`, update once by hand, with the web flasher or on the OTA page.

### Reset (ESP32)

> ⚠️ Both commands delete data permanently. Callsign, WiFi and position must then be entered again.

```
esptool.py --port <PORT> erase_region 0x009000 0x005000
esptool.py --port <PORT> erase_flash
```

The first line erases only the settings, the second the entire memory including the firmware.

### Common questions about updating

- **Do I have to erase?** No. Do not choose "Erase" in the web flasher when you update; only then are the settings kept. Erasing is needed only if other firmware ran before, the memory layout is very old or the settings are unusable.
- **Can I go back?** Yes, install the older file from the [GitHub releases](https://github.com/icssw-org/MeshCom-Firmware/releases) the same way. The settings can get lost, so save them first (web interface, Setup, "Config backup / restore", if your version offers it; the file contains the passwords in clear text).
- **nRF52 boards** (RAK4631, T114, T-Echo, Faketec) have no update over WiFi or over the mesh: `.uf2` over USB or, from close by, over Bluetooth with the Nordic DFU app.
- **The node does not start after the update:** flash it again over USB, see above.

## 3. First setup

Callsign and country are mandatory. The factory setting of the callsign is `XX0XXX-00`.

### Connecting to the node

- **USB console:** a terminal program such as PuTTY at 115200 baud on the COM port of the module. Commands start with `--` and end with the Enter key.
- **App:** Bluetooth, see [Connecting the app](#connecting-the-app).
- **Web interface:** only after the network has been set up, see chapter 5.

### Connecting the app

The connection is made inside the app, not in the phone's Bluetooth settings. The apps are on the [ICSSW app page](https://icssw.org/en/meshcom-app).

1. Switch on Bluetooth and, on Android, location.
2. Delete an old pairing with the node in the phone's settings.
3. Search for the node in the app and tap it. The factory code is `000000`.

Only one app can be connected at a time. After `--ble off`, Bluetooth still runs for 5 minutes after every restart; connect in that time and send `--ble on`.

- **WiFi password empty in the app:** the node never sends it back. If it has an IP address (web interface or `--wifiset`), name and password are right.
- **Android says "App not installed":** remove the old app first, then install again. The store app and the APK file are signed differently (as of 12/2026).

### Basic settings

1. Set the callsign, at most 9 characters including the SSID. The ICSSW recommends `-12` for gateways and `-1` upwards for clients.

   ```
   --setcall OE0XXX-1
   ```
2. Set the country. The code determines the radio parameters; `EU8` applies to Austria and most European countries. The old `EU` is stored as `EU8` automatically.

   ```
   --setctry EU8
   ```
3. Enter the position if the node has no GPS (decimal degrees, altitude in metres).

   ```
   --setlat 48.20800
   --setlon 16.37200
   --setalt 171
   ```

   With a GPS receiver, use `--gps on` instead.
4. Set the time zone, here Central European Time with daylight saving.

   ```
   --settz CET-1CEST,M3.5.0,M10.5.0/3
   ```
5. Set your own Bluetooth code, 100000 to 999999.

   ```
   --btcode 123456
   ```
6. Check with `--info`, `--pos` and `--lora`.

After the callsign or country has been set, the node restarts after about 15 seconds. Enter the next commands only after that. The T-Deck and T-Deck Plus do not restart by themselves; use `--reboot` there.

### Radio parameters by country

The hardware fixes the band: an 868 MHz module hardly transmits on 433 MHz and vice versa. 433 and 868 MHz networks do not hear each other by radio; they reach each other only through gateways. If the country falls back to `EU8` after a restart, the firmware is older than 4.40a.11.14.

All nodes of a network must use the same parameters. The coding rate is 4/6 everywhere.

| Code | Frequency (MHz) | Bandwidth (kHz) | SF |
| --- | --- | --- | --- |
| `EU8`, `EA`, `PL`, `US` | 433.175 | 250 | 11 |
| `ON` | 433.175 | 125 | 10 |
| `LA` | 433.925 | 125 | 10 |
| `UK`, `UK8` | 439.9125 | 125 | 10 |
| `435` | 435.750 | 250 | 11 |
| `VR2` | 435.775 | 250 | 11 |
| `436` | 436.250 | 250 | 11 |
| `442` | 442.000 | 250 | 11 |
| `868` | 869.525 | 250 | 11 |
| `915` | 906.875 | 250 | 11 |
| `MAN` | manual | manual | manual |

With `MAN`, the values from `--txfreq`, `--txbw`, `--txsf` and `--txcr` apply. The operator is responsible for using a permitted frequency and power.

### Function test

1. Enter `--sendpos`: the node sends its position immediately.
2. Enter `--mheard`: the list shows the stations heard in the last 12 hours.
3. If a gateway is in range, the node appears on the [MeshCom map](https://meshmap.oevsv.at/).

## 4. Operation

Messages go to everyone, to a group or directly to a callsign. The destination decides who sees them and whether reception is acknowledged.

### Sending messages

In the app and the web interface, the destination goes into the field for the direct message (DM): empty for everyone, otherwise a group number or a callsign with SSID. On the USB console every message starts with `::`, and the destination is in curly brackets.

| Destination | Input on the console |
| --- | --- |
| Everyone | `::Hello all` |
| Group 232 | `::{232}Hello OE` |
| Direct message | `::{OE0XXX-1}Hello` |

The text field of the web interface takes 149 bytes, slightly less for direct and group messages. An accented letter counts 2 bytes, an emoji usually 4.

### Delivery status in the web interface

| Symbol | Meaning |
| --- | --- |
| no symbol | not yet heard by any other node |
| ✓ | heard by another node |
| ☑ | acknowledged |
| ✗ | direct message not acknowledged after all repeats |
| ✉ | a store node is holding the direct message for the destination |

A group does not acknowledge reception. For messages to everyone and to groups, ☑ only means that a gateway has accepted the message, not that anyone has read it. For direct messages, ☑ comes from the recipient.

### Delivery status in the app

The app uses other symbols than the web interface: there the check mark only means "sent" (as of 12/2026).

| Symbol in the app | Meaning |
| --- | --- |
| check mark | sent |
| cloud | another station heard the message and passed it on |
| cloud with check mark | confirmed: by the recipient for direct messages, otherwise by a gateway |
| crossed-out cloud | direct messages only: no confirmation after six minutes; it may still have arrived |

A direct message goes out up to four times, about 40 seconds apart. A line like `OE0XXX-1 :ack358` is the receipt for your own direct message, not a text from the other station. It appears on gateways when the receipt comes over the server.

### Groups

You can subscribe to up to six groups, separated by semicolons:

```
--setgrc 232;2321;20;9
```

Without an entry, the node shows all groups. Messages to everyone and direct messages are shown regardless of the group list; `--nomsgall on` hides messages to everyone. `--setgrc` without a value deletes the list; `--info` shows it.

- A group ("talkgroup" in some networks) is a number from 1 to 99999. You do not register anywhere, you just enter the number.
- There are no wildcards such as `222*`.
- `--setgrc` drops or shortens invalid values without an error message; check the result with `--info`.

| Group | Area |
| --- | --- |
| 9 | local, over radio only, not via the server |
| 91 to 99 | local: the server does not pass them on (as of 12/2026) |
| 10 | German-speaking, worldwide |
| 20 | Germany, Austria, Switzerland |
| 232 | Austria |
| 2321 to 2329 | OE1 to OE9 |
| 262 | Germany |
| 26200 to 26299 | regional groups in Germany |

The full list is on the [ICSSW group page](https://icssw.org/en/grc-gruppen-call).

### How long are messages kept?

Only briefly: the node holds a small list in memory, in which positions and acknowledgements also push out older messages. A restart clears it. The web interface keeps up to 200 messages while the page stays open in the browser. A [store node](#store-node) keeps direct messages for others, it is not an archive.

### Messages from and to APRS

The server does this, not the firmware (as of 12/2026, [ICSSW: Unified Messaging](https://icssw.org/en/unified-messaging/)):

- **MeshCom to APRS:** a direct message to the APRS callsign, with the text starting with `APRS:`, for example `APRS:Hello`.
- **APRS to MeshCom:** a message to the full callsign with SSID; the node must be shown as online in the server's dashboard. This does not work for groups.

### Button on the device

By default the button is active only on the T-Beam (SX1278, SX1262, SX1268, Supreme) and the Heltec V3. On all other boards, including the T-Beam 1W, enter `--button on` first.

| Action | Most boards | T114 and T-Echo |
| --- | --- | --- |
| 1 × short | next message or status page | next page |
| 2 × short | send position | display on or off |
| 3 × short | track mode on or off | track mode on or off |
| Long | display on/off or deep sleep, depending on the board | T114: deep sleep; T-Echo: power off |

A long press means deep sleep on the Heltec V3, V4, Wireless Tracker, Wireless Paper, E213 and LoRa32 V2.1. On the E290 it only redraws the display. On the T-Beam it switches the display; after 3 seconds deep sleep follows.

### Position and track mode

- `--postime 1800` sends the position every 1800 seconds. 300 to 86400 is allowed; `0` restores the default of 30 minutes. This applies only while GPS is off (`--gps off`); with GPS on the node sends every 30 minutes. On the RAK4631, T114, T-Echo and Faketec, enter `--postime` only after `--gps off` or `--track off`, or restart the node afterwards.
- `--posprec 1` rounds your own position to one arc minute, `--posprec exact` sends it exactly.
- `--track on` sends positions depending on movement (SmartBeaconing) on the LoRa APRS frequency. In addition, a position goes into the MeshCom network at most every 5 minutes. Without a GPS fix, with country code `868` and on the LoRa32 V2.1 the node sends only in the MeshCom network. The LoRa APRS frequency in the 433 MHz band is 433.775 MHz: a LoRa APRS iGate hears these transmissions, a MeshCom node does not.

> ⚠️ In track mode the node receives MeshCom less well and messages can be lost. Leave it off on fixed nodes and gateways.

## 5. Network, gateway and HAMNET

A network connection is needed only for the web interface, the gateway and network services. Pure radio operation does not need one. ESP32 boards use WiFi, the T-ETH-Elite and T-Connect Pro also Ethernet (switch it on with `--netmode eth`), and the RAK4631 an Ethernet module (RAK13800).

### WiFi and web interface (ESP32)

```
--setssid MyWiFi
--setpwd MyPassword
--webserver on
--webpwd WebPassword
--reboot
```

If the node restarts by itself in between, enter the remaining commands afterwards. On the same network the page opens at `http://<IP address>`; `--wifiset` shows the address.

Where there is no WiFi, `--wifiap on` opens the node's own access point, named after the callsign, with the page at `http://192.168.4.1`. The access point has no password and switches gateway operation off.

**No IP address although the WiFi name is right?**

- 2.4 GHz only; the boards cannot use 5 GHz.
- Set `--setssid` and `--setpwd` (for an open network only `--setssid`), then restart. Without a callsign the node does not join.
- The router must allow WPA2; "WPA3 only" or required PMF locks the node out.
- From 4.41a the page also opens by a DNS name; versions 4.40a.10.28 to 4.40a.12.02 may answer "403" to that.

Among other things, the web interface contains info, messages, weather, position, heard stations (MHeard), paths, neighbours, spectrum, remote management and setup.

### Setting up a gateway

What others call an "iGate" is a gateway in MeshCom. Relaying over radio (repeater, digi) stays on.

1. Set up WiFi or Ethernet. T-ETH-Elite and T-Connect Pro use WiFi by default; `--netmode eth` switches to Ethernet, `--netmode wifi` switches back. The node restarts each time.
2. Choose the server: `--gateway srv OE`. If the gateway is already on, the node then restarts.
3. Choose the network: `--setnet auto`. If its own address is 44.x.x.x the node uses HAMNET, otherwise the Internet. `hamnet` or `inet` sets the network permanently. The node then restarts (not the T-Deck and T-Deck Plus); wait for that before the next command.
4. Switch the gateway on: `--gateway on`, then `--reboot`.
5. Check in the [MeshCom dashboard](https://meshcom.oevsv.at) that the node appears.

| Code | Server | Internet | HAMNET |
| --- | --- | --- | --- |
| `OE` | Austria and worldwide (default) | meshcom.oevsv.at | 44.143.8.143 |
| `DL` | Germany | meshcom.hamnet.network | via `HC` |
| `HC` | Hamcloud | via `DL` | 44.148.230.197 |
| `HB` | Switzerland | meshcom.emcomm.ch | 44.142.42.59 |
| `IT` | Italy | meshcom.dig-italia.it | none |
| `SP` | Poland | sp.meshcom.pl | none |
| `PA` | Netherlands | 44.137.42.40 | 44.137.42.40 |
| `TT` | test server | 89.185.97.35 | 44.143.8.141 |

**PA with v4.41a.12.24:** this version knows only the HAMNET address for PA. On a normal home network also set `--setnet hamnet`, otherwise the node shows the server address 0.0.0.0. Enter `--setnet auto` before you change to another server.

In the app, tap the green check mark after choosing the server, otherwise the app sends `OE` whatever the list shows (app 4.31, as of 12/2026).

**Is the server down?** `--info` shows in the `Server:` line whether it has answered in the last 65 seconds. If not, check your own Internet or HAMNET connection first, then the server's dashboard. Radio operation goes on; the node retries by itself and does not switch to another server, see [When does a gateway count as connected?](handbuch/05-netzwerk-und-gateway.md#wann-gilt-ein-gateway-als-verbunden) (German).

The node talks to the server over UDP port 1990. With `--gateway nopos` the gateway does not forward positions; `--gateway pos` reverses this.

### Fixed IP address

```
--setownip 192.168.1.50
--setownms 255.255.255.0
--setowngw 192.168.1.1
--setowndns 192.168.1.1
```

These are example values for a home network. In HAMNET, use the addresses assigned by the responsible coordinator.

### Other network services

| Service | Port | Switch on | Purpose |
| --- | --- | --- | --- |
| Net console | TCP 2323 | `--netconsole on` | console over the network (ESP32) |
| KISS | TCP 8001 | `--kiss on` | connecting APRS programs (ESP32) |
| AppLink | TCP 8002 | first `--passwd <password>`, then `--applink on` | app over the LAN instead of Bluetooth |
| External UDP | UDP 1799 | `--extudpip <IP>`, then `--extudp on` | messages and measured values as JSON |

Not every board has all services. On the RAK4631, AppLink and external UDP exclude each other. Without `--passwd` the net console is open to anyone, and AppLink cannot be switched on.

Once `--passwd` is set, a plain telnet program cannot log in to the net console; use `python3 tools/hmac_connect.py <IP address> --ask` from the firmware repository.

### Passwords and remote management

There are three separate credentials:

| For | Command | Length | Forgotten? |
| --- | --- | --- | --- |
| Bluetooth | `--btcode` | 6 digits | set a new one over USB; `000000` switches protection off |
| Web interface | `--webpwd` | up to 19 characters | set a new one over USB or the app; `none` removes it |
| Net console, AppLink, remote management, KISS (with `--kiss auth on`) | `--passwd` | up to 14 characters | set a new one over USB or the app; `none` removes it |

The update page (OTA) asks for no password.

Once `--passwd` is set, `--remotemgmt on` allows remote management over radio. You enter commands on the "Remote" page of your own node, together with the password of the target node. They are signed, not encrypted, and only a fixed selection is allowed, for example restart, transmit power and gateway on or off. `--rmstrictsecurity on` (optional, off by default) locks out senders after failed attempts.

> ⚠️ Use these services only on your own network or in HAMNET, and never expose them to the Internet. The connections are not encrypted.

## 6. Sensors and additional functions

Sensors are switched on individually; their values are sent with the position or as telemetry. `--help` shows which sensors a board supports.

### Sensors

| Sensor | Measures | Command |
| --- | --- | --- |
| BME280 | temperature, humidity, pressure | `--bme on` |
| BMP280 | temperature, pressure | `--bmp on` |
| BMP390 | temperature, pressure | `--390 on` |
| BME680 | temperature, humidity, pressure, gas | `--680 on` |
| CCS811 | CO₂ equivalent | `--811 on` |
| AHT20, SHT21 | temperature, humidity | `--aht20 on`, `--sht21 on` |
| DS18B20, DHT11, DHT22 | temperature, DHT also humidity | `--onewire on`, for DHT also `--dht 11` or `--dht 22` |
| INA226 | voltage, current | `--ina226 on` |
| LTR390 (ESP32 only, not on e-paper boards or T-Deck Pro) | UV index | `--uv on` |
| Anemometer (ESP32 only, not on e-paper boards or T-Deck Pro) | wind speed | `--wind on` |

`--showI2C` lists connected I²C devices, `--weather` shows the current values. Correct deviations with `--tempoff in 1.5` (indoor) or `--tempoff out 1.5` (outdoor).

**Wiring (I²C).** Power the sensor from 3.3 V and connect it to SDA and SCL of the board.

The SDA and SCL pins of every board, and which sensors its firmware lacks: [pin table](handbuch/07-sensoren-telemetrie-wetter.md#sensor-anschließen) (German).

**Sensor not found:**

1. `--showI2C` shows whether anything answers at the address. If not, check power, SDA and SCL.
2. Switch the sensor on with its command.
3. `--wx` shows `found` or `error` after the sensor; for the INA226 only `on` or `off`, where `off` right after switching it on means not found.

Addresses: BME280 at 0x76 (T-Echo: 0x77), BMP280 at 0x77, BME680 at 0x76 or 0x77, BMP390 at 0x77, AHT20 at 0x38, INA226 at 0x40. If a BME280 or BMP280 is at the other address, use the other command: `--bme on` searches at 0x76, `--bmp on` at 0x77; the node recognises the sensor type itself. A BME680 cannot be used together with a BME280 or BMP280.

### Weather station on APRS-IS (ESP32)

With WiFi and Internet, the node reports its weather values directly to APRS-IS. The weather station needs its own callsign with SSID, different from the node.

```
--aprswxcall OE0XXX-13
--aprsis pass 12345
--aprswxint 10
--aprswx on
```

### Store node

A store node keeps direct messages for stations that cannot be reached at the moment. `--store own`, `list` or `heard` determines for whom; `--storetime` sets 1 to 168 hours, `--mbox` shows the contents. `list` uses the callsigns from `--storecall`. The mailbox exists only on ESP32-S3 boards and on the RAK4631, T114, T-Echo and Faketec, not on boards with the classic ESP32 such as the T-Beam (SX1278, SX1262, SX1268), LoRa32 V2.1 and Heltec V2.

### Battery and power saving

- `--lowpower on` lowers the CPU clock to 80 MHz (ESP32, not T-Deck and T-Deck Plus), on older boards after a restart. Heltec V3, Wireless Stick V3, Wireless Paper, E22 with ESP32-S3, LoRa32 V2.1 and T-Beam (SX1278, SX1262, SX1268) also sleep between packets while WiFi and GPS are off; LoRa32 and T-Beam only if Bluetooth is off too.
- `--ble off` and `--wifi off` switch off radio parts. Bluetooth still runs for 5 minutes after every restart and so remains available as a way in. If no other way in would remain, the node refuses; `--ble off confirm` or `--wifi off confirm` switches off anyway.
- `--display off` switches the display off. Incoming messages wake it, unless `--msgwake off` is set.
- `--maxv 4.12` sets the voltage that counts as 100 %.

On the **T-Beam 1W**, the firmware limits the transmit power setting according to the supply: 19 dBm with a battery at 7.2 V or more, 18 dBm below that, 16 dBm without a battery. The amplifier comes after that, so the output power is correspondingly higher (measured at about 32 dBm with setting 19).

### Beeper

A connected beeper signals messages, and direct messages with the callsign in Morse code. On ESP32 boards, set the pin first: `--beep pin <GPIO>`, then `--beep on`. The T-Deck and T-Deck Plus have their own sounds; `--mute on` silences them.

## 7. Command reference

This selection covers normal operation. `--help` on the console prints the full list for your board.

### Show

| Command | Shows |
| --- | --- |
| `--info` | node, firmware, basic data |
| `--pos` | position and time |
| `--lora` | radio parameters |
| `--mheard` | heard stations, 12 hours |
| `--path` | paths per sender |
| `--neighbours` | neighbour matrix |
| `--weather` | temperature, humidity, pressure |
| `--nodeset`, `--wifiset`, `--seset`, `--aprsset` | settings for node, network, sensors, APRS |

### Node

| Command | Effect |
| --- | --- |
| `--setcall <callsign>` | callsign with SSID, restarts |
| `--setname <name>` | name of the operator |
| `--setctry <code>` | country and radio parameters, restarts |
| `--setgrc <n;n;…>` | up to six groups |
| `--settz <rule>` | time zone with daylight saving |
| `--utcoff <hours>` | fixed offset from UTC, clears `--settz` |
| `--btcode <code>` | Bluetooth code, `000000` switches protection off |
| `--reboot` | restart |
| `--deepsleep` | deep sleep |
| `--cleanflash` | erases all settings, restarts |

### Radio and mesh

| Command | Effect |
| --- | --- |
| `--txpower <dBm>` | transmit power, range depends on the board |
| `--mesh on/off` | relay messages from others |
| `--maxhop 1-6` | reach of your own texts in hops, default 4 |
| `--blockcall <list>` | block callsigns, replaces the whole list; `none` clears it |
| `--sendpos` | send position immediately |
| `--sendhey` | send HEY beacon immediately |
| `--spectrum` | scan the spectrum (most ESP32 boards with SX126x; not Heltec V4, EoRa-S3-400TB, E22 with ESP32-S3, T-Deck Pro, T5 E-Paper) |

### APRS and position

| Command | Effect |
| --- | --- |
| `--setlat`, `--setlon`, `--setalt` | fixed position and altitude |
| `--gps on/off` | GPS receiver |
| `--track on/off` | SmartBeaconing |
| `--postime <s>` | position interval |
| `--symid <character>`, `--symcd <character>` | APRS symbol table and symbol |
| `--aprscomment <text>` | comment, 25 bytes go on air |

### Network

| Command | Effect |
| --- | --- |
| `--setssid`, `--setpwd` | WiFi credentials, `none` clears |
| `--wifiap on/off` | own access point |
| `--webserver on/off` | web interface |
| `--webpwd <password>` | password of the web interface |
| `--gateway on/off` | gateway operation |
| `--gateway srv <code>` | gateway server |
| `--setnet auto/inet/hamnet` | network to the server |
| `--passwd <password>` | node password for network services and remote management |

Some protocol values are fixed in release versions and cannot be changed, for example `--shortpath`, `--pingtime` and `--nbrrelay`. The node then answers with `[ERR];locked`.

## 8. Troubleshooting

`--info`, `--lora` and `--mheard` clear up most problems. The most frequent ones are at the top.

| Problem | Check |
| --- | --- |
| Update is refused | charge the battery; for `safeboot_too_old` or `bootloader_dio` use the web flasher. More [questions about updating](#common-questions-about-updating) |
| Node missing on the map | [check position and gateway](#node-missing-on-the-map) |
| No stations in `--mheard`, nobody hears me | [check reception, transmission and antenna](#i-hear-nobody-nobody-hears-me) |
| WiFi without IP address | 2.4 GHz, name and password, WPA2, see [WiFi](#wifi-and-web-interface-esp32) |
| Web interface not reachable | `--webserver on`, WiFi credentials, restart, IP address with `--wifiset` |
| Gateway not in the dashboard | `--gateway on`, server and `--setnet`, UDP port 1990 in the firewall, `Server:` line in `--info`, see [gateway](#setting-up-a-gateway) |
| GPS finds no position | `--pos` shows for example `SAT: 7 - fix - HDOP 1.4`; `nofix` means no usable position yet. It counts only with more than 5 satellites and HDOP below 6 (RAK4631 and Faketec: more than 4, below 3; there HDOP is shown times 100, so 140 means 1.4). Wait several minutes under open sky |
| App does not pair | connect inside the app, delete the old pairing, Bluetooth code, `--ble on`, only one app, see [Connecting the app](#connecting-the-app) |
| Display dark or unreadable | `--display on`; on OLED `--contrast 1-255`; ghosting on the E290 usually means the [wrong file](handbuch/08-geraete-und-stromsparen.md#e-paper-boards) (German); characters the font lacks (such as Polish letters) are replaced |
| Command is refused or has no effect | start with two hyphens `--` without a space between them and end with Enter; repeat commands dropped during transmission; `--help` lists the commands of the board |
| Callsign is refused | at most 9 characters including SSID, written like `OE0XXX-1` |
| Message is not sent | start with `::` on the console; not to your own callsign |
| Group stays empty | group list in `--setgrc`; group 9 runs over radio only |
| Wrong time | set `--settz`; the time comes from GPS, network or radio |
| `No connection to GitHub` with `tls -9984` | version v4.41a.12.24 and older do not know GitHub's new certificate, mainly on boards without PSRAM such as the Heltec V3. Update once with the web flasher or `--ota-update` to a version newer than v4.41a.12.24; a restart does not help |

### Node missing on the map

- Without a stored position and without a GPS fix the node sends no position. Check with `--pos`, send with `--sendpos`.
- A gateway connected to the server must hear the node. Positions travel 2 hops at most.
- The first position goes out 100 to 130 seconds after the start, then every 30 minutes by default. If the node has neither a stored position nor a GPS fix by then, the next attempt follows only after that interval; once there is a fix, use `--sendpos`.
- With `--gateway off` the node still transmits by radio but appears only if another gateway hears it. "HF-only" on the MeshCom map means: not a gateway (as of 12/2026).
- For a coarser position see `--posprec` under [Position and track mode](#position-and-track-mode).

### I hear nobody, nobody hears me

1. **Does the node receive?** `--mheard` and the `RXSIL` line in `--info`, see [checking reception](handbuch/04-funk-und-mesh.md#empfang-prüfen) (German).
2. **Does it transmit?** `--sendpos`, or send a message to group 9. A ✓ in the web interface means that another node has heard it.
3. **Is anyone in range?** Look at the [MeshCom map](https://meshmap.oevsv.at/). Then improve the antenna: right band, vertical, outdoors and high, short cable. This does more than transmit power.

### Report a problem

Please report errors as an [issue on GitHub](https://github.com/icssw-org/MeshCom-Firmware/issues), with:

- version and build date, board and radio chip, output of `--info`
- what is switched on (gateway, GPS, sensors) and how it was flashed (with or without erase)
- for Bluetooth faults, phone and app version
- the steps leading to the fault
- a log as a text file, recorded at 115200 baud with the web flasher or a terminal program

Remove passwords, the Bluetooth code (line `BTCODE`), callsigns of others and positions first.

## Sources

- [MeshCom firmware on GitHub](https://github.com/icssw-org/MeshCom-Firmware): README, documents in `docs/` and source code, commit `c009a43` of 30 Dec 2026
- [ICSSW: MeshCom 4.0 instructions](https://icssw.org/en/meshcom-4-0-anleitungen/)
- [ICSSW: groups](https://icssw.org/en/grc-gruppen-call)
- [ICSSW: remote management](https://icssw.org/en/remote-fernverwaltung/)
- [MeshCom app manual (PDF, German)](https://icssw.org/wp-content/uploads/2025/03/MeshCom-App-Manual-German.pdf)

The information on commands comes from the source code and has not been tried out on a node.
