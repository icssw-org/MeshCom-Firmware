# MeshCom Firmware – User Manual

As of: 30 Dec 2026 · Firmware 4.41a · [Deutsche Fassung](BENUTZERHANDBUCH.md)

MeshCom carries short text messages, positions and measured values over LoRa radio modules in the 70 cm amateur radio band, without a mobile network and, if you wish, without the Internet. This manual applies to firmware 4.41a (development branch `dev`, as of 28 Dec 2026). It is written for radio amateurs who set up and operate a node.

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

> ⚠️ Connect the antenna first, then switch on. Transmitting without an antenna can destroy the power amplifier.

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

On the **E290**, the marking on the flat cable decides: `15-22243` needs `vision-master-e290.bin`, `FPC-7519revb` needs `vision-master-e290-otp.bin`. The builds `E22_1262-DevKitC` and `E22_1262_S3-DevKitC` are for 868 MHz.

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
2. Start the bootloader: on the RAK4631, double-click the button on the module. If MeshCom is already running, the command `--dfu` works too.
3. Copy the file to the USB drive that appears. The module then restarts.

The [RAK WisBlock instructions](https://icssw.org/en/rak-wisblock-anleitung/) describe how to update the bootloader and erase the flash on the RAK.

### ESP32: command line

You need `esptool` (`pip install esptool`). For a plain update, `firmware.bin` at address `0xC0000` is enough.

| File | ESP32 | ESP32-S3 |
| --- | --- | --- |
| Bootloader | `0x1000` | `0x0000` |
| `partitions.bin` | `0x8000` | `0x8000` |
| `otadata.bin` | `0xE000` | `0xE000` |
| `safeboot.bin` or `safeboot-s3.bin` | `0x10000` | `0x10000` |
| `firmware.bin` | `0xC0000` | `0xC0000` |

```
esptool.py -p <PORT> write_flash 0xC0000 firmware.bin
```

### Update over the network (ESP32)

1. Enter `--ota-update`, or press the OTA button in the web interface or the app. The node starts the update firmware (Safeboot).
2. Open the update page: `http://<CALLSIGN>.local` or the IP address of the node. If no WiFi is configured, the node opens the access point `MeshCom-OTA`; the page is then at `http://192.168.4.1`.
3. Upload the firmware file for the board.

If the upload fails, the node stays in the update firmware and you can try again.

### Update from the release channel (ESP32)

With Internet access, the node can query the official releases itself. It reports new versions but does not install them on its own.

| Command | Effect |
| --- | --- |
| `--update check` | look for a new version |
| `--update install` | download the new version |
| `--update status` | show progress and result |
| `--update apply` | apply the downloaded version |

If the node reports `safeboot_too_old` or `bootloader_dio`, it must be flashed once with the web flasher.

### Reset (ESP32)

> ⚠️ Both commands delete data permanently. Callsign, WiFi and position must then be entered again.

```
esptool.py --port <PORT> erase_region 0x009000 0x005000
esptool.py --port <PORT> erase_flash
```

The first line erases only the settings, the second the entire memory including the firmware.

## 3. First setup

Callsign and country are mandatory. The factory setting of the callsign is `XX0XXX-00`.

### Connecting to the node

- **USB console:** a terminal program such as PuTTY at 115200 baud on the COM port of the module. Commands start with `--` and end with the Enter key.
- **App:** switch on Bluetooth, search for nodes in the app and pair. The factory code is `000000`. The apps are on the [ICSSW app page](https://icssw.org/en/meshcom-app).
- **Web interface:** only after the network has been set up, see chapter 5.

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

The text field of the web interface takes 149 characters. Accented letters and emojis take more space than plain letters.

### Delivery status in the web interface

| Symbol | Meaning |
| --- | --- |
| no symbol | not yet heard by any other node |
| ✓ | heard by another node |
| ☑ | acknowledged |
| ✗ | direct message not acknowledged after all repeats |
| ✉ | a store node is holding the direct message for the destination |

A group does not acknowledge reception. There, acceptance by a gateway is the last feedback you get.

### Groups

You can subscribe to up to six groups, separated by semicolons:

```
--setgrc 232;2321;20;9
```

Without an entry, the node shows all groups. Messages to everyone and direct messages are always shown.

| Group | Area |
| --- | --- |
| 9 | local, over radio only, not via the server |
| 10 | German-speaking, worldwide |
| 20 | Germany, Austria, Switzerland |
| 232 | Austria |
| 2321 to 2329 | OE1 to OE9 |
| 262 | Germany |
| 26200 to 26299 | regional groups in Germany |

The full list is on the [ICSSW group page](https://icssw.org/en/grc-gruppen-call).

### Button on the device

| Action | Most boards | T114 and T-Echo |
| --- | --- | --- |
| 1 × short | next message or status page | next page |
| 2 × short | send position | display on or off |
| 3 × short | track mode on or off | track mode on or off |
| Long | display on/off or deep sleep, depending on the board | T114: deep sleep; T-Echo: power off |

A long press means deep sleep on the Heltec V2, V3, V4, Wireless Tracker, Wireless Paper, E213 and LoRa32 V2.1. On the T-Beam it switches the display; after 3 seconds deep sleep follows. If the button does not respond, set `--button on`.

### Position and track mode

- `--postime 1800` sends the position every 1800 seconds. 300 to 86400 is allowed; `0` restores the default of 30 minutes.
- `--posprec 1` rounds your own position to one arc minute, `--posprec exact` sends it exactly.
- `--track on` sends positions depending on movement (SmartBeaconing) on the LoRa APRS frequency.

> ⚠️ In track mode the node receives MeshCom less well and messages can be lost. Leave it off on fixed nodes and gateways.

## 5. Network, gateway and HAMNET

A network connection is needed only for the web interface, the gateway and network services. Pure radio operation does not need one. ESP32 boards use WiFi, the T-ETH-Elite and T-Connect Pro also Ethernet, and the RAK4631 an Ethernet module (RAK13800).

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

Among other things, the web interface contains info, messages, weather, position, heard stations (MHeard), paths, neighbours, spectrum, remote management and setup.

### Setting up a gateway

1. Set up WiFi or Ethernet.
2. Choose the server: `--gateway srv OE`. If the gateway is already on, the node then restarts.
3. Choose the network: `--setnet auto`. If its own address is 44.x.x.x the node uses HAMNET, otherwise the Internet. `hamnet` or `inet` sets the network permanently.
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
| AppLink | TCP 8002 | `--applink on` | app over the LAN instead of Bluetooth |
| External UDP | UDP 1799 | `--extudpip <IP>`, then `--extudp on` | messages and measured values as JSON |

Not every board has all services. On the RAK4631, AppLink and external UDP exclude each other.

### Passwords and remote management

There are three separate credentials:

- `--btcode` protects the Bluetooth connection.
- `--webpwd` protects the web interface.
- `--passwd` (at most 14 characters) protects the net console, AppLink and remote management, and also KISS with `--kiss auth on`.

Once `--passwd` is set, `--remotemgmt on` allows remote management over radio. You enter commands on the "Remote" page of your own node, together with the password of the target node. They are signed, not encrypted, and only a fixed selection is allowed, for example restart, transmit power and gateway on or off. `--rmstrictsecurity on` locks out senders after failed attempts.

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
| LTR390 | UV index | `--uv on` |
| Anemometer | wind speed | `--wind on` |

`--showI2C` lists connected I²C devices, `--weather` shows the current values. Correct deviations with `--tempoff in 1.5` (indoor) or `--tempoff out 1.5` (outdoor).

### Weather station on APRS-IS (ESP32)

With WiFi and Internet, the node reports its weather values directly to APRS-IS. The weather station needs its own callsign with SSID, different from the node.

```
--aprswxcall OE0XXX-13
--aprsis pass 12345
--aprswxint 10
--aprswx on
```

### Store node

A store node keeps direct messages for stations that cannot be reached at the moment. `--store own`, `list` or `heard` determines for whom; `--storetime` sets 1 to 168 hours, `--mbox` shows the contents.

### Battery and power saving

- `--lowpower on` lowers the CPU clock (ESP32), on older boards after a restart.
- `--ble off` and `--wifi off` switch off radio parts. Bluetooth still runs for 5 minutes after every restart and so remains available as a way in.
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
| `--blockcall <list>` | block callsigns, `none` clears the list |
| `--sendpos` | send position immediately |
| `--sendhey` | send HEY beacon immediately |
| `--spectrum` | scan the spectrum |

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

`--info`, `--lora` and `--mheard` clear up most problems.

| Problem | Check |
| --- | --- |
| No stations in `--mheard` | antenna, country code with `--lora`, correct firmware for board and band |
| Callsign is refused | at most 9 characters including SSID, written like `OE0XXX-1` |
| Message is not sent | start with `::` on the console; not to your own callsign |
| Console command has no effect | start with `--` and end with Enter; repeat commands dropped during transmission |
| Group stays empty | group list in `--setgrc`; group 9 runs over radio only |
| Web interface not reachable | `--webserver on`, WiFi credentials, restart, IP address with `--wifiset` |
| App does not pair | Bluetooth code; `--ble on`; only one app can be connected |
| Gateway not in the dashboard | `--gateway on`, server and `--setnet`, UDP port 1990 in the firewall |
| Wrong time | set `--settz`; the time comes from GPS, network or radio |
| Update is refused | charge the battery; for `safeboot_too_old` or `bootloader_dio` use the web flasher |

Please report errors as an [issue on GitHub](https://github.com/icssw-org/MeshCom-Firmware/issues), with the board, firmware version and the output of `--info`. Remove passwords first.

## Sources

- [MeshCom firmware on GitHub](https://github.com/icssw-org/MeshCom-Firmware): README, documents in `docs/` and source code, commit `e5052ef` of 28 Dec 2026
- [ICSSW: MeshCom 4.0 instructions](https://icssw.org/en/meshcom-4-0-anleitungen/)
- [ICSSW: groups](https://icssw.org/en/grc-gruppen-call)
- [ICSSW: remote management](https://icssw.org/en/remote-fernverwaltung/)
- [MeshCom app manual (PDF, German)](https://icssw.org/wp-content/uploads/2025/03/MeshCom-App-Manual-German.pdf)

The information on commands comes from the source code and has not been tried out on a node.
