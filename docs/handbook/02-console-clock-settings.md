# Console, time and settings

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · as of 31 Dec 2026 · Firmware 4.41a (`dev`)

In-depth chapter to [Chapter 3, First setup](../USER_MANUAL.md#3-first-setup).

## How the console behaves

- **Automatic restart:** after `--setcall`, `--setctry` and `--setnet` the node restarts by itself after 5 to 15 seconds. After `--setssid` and `--setpwd` it does so only if network name and password are both set or both empty; so for an open WiFi enter `--reboot`. With `--setcall` and `--setnet` it does not announce this. T-Deck and T-Deck Plus do not restart by themselves: enter `--reboot` there. `--info` shows `REBOOT pending in N s`. If you paste many lines one after another, you see several restarts; this is not a boot loop ([#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)).
- **Dropped commands:** if the node is transmitting on LoRa at that moment, a command from the USB console is lost. The message is `command dropped while LoRa was transmitting`. Then repeat the command ([#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)).
- **Invalid values** are rejected with a reason, in the app too. The old value remains ([#1404](https://github.com/icssw-org/MeshCom-Firmware/pull/1404), [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **Dash instead of `--`:** phone keyboards often turn two hyphens into one long dash. The firmware recognises this at the start of a line ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- **Opening the USB console** restarts some boards, for example the Heltec V3.
- **Your own transmissions:** `--sendpos`, `--sendtele`, `--sendtrack` and `--sendhey` transmit at most every 30 seconds ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).

## Callsign

- The callsign is stored as you entered it. Leading zeros of the SSID are removed: `-01` becomes `-1`, `-0` is removed completely ([#1149](https://github.com/icssw-org/MeshCom-Firmware/pull/1149)). Every node needs its own SSID, for example `-1`.
- Setting the same callsign again does not cause a restart ([#1165](https://github.com/icssw-org/MeshCom-Firmware/pull/1165)).
- Callsigns with a country prefix such as `SV/OE0XXX` are rejected ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Country

- Since [#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349), `EU` is treated as `EU8`. The preamble is therefore 8 instead of 32 symbols long; frequency, bandwidth, spreading factor and coding rate stay the same.
- With `868` and `MAN` the firmware checks the distance to the band edge and states it when it rejects a value ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

## Time

The node takes the time from several sources. The better source has priority:

1. GPS with a valid position
2. NTP over the network
3. App, real-time clock chip
4. Time beacons `{CET}` of other nodes over radio

- **Time beacons** no longer jump backwards when different gateways differ slightly. A jump forward of more than 10 minutes needs two matching beacons ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316), [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **Your own NTP server:** `--setownntp <IP>`, for example in HAMNET.
- **Time zone:** `--settz` switches between summer and winter time by itself. `--utcoff` sets a fixed offset and deletes the rule ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207)). Some apps send `--utcoff` when they synchronise the time. If the time jumps by one hour in summer or winter, check this first.

## Passwords and privacy

- `--info` and `--dumpsettings` show passwords masked ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)). The configuration export of the web interface contains them in clear text.
- `--posprec 0.01`, `0.1`, `1` or `10` rounds your own position to that many arc minutes. This applies to beacon, track and APRS-IS weather ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). One arc minute is about 1.9 km in north-south direction.

## Saving and transferring settings

**The web interface saves most settings to a file and reads them back in.** This works on ESP32 boards and on the RAK4631 with Ethernet.

1. On the "Setup" page, open the card "Config backup / restore".
2. Save: "download" downloads the file `meshcom-<callsign>.json`.
3. Restore: choose the file, press "restore" and confirm. The node checks the file, replaces its settings and restarts.

- The file contains the passwords for WiFi, web interface and node and the Bluetooth code in clear text. Keep it safe and do not pass it on.
- **Not in the file** and to be set again after erasing: store node (`--store…`), block list, beeper (`--beep…`), DHT type, UV and wind sensor, weather station on APRS-IS including passcode, `--gpiocontrol`, `--lowbattsleep`, `--lowpower`, `--wifi`, `--ble` and display and sounds of the T-Deck. Note these values beforehand.
- **Transferring to a second node:** the file also contains callsign, name, position and a fixed IP address. Leave the first node switched off until the second one has its own callsign (`--setcall`) and, if applicable, its own address. Then also adjust name, position and a callsign set with `--setudpcall`.
- It is best to transfer between identical boards with identical firmware. If the structure of the file does not match the firmware, or a value does not match the board, the node rejects it.
- T114, T-Echo, Faketec and RAK4631 without Ethernet have no web interface. Note down the settings there.

## Erasing everything

Since [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453), `--cleanflash` really deletes all settings, including WiFi data and passwords. Only the message counters remain. After that, setup starts again at [Chapter 3](../USER_MANUAL.md#basic-settings).

---

← [Keeping the firmware up to date](01-firmware-update.md) · [User Manual](../USER_MANUAL.md) · [Messages, delivery and store nodes](03-messages-and-store-node.md) →
