# Devices, display and power saving

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · As of: 31 Dec 2026 · Firmware 4.41a (`dev`)

In-depth chapter for the sections [Button on the device](../USER_MANUAL.md#button-on-the-device), [Battery and power saving](../USER_MANUAL.md#battery-and-power-saving) and [Beeper](../USER_MANUAL.md#beeper).

## Power saving

Since [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453) every consumer has its own switch, which also applies after a restart.

| Command | Effect |
| --- | --- |
| `--wifi off` | WiFi off, and with it web interface and gateway |
| `--ble off` | Bluetooth off, still runs for 5 minutes after every restart |
| `--gps off` | GPS off |
| `--display off` | display off, not just dark |
| `--msgwake off` | messages do not wake the display |
| `--lowpower on` | processor at 80 MHz (ESP32, not T-Deck and T-Deck Plus) |

- If no access would remain, the node asks for a confirmation, for example `--ble off confirm`.
- Heltec V3, Wireless Stick V3, Wireless Paper, T-Beam (not Supreme, not 1W), LoRa32 V2.1 and E22-S3 additionally sleep between packets with `--lowpower on`. For this, WiFi and GPS must be off, on older ESP32 also Bluetooth. A connected app, the anemometer or a SoftSer device also prevent sleep. `--lowpower` shows what is preventing it at the moment.
- RAK4631, T114, T-Echo and Faketec sleep on their own; `--lowpower` has no function there.

Relay on battery, for example with Heltec V3:

```
--gps off
--display off
--msgwake off
--wifi off
--lowpower on
```

## Battery

- **Wrong reading:** If the voltage is wrong, `--batt factor` helps; if only the percentage is wrong, `--maxv`.
- `--batt factor` works on E22, ESP32 LoRa-APRS with E22, EoRa-S3, T3 S3, LoRa32 V2.1, E213, Wireless Paper, T-Beam 1W, T-Deck and T-Deck Plus, not on other boards. New factor = old factor × voltage measured with the meter ÷ displayed voltage; `--info` shows the old one in the `BATTERY PIN` line. On the T-Beam 1W the protection against deep discharge and the power limit also depend on it: change the factor there only after a measurement.
- `--maxv` is the voltage at 100 %. On the T-Beam 1W with two cells this is 8.1 V. If it permanently shows "USB" instead of the battery, set `--maxv 8.1` ([#1152](https://github.com/icssw-org/MeshCom-Firmware/pull/1152)).
- T-Beam and T-Beam Supreme (not 1W) show whether the battery is charging, full or discharging. The T-Beam v1.1 also measures the current ([#1250](https://github.com/icssw-org/MeshCom-Firmware/pull/1250)).
- Without a detected battery the node does not send a charge level ([#1115](https://github.com/icssw-org/MeshCom-Firmware/pull/1115)).
- **T-Beam 1W:** As delivered, the node goes into deep sleep when the battery is below 6.9 V for 60 seconds. Precondition: at least 7.2 V must have been measured once since start. Every 10 minutes it checks and starts again from 7.2 V. `--lowbattsleep off` switches the function off.

## Deep sleep

`--deepsleep` switches off radio, display and Bluetooth. On some boards this also works with a long button press, see [Button on the device](../USER_MANUAL.md#button-on-the-device). The node does not wake up on its own: press the button or reset. The T-Beam goes into deep sleep after a 3-second press ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Solar operation

For a solar node a RAK4631 without display, GPS and Ethernet module is the first choice: it sleeps between packets without any setting (as do T114, T-Echo and Faketec).

- With ESP32 boards take one that can [sleep between packets](#power-saving).
- The T-Beam 1W is not suitable: it drew about 250 mA at 7.2 V just for receiving (as of 12/2026).
- Size battery and panel for several dark days, not for one sunny day. The power consumption of complete nodes with this firmware has not been fully measured.
- Lithium cells must not be charged below 0 °C; use a charge controller that blocks charging in frost, or a cell whose data sheet expressly permits charging below 0 °C.
- Consider before installing: an nRF52 board can only be updated on site via USB or Bluetooth, see also [Remote management over radio](05-network-and-gateway.md#remote-management-over-radio).

## Power supply

A battery on the battery connector and a USB cable at the same time are fine, that is how the battery charges. Otherwise always connect only one power source.

- **5V pin** (for example LoRa32 V2.1 or Heltec V3): you can feed in 5 V here, but never while the USB cable is connected. On the LoRa32 V2.1 (T3 V1.6) also disconnect the battery first, otherwise the 5 V can reach the cell unregulated. The 3V3 pin is an output for sensors.
- **Restarts only on battery operation** point to the power supply: try another battery, check connector and cable, and lower the transmit power as a test, for instance with `--txpower 10`. On ESP32 boards `--info` names the reason for the last restart (`RESET_REASON`); `BROWNOUT` means undervoltage. On battery you can do this via the [Net console](05-network-and-gateway.md#net-console).
- The settings are kept without power. If the power was gone completely, the node starts on its own when it returns.

## Heltec T114

| Click | Page |
| --- | --- |
| 1st | unread direct messages, if any |
| after that | messages, status, GPS with sky view, last heard positions, weather |

- The last 6 direct messages are kept. `DM2` in the status line means: two unread ([#1352](https://github.com/icssw-org/MeshCom-Firmware/pull/1352)).
- The list of the last 8 positions shows distance and measured values, where sent ([#1322](https://github.com/icssw-org/MeshCom-Firmware/pull/1322)).
- `--theme dark` switches to dark ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- With `--display off` the display goes off immediately. A button or message wakes it for 30 seconds, the last 15 of them dimmed ([#1352](https://github.com/icssw-org/MeshCom-Firmware/pull/1352)).
- The switched-off screen really sleeps since [#1392](https://github.com/icssw-org/MeshCom-Firmware/pull/1392).
- Retrofitting a piezo buzzer: [t114-beeper.md](../t114-beeper.md).

## T-Deck and T-Deck Plus

| Keys | Function |
| --- | --- |
| SYM+K | keyboard lock |
| SYM+B | brightness |
| SYM+M | sound on or off |
| SYM+L | permanent light on or off |
| SYM+I, SYM+O | zoom map in, out |

The keys work in every tab except when writing a message and in the Setup tab. The T-Deck Pro uses ALT+K for the keyboard lock and ALT+L for the light.

- **Replying:** The arrow ↵ next to a message sets the sender as the destination ([#1214](https://github.com/icssw-org/MeshCom-Firmware/pull/1214)). This also applies to direct messages; a tap on the sender in the header line of the message does the same.
- **SD card:** insert it before switching on; it is detected only at start, the start messages show `SDCard: OK` or `ERROR`. The "to SD" button in the Setup tab saves the position list to the card, not the messages.
- **Your own sounds:** put MP3 files on the SD card and enter the path under "Starttone" and "Msg.Tone" in the Setup tab (the node adds a leading `/` and `.mp3`). If the file or the card is missing, a Morse signal sounds.
- **Saving settings:** switches take effect immediately, filled-in text fields only with "Save Setting". After changing callsign, country or network, restart it yourself (`--reboot`).
- **Appearance:** `--theme auto|dark|light`, `--chatfont s|m|l` and the brightness are also in the Setup tab ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277)). `--bl auto on` changes according to the position of the sun.
- **Symbols for WiFi and Bluetooth:** white = connected, yellow = switched on without connection, grey = off ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277)).
- **Delivery:** The message bubble shows ✓ for heard, ✓✓ for acknowledged ([web interface](../USER_MANUAL.md#delivery-status-in-the-web-interface): ☑), ✗ for not acknowledged and an envelope when a store node is holding the message ([#1208](https://github.com/icssw-org/MeshCom-Firmware/pull/1208)).

### Offline maps from the SD card

The maps consist of tiles in the OpenStreetMap scheme (PNG, 256 × 256 pixels, zoom 0 to 20; the zoom folders present are used). Each folder under `/maps/` is a selectable map, at most five ([#1087](https://github.com/icssw-org/MeshCom-Firmware/pull/1087)):

```
/maps/Europe/8/133/86.png
```

Ready-made tiles are in `atlas.zip` from the project [meshtastic/device-ui](https://github.com/meshtastic/device-ui) (world map, zoom 4 to 6): unpack it and copy the folder `maps` to the top level of the card, so that you get `/maps/atlas/`. The map opens around your own position ([#1440](https://github.com/icssw-org/MeshCom-Firmware/pull/1440)).

## E-paper boards

- `--rotate 0|90|180|270` rotates the display on E290, E213 and Wireless Paper ([#1034](https://github.com/icssw-org/MeshCom-Firmware/pull/1034)). After version 4.41a.12.24, T-Beam (SX1278, SX1262, SX1268), T-Beam Supreme and T3 S3 were added ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)).
- The **E290** pages through up to 9 messages ([#1240](https://github.com/icssw-org/MeshCom-Firmware/pull/1240)) and shows the weather page with the BOOT button ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- The table [Supported hardware](../USER_MANUAL.md#supported-hardware) names the matching E290 build. Ghosting on the display indicates the wrong build.

## OLED boards

After transmitting, the display shows recipient, text and state of your own message: `sent`, `held`, `heard`, `ACK` or `failed`. The RAK4631 does not have this indication ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).

- `--contrast 1` to `255` sets the contrast.
- Characters that the font of a display does not have are replaced; Polish letters, for example, appear without their accent depending on the display. This also applies to other display types.

## Beeper and alarm

The beeper is off as delivered. On ESP32 boards first set `--beep pin <GPIO>`, then `--beep on`; on the T114 `--beep on` is enough. T-Deck and T-Deck Plus have their own sounds (`--mute on` mutes them). RAK4631, T-Echo and Faketec have no beeper ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386), [#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).

| Command | Effect |
| --- | --- |
| `--beep dm on/off` | sound for direct messages |
| `--beep group on/off` | sound for group messages |
| `--beep melody dm 0..3` | melody, likewise for `group` and `alarm` |
| `--beep test 0..3` | listen to a melody |
| `--beep alarm on` | repeat the alarm, for a direct message or emergency group |
| `--beep emgrp <group>` | emergency group |
| `--beep time 10..3600` | duration of the alarm in seconds |

## LEDs

- `--board led on` blinks every 2 seconds, `steady` lights permanently, `off` switches off ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).
- T-Beam and T-Beam Supreme (not 1W): `--charge led off` switches the charge LED off permanently, `on` follows charging ([#1196](https://github.com/icssw-org/MeshCom-Firmware/pull/1196)).

## Notes on individual boards

According to the PR, these functions were not tested on hardware. Please report feedback as an [issue](https://github.com/icssw-org/MeshCom-Firmware/issues):

- Heltec V4: GPS connector ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277))
- Heltec V4.3: switching of the amplifiers ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453))
- T-Deck Pro: keyboard, touch and sky view ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277))
- T-ETH-Elite: Ethernet fix ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453))
- EoRa-S3-400TB: works; longer packets arrived damaged on one test board ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462))

---

← [Sensors, telemetry and weather](07-sensors-telemetry-weather.md) · [User Manual](../USER_MANUAL.md)
