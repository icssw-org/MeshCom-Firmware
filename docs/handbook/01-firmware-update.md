# Keeping the firmware up to date

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · as of 31 Dec 2026 · Firmware 4.41a (`dev`)

In-depth chapter to [Chapter 2, Installation](../USER_MANUAL.md#2-installation).

## Firmware expires after 365 days

> ⚠️ 365 days after its build date a node no longer transmits or receives. An update resets the period.

From 30 days before, the display, the web interface and `--info` point this out. This way no forgotten nodes with old firmware stay on the air unattended ([#1440](https://github.com/icssw-org/MeshCom-Firmware/pull/1440)). So plan an update of unattended nodes once a year.

## Which way suits you?

| Way | Boards | When |
| --- | --- | --- |
| Web flasher over USB | ESP32 | first installation, new bootloader or new Safeboot needed |
| Auto Update | ESP32 with Internet access | normal update from a distance |
| OTA page (Safeboot) | ESP32 | your own firmware file, network without Internet |
| UF2 file over USB | RAK4631, T114, T-Echo, Faketec | all updates |

RAK4631, T114, T-Echo and Faketec can only be updated on site, over USB or over Bluetooth with the Nordic DFU app. It does not work over the mesh.

## Update without erasing

**Do not erase (Erase) when you update in the web flasher. Only then are the settings kept.** Auto Update and the OTA page erase nothing.

Erasing is needed only if other firmware was on the board before, the node still has a very old memory layout without Safeboot, or the settings have become unusable. Set up the node again afterwards.

## Back to the previous version

This is possible: install the older file from the [releases page](https://github.com/icssw-org/MeshCom-Firmware/releases) with the web flasher, the OTA page or as a UF2 file. The Auto Update only offers newer versions. [Save the settings](02-console-clock-settings.md#saving-and-transferring-settings) first, because an older version does not always take them over.

## Node stays dark or silent after flashing

Usually flashing again with the correct file helps. Step by step:

1. **ESP32, wait a few minutes.** The node may be in Safeboot. If the firmware is intact, it starts it again after 3 minutes without an upload. Otherwise upload again over the [OTA page](../USER_MANUAL.md#update-over-the-network-esp32).
2. **After flashing over USB**, press the reset button once, without holding the BOOT button.
3. **Check the file:** do board and radio chip match? The T-Beam has separate files for SX1278, SX1262 and SX1268, the E290 for [two displays](../USER_MANUAL.md#supported-hardware). Then flash again with the web flasher over USB, without Erase.
4. **T-Beam 1W** that only shows the access point of the updater after an update (it is named after the callsign, or `MeshCom-OTA` without a callsign): flash once with the web flasher, see `bootloader_dio` under [Error messages](#error-messages).
5. **RAK4631:** double-press the button on the module and [copy the UF2 file again](../USER_MANUAL.md#rak4631-t114-t-echo-faketec-uf2-file).

If that does not help, save the log of the USB console (115200 baud) as a text file and [report the fault](../USER_MANUAL.md#8-troubleshooting).

## Auto Update (ESP32)

About once a day the node queries the latest release on GitHub and reports it. It is installed only on command ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)). On the Info page a button leads through checking, downloading and restarting; the console commands are in the [User Manual](../USER_MANUAL.md#update-from-the-release-channel-esp32).

- The image is checked with SHA-256 and CRC before it is installed.
- `--autoupdate auto` is locked. The commands `--autoupdate delay`, `day` and `time` store a schedule that triggers nothing in `notify` mode.
- During the update Bluetooth pauses on many boards. The app reconnects afterwards ([#1403](https://github.com/icssw-org/MeshCom-Firmware/pull/1403)).

### Error messages

| Message | Cause | Remedy |
| --- | --- | --- |
| `No connection to GitHub [tls -9984]` | GitHub changed its certificate authority on 26 Dec 2026; firmware before [#1460](https://github.com/icssw-org/MeshCom-Firmware/pull/1460) does not know it | web flasher or OTA page once; a restart does not help |
| `Not enough free memory` | too little internal memory, above all T-Deck with sound and ESP32 without PSRAM | install firmware with [#1403](https://github.com/icssw-org/MeshCom-Firmware/pull/1403) |
| `safeboot_too_old` | the Safeboot in flash is too old | web flasher |
| `bootloader_dio` | ESP32-S3 with an old bootloader | web flasher |

The first message affects above all boards without PSRAM, for example Heltec V3 and T-Beam. The release `v4.41a.12.24` does not yet contain the fix.

## OTA page in Safeboot (ESP32)

Safeboot is a small firmware that only accepts updates.

- Files for a wrong chip are rejected, the node then stays in Safeboot ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)). This check does not detect a wrong board with the same chip. So check the file name yourself.
- Besides `.bin`, Safeboot also accepts the compressed `.autoupdate` files from the release ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- E-paper boards reach the updater again only from [#1405](https://github.com/icssw-org/MeshCom-Firmware/pull/1405) on. Before that the node started back into the normal firmware; then only the web flasher helps.
- These functions are part of Safeboot itself. An update over the network renews only the firmware, not Safeboot. A new Safeboot gets onto the node only with the web flasher or `esptool`.

`--id` names the board and build name and therefore the matching file.

## Bootloader and partition table per board

Since [#1442](https://github.com/icssw-org/MeshCom-Firmware/pull/1442), T-Deck, T-Deck Plus, T-Deck Pro, T-Connect Pro and T-ETH-Elite have their own bootloader and their own partition table: `bootloader-s3-16.bin` and `partitions-16MB.bin`. If you do a full flash with `esptool`, use these instead of the general files. The addresses stay the same (bootloader `0x0000`, partition table `0x8000`). LilyGo T3 S3 V1.3 and EoRa-S3-400TB need `bootloader-s3-4.bin` with the general `partitions.bin`. All other ESP32-S3 boards use `bootloader-s3.bin` and `partitions.bin`, even if their flash is larger. The first start of a T-Deck after the web flasher takes noticeably longer.

## What to set again after an update

Settings are kept with all versions named here. Exceptions, depending on the previous version:

| Affects | After the update | Reason |
| --- | --- | --- |
| T-Beam with SX127x, LoRa32 V2.1, on which the first build of `v4.41a.12.24` of 25 Dec 2026 ran (the release was rebuilt on the same day under the same number) | if required `--txpower 20` (see [transmit power](04-radio-and-mesh.md)) | this build limited to 17 dBm and stored the value; the current build allows 20 dBm again ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)) |
| INA226 deliberately switched off | set `--ina226 off` again once | only now is it stored permanently ([#1460](https://github.com/icssw-org/MeshCom-Firmware/pull/1460)) |
| INA226 values in the position | `--ina226 tx on` | the default is now off ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)) |
| Station without GPS at sea level | `--setalt 0` | a stored 0 counts as "not set" ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)) |
| Heltec V3 and RAK4631 with `--lowpower on` | switch off WiFi, GPS and display individually if required | `--lowpower` no longer switches them off with it ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)) |
| DHT11, DHT22, LPS22 with offset | check `--tempoff in` | the stored offset now takes effect ([#1419](https://github.com/icssw-org/MeshCom-Firmware/pull/1419)) |

Before larger updates, [save the settings](02-console-clock-settings.md#saving-and-transferring-settings).

---

[User Manual](../USER_MANUAL.md) · [Console, time and settings](02-console-clock-settings.md) →
