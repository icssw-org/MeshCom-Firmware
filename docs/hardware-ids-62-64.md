# MeshCom hardware IDs 62 to 66: what server, app and McApp need to learn

**The firmware gets five new hardware IDs: 62 FakeTec v4, 63 Ebyte EoRa-S3, 64 KFR-LR2012-V1, 65 DJ0CHE-SoftNode,
66 DK5EN-SoftNode. Every program that turns a hardware ID into a board name needs the new rows; until then these nodes show as
"unknown" or "no info".**

- Status: 2027-01-02. 62 to 64 assigned by the MeshCom maintainers on 2026-12-06, 65 and 66 agreed with them on 2027-01-02.
- Firmware: `src/configuration_global.h` (defines), `src/nbr_views.cpp` (`nbrHardwareName()`, name tables).
  The firmware change goes upstream as a PR against `icssw-org/MeshCom-Firmware` `dev`; until it is merged,
  nodes with these IDs exist only as test builds.
- Wire format unchanged: the ID stays one byte, and the 7-bit field LASTHW still holds every ID up to 127.

## The new IDs

| ID  | Board                                            | Firmware define      | Name              | Short name (T-Deck) | Status                                        |
| --- | ------------------------------------------------ | -------------------- | ----------------- | ------------------- | --------------------------------------------- |
| 62  | FakeTec v4 (nRF52840 Pro Micro + HT-RA62)        | `FAKETEC_V4_HW`      | `FAKETEC_V4`      | `FAKETEC_V4`        | Board PR #1351 open, ready to merge           |
| 63  | Ebyte EoRa-S3-400TB (ESP32-S3 + SX1268, 433)     | `EBYTE_EORA_S3_HW`   | `EBYTE_EORA_S3`   | `EORA_S3`           | ID requested in issue #1387; board PR to come |
| 64  | KFR-LR2012-V1 (Semtech LR2012)                   | `KFR_LR2012_V1_HW`   | `KFR_LR2012_V1`   | `KFR_LR2012`        | Board in development                          |
| 65  | DJ0CHE-SoftNode (MeshCom as a program, no board) | `DJ0CHE_SOFTNODE_HW` | `DJ0CHE-SoftNode` | `DJ0CHE-SoftNode`   | Assigned 2027-01-02                           |
| 66  | DK5EN-SoftNode (MeshCom as a program, no board)  | `DK5EN_SOFTNODE_HW`  | `DK5EN-SoftNode`  | `DK5EN-SoftNode`    | Assigned 2027-01-02                           |

"EoRa" is Ebyte's product name (EoRa-S3-400TB), not a typo of "LoRa".

## Where the ID reaches you

| Path                    | Field                                                           | Who reads it               |
| ----------------------- | --------------------------------------------------------------- | -------------------------- |
| LoRa frame trailer      | byte "HW id of the ORIGINATING node" after the payload's NUL    | server (via gateway), apps |
| LoRa frame trailer      | LASTHW: bits 0..6 = ID of the last hop, bit 7 = "sender itself" | server, mesh tools         |
| EXTUDP JSON (port 1799) | `"hw_id"` in received-frame datagrams                           | McApp and other clients    |
| BLE / AppLink `I` frame | `"HWID"` (own node)                                             | MeshCom app                |
| Config export JSON      | `"hw"` (informational)                                          | tools                      |

## What each program should do

- **Server (reflector):** add the new rows to its ID-to-name table, wherever it labels gateways, nodes or
  statistics by hardware. Treat an unknown ID as "unknown", never as an error.
- **MeshCom app:** add the rows to its hardware name list (node list, info page). Keep showing an unknown
  ID as its number.
- **McApp:** add the rows wherever `hw_id` from EXTUDP is mapped to a name or an icon.
- **All:** the IDs 13 to 38 are unassigned. The firmware maps 39 and up onto table positions 13 and up; a
  program should key on the ID itself, as in the table below, not on the firmware's internal table position.

## Full table as the firmware has it after the change

Names as `nbrHardwareName()` returns them (console `--info`, mheard, web pages); short names only on the
T-Deck display. IDs not listed are unassigned.

| ID         | Firmware define         | Name (`--info`, mheard, web) | Short name (T-Deck)  |
| ---------- | ----------------------- | ---------------------------- | -------------------- |
| 1          | `TLORA_V2`              | `TLORA_V2`                   | `TLO_V2`             |
| 2          | `TLORA_V1`              | `TLORA_V1`                   | `TLO_V1`             |
| 3          | `TLORA_V2_1_1p6`        | `TLORA_V2_1_1p6`             | `TLV2_1p6`           |
| 4          | `TBEAM`                 | `TBEAM`                      | `TBEAM`              |
| 5          | `TBEAM_1268`            | `TBEAM_1268`                 | `TB_1268`            |
| 6          | `TBEAM_0p7`             | `TBEAM_0p7`                  | `TB_0p7`             |
| 7          | `T_ECHO`                | `T_ECHO`                     | `TECHO`              |
| 8          | `T_DECK`                | `TDECK`                      | `TDECK`              |
| 9          | `RAK4631`               | `RAK4631`                    | `RAK4631`            |
| 10         | `HELTEC_V2_1`           | `HELTEC_V2_1`                | `HELTV21`            |
| 11         | `HELTEC_V1`             | `HELTEC_V1`                  | `HELTV1`             |
| 12         | `TBEAM_AXP2101`         | `TBEAM_AXP2101`              | `TB_2101`            |
| 39         | `EBYTE_E22`             | `EBYTE_E22`                  | `EB_E22`             |
| 40         | `T5_EPAPER`             | `T5_EPAPER`                  | `T5_EPAPER`          |
| 41         | `HELTEC_TRACKER`        | `TRACK_V3`                   | `TRACKER_V3`         |
| 42         | `HELTEC_STICK_V3`       | `STICK_V3`                   | `STICK_V3`           |
| 43         | `HELTEC_V3`             | `HELTEC_V3`                  | `HELTV3`             |
| 44         | `HELTEC_E290`           | `HELTEC_E290`                | `HELT_E290`          |
| 45         | `TBEAM_1262`            | `TBEAM_1262`                 | `TB_1262`            |
| 46         | `T_DECK_PLUS`           | `TDECK_PLUS`                 | `TDECK+`             |
| 47         | `TBEAM_SUPREME`         | `TBEAM_SUPREME`              | `TB_SUPR`            |
| 48         | `ESP32_S3_EBYTE_E22`    | `ESP_S3_E22`                 | `ES3_E22`            |
| 49         | `TLORA_PAGER`           | `TPAGER`                     | `TPAGER`             |
| 50         | `T_DECK_PRO`            | `TDECKpro`                   | `TDECKpro`           |
| 51         | `TBEAM_1W`              | `TBEAM_1W`                   | `TBEAM_1W`           |
| 52         | `HELTEC_V4`             | `HELTEC_V4`                  | `HETLV4`             |
| 53         | `T_ETH_ELITE_1262`      | `T_ETH_ELITE`                | `T_ETH_EL`           |
| 54         | `HELTEC_T114`           | `HELTEC_T114`                | `HETL_T114`          |
| 55         | `T3_S3_V13`             | `T3_S3_V13`                  | `T3S3V13`            |
| 56         | `T_CONNECT_PRO`         | `T_CON_PRO`                  | `TCONPRO`            |
| 57         | `HELTEC_WIRELESS_PAPER` | `WIRELESS_PAPER`             | `WLPAPER`            |
| 58         | `HELTEC_E213`           | `HELTEC_E213`                | `HELT_E213`          |
| 59         | `ESP32_LORAPRS_E22`     | `ESP32_LORAPRS_E22`          | `ESP32_LORAPRS_E22`  |
| 60         | `ESP32_LORAPRS_RA01`    | `ESP32_LORAPRS_RA01`         | `ESP32_LORAPRS_RA01` |
| 61         | `T_WATCH_S3`            | `T_WATCH_S3`                 | `T_WATCH_S3`         |
| 62 **new** | `FAKETEC_V4_HW`         | `FAKETEC_V4`                 | `FAKETEC_V4`         |
| 63 **new** | `EBYTE_EORA_S3_HW`      | `EBYTE_EORA_S3`              | `EORA_S3`            |
| 64 **new** | `KFR_LR2012_V1_HW`      | `KFR_LR2012_V1`              | `KFR_LR2012`         |
| 65 **new** | `DJ0CHE_SOFTNODE_HW`    | `DJ0CHE-SoftNode`            | `DJ0CHE-SoftNode`    |
| 66 **new** | `DK5EN_SOFTNODE_HW`     | `DK5EN-SoftNode`             | `DK5EN-SoftNode`     |

## Not checked

- Whether the server, the app and McApp keep their own tables at all, and in which file. This document only
  states what the firmware sends; each maintainer knows where the mapping lives.
- Board names other than the ID table (for example web flasher labels) are part of each board PR.
